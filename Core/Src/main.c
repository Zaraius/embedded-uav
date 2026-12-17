/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  **************************	****************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "receiver.h"
#include "servo.h"
#include "flight_types.h"   // queue message types + NUM_CHANNELS
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Inter-task message types live in flight_types.h
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- PPM receiver (TIM1 input capture, 1 tick = 1 us) ---- */
#define SYNC_GAP_US          3000
#define MIN_PULSE_US         900
#define MAX_PULSE_US         2100
#define RC_FAILSAFE_MS       500      // no RC frame for this long -> failsafe outputs
#define STAB_SWITCH_US       1500     // aux1 below this = manual passthrough

/* ---- Task timing ---- */
#define IMU_PERIOD_MS        10       // 100 Hz (sensor ODR is 104 Hz)
#define CONTROL_PERIOD_MS    10       // 100 Hz
#define SLOW_SENSOR_DIVIDER  10       // mag + baro read every 10th IMU cycle (10 Hz)

/* ---- I2C ---- */
#define I2C_TIMEOUT_MS       10       // never HAL_MAX_DELAY in a task: a stuck bus would hang it forever

// 8-bit shifted addresses (default SA0/SA1 high)
#define LSM6DSO_ADDR         (0x6B << 1)
#define LIS3MDL_ADDR         (0x1E << 1)
#define LPS22DF_ADDR         (0x5D << 1)

#define WHO_AM_I_REG         0x0F
#define LSM6DSO_WHO_AM_I_VAL 0x6C
#define LIS3MDL_WHO_AM_I_VAL 0x3D
#define LPS22DF_WHO_AM_I_VAL 0xB4

/* LSM6DSO accel + gyro */
#define LSM6DSO_CTRL1_XL     0x10
#define LSM6DSO_CTRL2_G      0x11
#define LSM6DSO_OUTX_L_G     0x22     // gyro XYZ (6 bytes) then accel XYZ (6 bytes)
#define LSM6DSO_ODR_104HZ    0x40     // 104 Hz, default full scale (+-2 g / 250 dps)
#define LSM6DSO_ACCEL_G_PER_LSB   0.000061f   // +-2 g
#define LSM6DSO_GYRO_DPS_PER_LSB  0.00875f    // 250 dps

/* LIS3MDL magnetometer */
#define LIS3MDL_CTRL_REG3    0x22
#define LIS3MDL_OUT_X_L      0x28
#define LIS3MDL_AUTO_INC     0x80     // LIS3MDL needs the MSB set for multi-byte reads
#define LIS3MDL_CONTINUOUS   0x00

/* LPS22DF barometer */
#define LPS22DF_CTRL_REG1    0x10
#define LPS22DF_PRESS_OUT_XL 0x28     // 3 bytes pressure + 2 bytes temperature
#define LPS22DF_CFG          0x18     // TODO: comment said 25 Hz, but ODR bits 0011 = 10 Hz per datasheet table (25 Hz = 0x20). Verify.

/* sensors_ok bits */
#define SENSOR_OK_IMU        (1U << 0)
#define SENSOR_OK_MAG        (1U << 1)
#define SENSOR_OK_BARO       (1U << 2)

/* ---- Attitude / stabilization ---- */
#define RAD_TO_DEG           57.2957795f
#define COMP_FILTER_ALPHA    0.98f    // TODO: 98% gyro / 2% accel -> ~0.5 s time constant at 100 Hz; revisit after flight logs

// Cap target angles so we don't flip the plane
#define MAX_ROLL_DEG         45.0f
#define MAX_PITCH_DEG        25.0f

// TODO: tune. NOTE: with all gains at 0, stabilized mode holds roll/pitch surfaces
// at neutral and ignores the sticks. Start with small KP (~0.02) and KD = 0.
#define KP_ROLL              0.0f
#define KD_ROLL              0.0f
#define KP_PITCH             0.0f
#define KD_PITCH             0.0f

#define I2C_READ_DONE       (1U << 0)
#define I2C_READ_ERROR      (1U << 1)
#define I2C_READ_FLAGS      (I2C_READ_DONE | I2C_READ_ERROR)

// When an IMU reading is treated as stale (ms)
#define IMU_STALE_MS    100U

// Whether we're using HITL simulation or not
#define HIL_SIMULATION 0

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */
#define MS_TO_TICKS(ms)      (((uint32_t)(ms) * osKernelGetTickFreq()) / 1000U)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for flightControl */
osThreadId_t flightControlHandle;
const osThreadAttr_t flightControl_attributes = {
  .name = "flightControl",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for imuReading */
osThreadId_t imuReadingHandle;
const osThreadAttr_t imuReading_attributes = {
  .name = "imuReading",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for rcInput */
osThreadId_t rcInputHandle;
const osThreadAttr_t rcInput_attributes = {
  .name = "rcInput",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for telemetry */
osThreadId_t telemetryHandle;
const osThreadAttr_t telemetry_attributes = {
  .name = "telemetry",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for ppmFrameQueue */
osMessageQueueId_t ppmFrameQueueHandle;
const osMessageQueueAttr_t ppmFrameQueue_attributes = {
  .name = "ppmFrameQueue"
};
/* Definitions for imuDataQueue */
osMessageQueueId_t imuDataQueueHandle;
const osMessageQueueAttr_t imuDataQueue_attributes = {
  .name = "imuDataQueue"
};
/* Definitions for rcInputQueue */
osMessageQueueId_t rcInputQueueHandle;
const osMessageQueueAttr_t rcInputQueue_attributes = {
  .name = "rcInputQueue"
};
/* Definitions for telemetryQueue */
osMessageQueueId_t telemetryQueueHandle;
const osMessageQueueAttr_t telemetryQueue_attributes = {
  .name = "telemetryQueue"
};
/* USER CODE BEGIN PV */
/* ---- PPM decoder state (ISR only) ---- */
static uint16_t ppm_buffer[NUM_CHANNELS];
static uint8_t  ppm_channel_idx = 0;
static uint8_t  ppm_synced = 0;

/* Neutral sticks, throttle off, aux = 0 (-> manual mode). Used when the RC link is lost. */
static const RCInput rc_failsafe = {
  .roll = 1500, .pitch = 1500, .yaw = 1500, .throttle = 1000
};

/* ---- Debug / live-watch only (written by tasks, not read back by the code) ---- */
volatile uint32_t count_RC_in = 0;
volatile int      last_throttle = 0;
volatile int      last_raw_throttle = 0;
RCInput           last_rc;
ImuData_t         last_imu;
ServoOut          last_out;

uint8_t id_lsm6dso = 0;
uint8_t id_lis3mdl = 0;
uint8_t id_lps22df = 0;
volatile uint8_t sensors_ok = 0;      // SENSOR_OK_* bits

/* Slow sensors: telemetry only for now, not used by the controller */
volatile int16_t mag_x;
volatile int16_t mag_y;
volatile int16_t mag_z;
volatile float   pressure_hpa;
volatile float   temp_c;

// I2C related
static uint8_t i2c_faulted = 0;

volatile uint32_t i2c_read_errors = 0;
volatile uint32_t i2c_read_timeouts = 0;
volatile uint32_t i2c_start_errors = 0;

// Freshness diagnostic variables
volatile uint32_t rc_age_ms = UINT32_MAX;
volatile uint32_t imu_age_ms = UINT32_MAX;

volatile uint8_t rc_data_valid = 0;
volatile uint8_t imu_data_valid = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);
void StartTask04(void *argument);
void StartTask05(void *argument);

/* USER CODE BEGIN PFP */
/* Sensors */
static void Sensors_Init(void);
static HAL_StatusTypeDef Read_LSM6DSO(ImuData_t *out);
static void Read_LIS3MDL_Mag(void);
static void Read_LPS22DF_Baro(void);

/* RC / outputs */
static RCInput RC_FromPpm(const PpmFrame_t *frame);
static uint8_t Throttle_FromRC(uint16_t pulse_us);
static void RCPWM_Throttle(uint8_t throttle);

/* Control */
static void Update_Attitude_Complementary(ImuData_t *imu, float dt);
static uint8_t Apply_FBWA_Stabilization(RCInput *rc, const ImuData_t *imu);

/* RTOS helpers */
static void Queue_Overwrite(osMessageQueueId_t q, const void *msg);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Lightweight I2C callbacks
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1 && imuReadingHandle != NULL)
    {
        osThreadFlagsSet(imuReadingHandle, I2C_READ_DONE);
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1 && imuReadingHandle != NULL)
    {
        osThreadFlagsSet(imuReadingHandle, I2C_READ_ERROR);
    }
}

static HAL_StatusTypeDef I2C_Read_IT_Wait(
    uint16_t addr,
    uint16_t reg,
    uint8_t *data,
    uint16_t size)
{
    // Persistent buffer: must remain valid if a transfer times out.
    static uint8_t rx_buffer[12];

    if (size > sizeof(rx_buffer) || i2c_faulted)
        return HAL_ERROR;

    // Remove flags left over from previous transactions.
    osThreadFlagsClear(I2C_READ_FLAGS);

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_IT(
        &hi2c1,
        addr,
        reg,
        I2C_MEMADD_SIZE_8BIT,
        rx_buffer,
        size
    );

    if (status != HAL_OK)
    {
        i2c_start_errors++;
        return status;
    }

    // Sleep until the ISR signals completion or error.
    uint32_t flags = osThreadFlagsWait(
        I2C_READ_FLAGS,
        osFlagsWaitAny,
        MS_TO_TICKS(I2C_TIMEOUT_MS)
    );

    if (flags == osFlagsErrorTimeout)
    {
        i2c_read_timeouts++;

        // Prevent another transaction until the bus is recovered.
        i2c_faulted = 1;
        return HAL_TIMEOUT;
    }

    if ((flags & osFlagsError) ||
        (flags & I2C_READ_ERROR))
    {
        i2c_read_errors++;
        i2c_faulted = 1;
        return HAL_ERROR;
    }

    // Successful transaction: copy the result to the caller.
    memcpy(data, rx_buffer, size);

    return HAL_OK;
}

/**
  * PPM decoder. TIM1 runs at 1 MHz in slave-reset mode, so CCR1 holds the time
  * since the previous rising edge in microseconds. A gap > SYNC_GAP_US marks the
  * start of a frame; a complete frame is pushed to ppmFrameQueue.
  *
  * NOTE: this calls an RTOS API from an ISR, so the TIM1 capture IRQ priority must be
  * numerically >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5 by default in Cube).
  * Tick "Uses FreeRTOS functions" for TIM1 CC in the NVIC settings.
  */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM1 ||
      htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1)
    return;

  count_RC_in++;
  uint32_t dt = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);

  if (dt > SYNC_GAP_US)
  {
    // Publish the previous frame if it was complete
    if (ppm_synced && ppm_channel_idx == NUM_CHANNELS && ppmFrameQueueHandle != NULL)
    {
      PpmFrame_t frame;
      for (int i = 0; i < NUM_CHANNELS; i++)
        frame.ch[i] = ppm_buffer[i];
      frame.tick_ms = HAL_GetTick();

      // Timeout must be 0 in an ISR. If the queue is full this frame is dropped.
      osMessageQueuePut(ppmFrameQueueHandle, &frame, 0U, 0U);
    }

    ppm_channel_idx = 0;
    ppm_synced = 1;
  }
  else if (ppm_synced)
  {
    if (ppm_channel_idx < NUM_CHANNELS &&
        dt >= MIN_PULSE_US &&
        dt <= MAX_PULSE_US)
    {
      ppm_buffer[ppm_channel_idx++] = (uint16_t)dt;
    }
    else
    {
      // Invalid frame; wait for next sync gap
      ppm_synced = 0;
    }
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

#if SERVO_TEST_MODE
  MX_GPIO_Init();
  MX_TIM3_Init();
  servo_init();

  for (;;)
  {
    servo_test_update(HAL_GetTick());
    HAL_Delay(10);
  }
#else
  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  servo_init();                               // TIM3: surfaces to neutral
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);   // TIM2: ESC
  RCPWM_Throttle(0);
  Sensors_Init();

  // Hold minimum throttle so the ESC arms.
  // Must stay before osKernelInitialize(): FreeRTOS masks interrupts from the
  // first kernel call until the scheduler starts, which would stall HAL_Delay.
  HAL_Delay(5000);
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of ppmFrameQueue */
  ppmFrameQueueHandle = osMessageQueueNew (1, sizeof(PpmFrame_t), &ppmFrameQueue_attributes);

  /* creation of imuDataQueue */
  imuDataQueueHandle = osMessageQueueNew (1, sizeof(ImuData_t), &imuDataQueue_attributes);

  /* creation of rcInputQueue */
  rcInputQueueHandle = osMessageQueueNew (1, sizeof(RCInput), &rcInputQueue_attributes);

  /* creation of telemetryQueue */
  telemetryQueueHandle = osMessageQueueNew (64, sizeof(Telemetry_t), &telemetryQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  // Item sizes above come from the .ioc. If CubeMX regenerates them back to
  // uint16_t, stop here instead of silently passing truncated messages around.
  if (osMessageQueueGetMsgSize(ppmFrameQueueHandle)  != sizeof(PpmFrame_t) ||
      osMessageQueueGetMsgSize(imuDataQueueHandle)   != sizeof(ImuData_t)  ||
      osMessageQueueGetMsgSize(rcInputQueueHandle)   != sizeof(RCInput)    ||
      osMessageQueueGetMsgSize(telemetryQueueHandle) != sizeof(Telemetry_t))
  {
    Error_Handler();
  }

  // Start PPM capture only once the queue the ISR writes into exists
  if (HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of flightControl */
  flightControlHandle = osThreadNew(StartTask02, NULL, &flightControl_attributes);

  /* creation of imuReading */
  imuReadingHandle = osThreadNew(StartTask03, NULL, &imuReading_attributes);

  /* creation of rcInput */
  rcInputHandle = osThreadNew(StartTask04, NULL, &rcInput_attributes);

  /* creation of telemetry */
  telemetryHandle = osThreadNew(StartTask05, NULL, &telemetry_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Never reached once osKernelStart() runs. All work happens in the tasks below.
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
#endif
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 83;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sSlaveConfig.TriggerPrescaler = TIM_ICPSC_DIV1;
  sSlaveConfig.TriggerFilter = 0;
  if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* ========================================================================== */
/*  Sensors                                                                   */
/* ========================================================================== */

/**
  * One-time sensor setup: check WHO_AM_I and write config registers.
  * Called once from main() before the scheduler starts (used to be done on
  * every loop iteration).
  */
static void Sensors_Init(void)
{
  uint8_t val;

  HAL_I2C_Mem_Read(&hi2c1, LSM6DSO_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id_lsm6dso, 1, I2C_TIMEOUT_MS);
  HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id_lis3mdl, 1, I2C_TIMEOUT_MS);
  HAL_I2C_Mem_Read(&hi2c1, LPS22DF_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id_lps22df, 1, I2C_TIMEOUT_MS);

  sensors_ok = 0;
  if (id_lsm6dso == LSM6DSO_WHO_AM_I_VAL) sensors_ok |= SENSOR_OK_IMU;
  if (id_lis3mdl == LIS3MDL_WHO_AM_I_VAL) sensors_ok |= SENSOR_OK_MAG;
  if (id_lps22df == LPS22DF_WHO_AM_I_VAL) sensors_ok |= SENSOR_OK_BARO;
  // TODO: decide what to do if the IMU is missing (refuse to arm? manual-only?)

  // LSM6DSO: accel + gyro at 104 Hz, default full scale
  val = LSM6DSO_ODR_104HZ;
  HAL_I2C_Mem_Write(&hi2c1, LSM6DSO_ADDR, LSM6DSO_CTRL1_XL, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
  HAL_I2C_Mem_Write(&hi2c1, LSM6DSO_ADDR, LSM6DSO_CTRL2_G,  I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);

  // LIS3MDL: continuous conversion
  val = LIS3MDL_CONTINUOUS;
  HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_ADDR, LIS3MDL_CTRL_REG3, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);

  // LPS22DF: continuous at LPS22DF_CFG rate
  val = LPS22DF_CFG;
  HAL_I2C_Mem_Write(&hi2c1, LPS22DF_ADDR, LPS22DF_CTRL_REG1, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
}

/**
  * Read gyro + accel in one 12-byte burst and scale to g / dps.
  * Register order from 0x22: gyro X,Y,Z then accel X,Y,Z (little endian).
  */
static HAL_StatusTypeDef Read_LSM6DSO(ImuData_t *out)
{
  uint8_t raw[12];
//  HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c1, LSM6DSO_ADDR, LSM6DSO_OUTX_L_G,
//                                          I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw), I2C_TIMEOUT_MS);

  // Goes to non-blocking I2C wait function (waits on thread flag)
  HAL_StatusTypeDef st = I2C_Read_IT_Wait(
      LSM6DSO_ADDR,
      LSM6DSO_OUTX_L_G,
      raw,
      sizeof(raw)
  );

  if (st != HAL_OK)
      return st;

  // Get tick at I2C data acquisition
  out->tick_ms = HAL_GetTick();

  int16_t gx = (int16_t)((raw[1]  << 8) | raw[0]);
  int16_t gy = (int16_t)((raw[3]  << 8) | raw[2]);
  int16_t gz = (int16_t)((raw[5]  << 8) | raw[4]);
  int16_t ax = (int16_t)((raw[7]  << 8) | raw[6]);
  int16_t ay = (int16_t)((raw[9]  << 8) | raw[8]);
  int16_t az = (int16_t)((raw[11] << 8) | raw[10]);

  // TODO: check sensor axes vs airframe axes (X forward / Y right / Z down?) and remap/negate here
  out->gx_dps = gx * LSM6DSO_GYRO_DPS_PER_LSB;
  out->gy_dps = gy * LSM6DSO_GYRO_DPS_PER_LSB;
  out->gz_dps = gz * LSM6DSO_GYRO_DPS_PER_LSB;
  out->ax_g   = ax * LSM6DSO_ACCEL_G_PER_LSB;
  out->ay_g   = ay * LSM6DSO_ACCEL_G_PER_LSB;
  out->az_g   = az * LSM6DSO_ACCEL_G_PER_LSB;
  // TODO: gyro bias calibration at startup (average N samples while still)

  return HAL_OK;
}

static void Read_LIS3MDL_Mag(void)
{
//  uint8_t raw[6];
//  if (HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_ADDR, LIS3MDL_OUT_X_L | LIS3MDL_AUTO_INC,
//                       I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw), I2C_TIMEOUT_MS) != HAL_OK)
//    return;

  uint8_t raw[6];

  if (I2C_Read_IT_Wait(
          LIS3MDL_ADDR,
          LIS3MDL_OUT_X_L | LIS3MDL_AUTO_INC,
          raw,
          sizeof(raw)) != HAL_OK)
  {
      return;
  }

  mag_x = (int16_t)((raw[1] << 8) | raw[0]);
  mag_y = (int16_t)((raw[3] << 8) | raw[2]);
  mag_z = (int16_t)((raw[5] << 8) | raw[4]);
  // TODO: scale (6842 LSB/gauss at default +-4 gauss) + hard/soft-iron calibration
}

static void Read_LPS22DF_Baro(void)
{
//  uint8_t raw[5];
//  if (HAL_I2C_Mem_Read(&hi2c1, LPS22DF_ADDR, LPS22DF_PRESS_OUT_XL,
//                       I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw), I2C_TIMEOUT_MS) != HAL_OK)
//    return;

  uint8_t raw[5];

  if (I2C_Read_IT_Wait(
          LPS22DF_ADDR,
          LPS22DF_PRESS_OUT_XL,
          raw,
          sizeof(raw)) != HAL_OK)
  {
      return;
  }

  int32_t raw_press = (int32_t)((raw[2] << 16) | (raw[1] << 8) | raw[0]);
  int16_t raw_temp  = (int16_t)((raw[4] << 8) | raw[3]);

  pressure_hpa = raw_press / 4096.0f;
  temp_c       = raw_temp / 100.0f;
  // TODO: altitude estimate
}

/* ========================================================================== */
/*  RC input / outputs                                                        */
/* ========================================================================== */

static RCInput RC_FromPpm(const PpmFrame_t *frame)
{
  // Positional initializer: order must match the RCInput fields in receiver.h
  RCInput rc = {
    frame->ch[3], frame->ch[1], frame->ch[0],
    frame->ch[2], frame->ch[4], frame->ch[5], frame->tick_ms
  };
  return rc;
}

/* 1000..2000 us -> 0..100 % */
static uint8_t Throttle_FromRC(uint16_t pulse_us)
{
  int32_t pct = ((int32_t)pulse_us - 1000) / 10;
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

/* 0..100 % -> 1000..2000 us on the ESC (TIM2 CH2, 1 tick = 1 us) */
static void RCPWM_Throttle(uint8_t throttle)
{
  if (throttle > 100)
    throttle = 100;

  uint16_t pulse_us = 1000 + (throttle * 10);

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse_us);
}

/* ========================================================================== */
/*  Control                                                                   */
/* ========================================================================== */

/**
  * Complementary filter: integrate gyro, pull slowly toward the accel's gravity
  * vector. Writes roll_deg / pitch_deg into the sample.
  */
static void Update_Attitude_Complementary(ImuData_t *imu, float dt)
{
  static float est_roll = 0.0f;
  static float est_pitch = 0.0f;
  static uint8_t initialized = 0;

  float accel_roll  = atan2f(imu->ay_g, imu->az_g) * RAD_TO_DEG;
  float accel_pitch = atan2f(-imu->ax_g,
                             sqrtf(imu->ay_g * imu->ay_g + imu->az_g * imu->az_g)) * RAD_TO_DEG;

  if (!initialized)
  {
    // Seed from the accelerometer so we don't start at 0 and slowly converge
    est_roll = accel_roll;
    est_pitch = accel_pitch;
    initialized = 1;
  }
  else
  {
    est_roll  = COMP_FILTER_ALPHA * (est_roll  + imu->gx_dps * dt) + (1.0f - COMP_FILTER_ALPHA) * accel_roll;
    est_pitch = COMP_FILTER_ALPHA * (est_pitch + imu->gy_dps * dt) + (1.0f - COMP_FILTER_ALPHA) * accel_pitch;
  }

  imu->roll_deg  = est_roll;
  imu->pitch_deg = est_pitch;
}

/**
  * FBWA (fly-by-wire A): sticks command a bank/pitch angle instead of a surface
  * deflection. Rewrites rc->roll / rc->pitch in place so servo_mix() is unchanged.
  *
  * Takes rc as a pointer (not a shared global) on purpose: the flight task owns
  * its own copy, so there's no data race with other tasks and nothing to lock.
  *
  * @return 1 if stabilization was applied, 0 for manual passthrough.
  */
static uint8_t Apply_FBWA_Stabilization(RCInput *rc, const ImuData_t *imu)
{
  // Mode switch on aux1. TODO: confirm aux1 is the switch channel on the transmitter.
  if (rc->aux1 < STAB_SWITCH_US)
    return 0;

  // Map sticks (1000..2000 us) to [-1, +1]
  float stick_roll  = (rc->roll  - 1500.0f) / 500.0f;
  float stick_pitch = (rc->pitch - 1500.0f) / 500.0f;

  float target_roll  = stick_roll  * MAX_ROLL_DEG;
  float target_pitch = stick_pitch * MAX_PITCH_DEG;

  // PD control law, normalized output
  float roll_cmd  = KP_ROLL  * (target_roll  - imu->roll_deg)  - KD_ROLL  * imu->gx_dps;
  float pitch_cmd = KP_PITCH * (target_pitch - imu->pitch_deg) - KD_PITCH * imu->gy_dps;

  if (roll_cmd  >  1.0f) roll_cmd  =  1.0f;
  if (roll_cmd  < -1.0f) roll_cmd  = -1.0f;
  if (pitch_cmd >  1.0f) pitch_cmd =  1.0f;
  if (pitch_cmd < -1.0f) pitch_cmd = -1.0f;

  rc->roll  = (uint16_t)(1500.0f + roll_cmd  * 500.0f);
  rc->pitch = (uint16_t)(1500.0f + pitch_cmd * 500.0f);
  return 1;
}

/* ========================================================================== */
/*  RTOS helpers                                                              */
/* ========================================================================== */

/* For length-1 "latest value" queues: replace whatever is there with msg. */
static void Queue_Overwrite(osMessageQueueId_t q, const void *msg)
{
  if (osMessageQueuePut(q, msg, 0U, 0U) != osOK)
  {
    osMessageQueueReset(q);
    osMessageQueuePut(q, msg, 0U, 0U);
  }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  // Unused for now. TODO: heartbeat LED / delete this task in CubeMX.
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the flightControl thread.
*        Fixed 100 Hz loop: latest IMU + latest RC -> failsafe -> FBWA -> mixer + ESC.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
    ImuData_t imu = {0};
    RCInput rc = rc_failsafe;

    uint8_t have_rc = 0;
    uint8_t have_imu = 0;

    uint32_t next_wake = osKernelGetTickCount();

    for (;;)
    {
        next_wake += MS_TO_TICKS(CONTROL_PERIOD_MS);

        // Update local copies if new messages are available.
        if (osMessageQueueGet(
                imuDataQueueHandle, &imu, NULL, 0U) == osOK)
        {
            have_imu = 1;
        }

        if (osMessageQueueGet(
                rcInputQueueHandle, &rc, NULL, 0U) == osOK)
        {
            have_rc = 1;
        }

        // Evaluate freshness using acquisition timestamps.
        uint32_t now = HAL_GetTick();

        uint8_t link_ok = have_rc &&
            (now - rc.tick_ms < RC_FAILSAFE_MS);

        uint8_t imu_ok = have_imu &&
            (now - imu.tick_ms < IMU_STALE_MS);

        // Record how fresh the RC and IMU are
        rc_age_ms = have_rc
            ? now - rc.tick_ms
            : UINT32_MAX;

        imu_age_ms = have_imu
            ? now - imu.tick_ms
            : UINT32_MAX;

        rc_data_valid = link_ok;
        imu_data_valid = imu_ok;

        // RC failsafe takes precedence.
        RCInput cmd = link_ok ? rc : rc_failsafe;

        // Only permit stabilization with valid inputs.
        uint8_t stab = 0;

        if (link_ok && imu_ok)
        {
            stab = Apply_FBWA_Stabilization(&cmd, &imu);
        }

        // Actuator outputs.
        last_out = servo_mix(&cmd);
        last_raw_throttle = cmd.throttle;
        last_throttle = Throttle_FromRC(cmd.throttle);

        RCPWM_Throttle((uint8_t)last_throttle);

        last_rc = cmd;

        // Telemetry.
        Telemetry_t t = {
            .imu = imu,
            .rc = cmd,
            .servos = last_out,
            .throttle_pct = (uint8_t)last_throttle,
            .stab_active = stab,
            .link_ok = link_ok
        };

        (void)osMessageQueuePut(
            telemetryQueueHandle, &t, 0U, 0U);

        osDelayUntil(next_wake);
    }
  /* USER CODE END StartTask02 */
}


/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the imuReading thread.
*        100 Hz: read LSM6DSO, update attitude, publish latest sample.
*        Mag + baro at a slower rate (telemetry only for now).
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
  uint32_t prev_imu_tick = 0;
  uint8_t have_prev_imu = 0;

  ImuData_t imu = {0};
  uint32_t loop = 0;
  uint32_t next_wake = osKernelGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    next_wake += MS_TO_TICKS(IMU_PERIOD_MS);

    if (Read_LSM6DSO(&imu) == HAL_OK)
    {
        float dt = have_prev_imu
            ? (imu.tick_ms - prev_imu_tick) / 1000.0f
            : IMU_PERIOD_MS / 1000.0f;

        prev_imu_tick = imu.tick_ms;
        have_prev_imu = 1;

        Update_Attitude_Complementary(&imu, dt);
        Queue_Overwrite(imuDataQueueHandle, &imu);
        last_imu = imu;
    }

    if (++loop % SLOW_SENSOR_DIVIDER == 0)
    {
      Read_LIS3MDL_Mag();
      Read_LPS22DF_Baro();
    }

    osDelayUntil(next_wake);
  }
  /* USER CODE END StartTask03 */
}

/* USER CODE BEGIN Header_StartTask04 */
/**
* @brief Function implementing the rcInput thread.
*        Waits for PPM frames from the ISR, maps channels to RCInput.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask04 */
void StartTask04(void *argument)
{
  /* USER CODE BEGIN StartTask04 */
  PpmFrame_t frame;
  RCInput rc;

  /* Infinite loop */
  for(;;)
  {
    if (osMessageQueueGet(ppmFrameQueueHandle, &frame, NULL, osWaitForever) == osOK)
    {
      rc = RC_FromPpm(&frame);
      // TODO: deadband / expo / trims here
      Queue_Overwrite(rcInputQueueHandle, &rc);
    }
  }
  /* USER CODE END StartTask04 */
}

/* USER CODE BEGIN Header_StartTask05 */
/**
* @brief Function implementing the telemetry thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask05 */
void StartTask05(void *argument)
{
  /* USER CODE BEGIN StartTask05 */
  Telemetry_t t;

  /* Infinite loop */
  for(;;)
  {
    if (osMessageQueueGet(telemetryQueueHandle, &t, NULL, osWaitForever) == osOK)
    {
      // TODO: format + send over huart2 (or log to SD).
      // Note: snprintf with %f needs a much bigger stack than 128*4 bytes,
      // and -u _printf_float in the linker flags. Consider sending binary instead.
      (void)t;
    }
  }
  /* USER CODE END StartTask05 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
