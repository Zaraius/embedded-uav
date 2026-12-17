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
#define RC_FAILSAFE_AUX_US     1500U
#define RC_FAILSAFE_AUX_TOL_US  100U

#define TELEM_WATCHDOG 0U
#define TELEM_FAILSAFE 1U
#define TELEM_ARM 2U
#define TELEM_HOLD 3U

// HITL Simulation
#define HITL_MODE           0
#define HITL_VIRTUAL_RC  0
#define HITL_PHYSICAL_SERVOS 1

#define HITL_TYPE_SENSOR  0x3C
#define HITL_TYPE_RC      0x3D

#if HITL_VIRTUAL_RC && !HITL_MODE
#error "Virtual RC requires HITL"
#endif

#define UART_RX_EVENT       (1U << 0)
#define UART_RX_ERROR       (1U << 1)
#define UART_TX_DONE        (1U << 0)

#define HITL_RX_BUFFER_SIZE 512
#define UART_TX_TIMEOUT_MS  20U

#define TELEMETRY_DIVIDER 10U

// Control loop
#define ENABLE_STABILIZATION  1
#define ENABLE_ALT_HOLD       HITL_MODE

#define ARM_SWITCH_US         1500U
#define ALT_HOLD_SWITCH_US    1500U

#define ARM_THROTTLE_MAX_US   1050U

#define ALT_STALE_MS       500U
#define MAX_ALT_PITCH_DEG  10.0f
#define KP_ALTITUDE        0.02f

#define ROLL_CMD_SIGN     1.0f
#define PITCH_CMD_SIGN    1.0f


/* ---- Task timing ---- */
#define IMU_PERIOD_MS        10       // 100 Hz (sensor ODR is 104 Hz)
#define IMU_GYRO_CAL_SAMPLES 200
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
#define ROLL_MOUNT_BIAS_DEG  1.75f
#define COMP_FILTER_ALPHA    0.95f    // 95% gyro / 5% accel; shorten only after flight logs

// Cap target angles so we don't flip the plane
#define MAX_ROLL_DEG         45.0f
#define MAX_PITCH_DEG        25.0f

// TODO: tune. NOTE: with all gains at 0, stabilized mode holds roll/pitch surfaces
// at neutral and ignores the sticks. Start with small KP (~0.02) and KD = 0.
#define KP_ROLL     0.1f
#define KD_ROLL     0.003f
#define KP_PITCH    0.03f
#define KD_PITCH    0.005f

#define I2C_READ_DONE       (1U << 0)
#define I2C_READ_ERROR      (1U << 1)
#define I2C_READ_FLAGS      (I2C_READ_DONE | I2C_READ_ERROR)

// When an IMU reading is treated as stale (ms)
#define IMU_STALE_MS    100U



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */
#define MS_TO_TICKS(ms)      (((uint32_t)(ms) * osKernelGetTickFreq()) / 1000U)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;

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
/* Definitions for uartTxTask */
osThreadId_t uartTxTaskHandle;
const osThreadAttr_t uartTxTask_attributes = {
  .name = "uartTxTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for hitlRx */
osThreadId_t hitlRxHandle;
const osThreadAttr_t hitlRx_attributes = {
  .name = "hitlRx",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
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

// HITL Simulation
osMessageQueueId_t hitlRxQueueHandle;
osMessageQueueId_t hitlTxQueueHandle;

osMessageQueueId_t virtualRcQueueHandle;
osMessageQueueId_t altitudeQueueHandle;

static uint8_t uart_rx_dma_buffer[512];
static uint8_t uart_tx_buffer[2 + sizeof(Telemetry_t)];

static volatile uint32_t hitl_rx_count = 0;
static volatile uint32_t hitl_tx_count = 0;

static volatile uint32_t hitl_rx_errors = 0;
static volatile uint32_t hitl_tx_errors = 0;
static volatile uint32_t hitl_rx_dropped = 0;
static volatile uint32_t hitl_rx_overruns = 0;

uint8_t watchdog_reset = 0;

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
volatile ImuData_t         last_imu;
ServoOut          last_out;

uint8_t id_lsm6dso = 0;
uint8_t id_lis3mdl = 0;
uint8_t id_lps22df = 0;
volatile uint8_t sensors_ok = 0;      // SENSOR_OK_* bits

// Debug counters
volatile uint32_t dbg_tx_task_started = 0;
volatile uint32_t dbg_tx_dequeued = 0;
volatile uint32_t dbg_tx_ok = 0;
volatile uint32_t dbg_tx_busy = 0;
volatile uint32_t dbg_tx_error = 0;
volatile uint32_t dbg_tx_complete = 0;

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
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_IWDG_Init(void);
void StartDefaultTask(void *argument);
void StartFlightControlTask(void *argument);
void StartIMUReadTask(void *argument);
void StartRCInputTask(void *argument);
void StartUARTTxTask(void *argument);
void StartHITLRx(void *argument);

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

#if HITL_VIRTUAL_RC

static void Publish_VirtualRC(const uint8_t *payload)
{
    RCInput rc;

    memcpy(&rc, payload, sizeof(RCInput));

    /* Validate incoming values */
    if (rc.roll     < 1000 || rc.roll     > 2000 ||
        rc.pitch    < 1000 || rc.pitch    > 2000 ||
        rc.yaw      < 1000 || rc.yaw      > 2000 ||
        rc.throttle < 1000 || rc.throttle > 2000 ||
        rc.aux1     < 1000 || rc.aux1     > 2000 ||
        rc.aux2     < 1000 || rc.aux2     > 2000)
    {
        return;
    }

    /* Use local reception time for freshness */
    rc.tick_ms = HAL_GetTick();

    Queue_Overwrite(virtualRcQueueHandle, &rc);
}

#endif

// UART callbacks
void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef *huart,
    uint16_t Size)
{
    if (huart->Instance == USART2 &&
        hitlRxHandle != NULL)
    {
        osThreadFlagsSet(hitlRxHandle, UART_RX_EVENT);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2 &&
        uartTxTaskHandle != NULL)
    {
        osThreadFlagsSet(uartTxTaskHandle, UART_TX_DONE);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2 &&
        hitlRxHandle != NULL)
    {
        osThreadFlagsSet(hitlRxHandle, UART_RX_ERROR);
    }
}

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
  // Check watchdog reset
  watchdog_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
#ifdef DEBUG
  // Don't use watchdog if in debug mode
    __HAL_DBGMCU_FREEZE_IWDG();
#endif
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

/* Initialize physical control surfaces */
#if !HITL_MODE || HITL_PHYSICAL_SERVOS
    servo_init();
#endif

/* Initialize physical propulsion and sensors */
#if !HITL_MODE
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    RCPWM_Throttle(0);

    Sensors_Init();

    // If a watchdog reset triggered, we're likely in the air
    // Blocking delay would be bad in this case
    if (!watchdog_reset) {
          HAL_Delay(5000);
    }

#endif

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

  altitudeQueueHandle = osMessageQueueNew(
      1, sizeof(AltitudeData_t), NULL
  );

  if (altitudeQueueHandle == NULL)
      Error_Handler();

#if HITL_MODE
hitlTxQueueHandle = osMessageQueueNew(
    1, sizeof(Telemetry_t), NULL
);

if (hitlTxQueueHandle == NULL)
{
    Error_Handler();
}
#endif

#if !HITL_VIRTUAL_RC
  // Start PPM capture only once the queue the ISR writes into exists
  if (HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  hitlRxQueueHandle = osMessageQueueNew(
      4, sizeof(HitlRxSample_t), NULL
  );

  if (hitlRxQueueHandle == NULL)
  {
      Error_Handler();
  }

#if HITL_VIRTUAL_RC

  virtualRcQueueHandle = osMessageQueueNew(
      1, sizeof(RCInput), NULL
  );

  if (virtualRcQueueHandle == NULL)
      Error_Handler();

#endif
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of flightControl */
  flightControlHandle = osThreadNew(StartFlightControlTask, NULL, &flightControl_attributes);

  /* creation of imuReading */
  imuReadingHandle = osThreadNew(StartIMUReadTask, NULL, &imuReading_attributes);

  /* creation of rcInput */
  rcInputHandle = osThreadNew(StartRCInputTask, NULL, &rcInput_attributes);

  /* creation of uartTxTask */
  uartTxTaskHandle = osThreadNew(StartUARTTxTask, NULL, &uartTxTask_attributes);

  /* creation of hitlRx */
  hitlRxHandle = osThreadNew(StartHITLRx, NULL, &hitlRx_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */


  // Initialize watchdog before starting RTOS
  MX_IWDG_Init();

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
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
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
  hiwdg.Init.Reload = 499;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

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
// Helper functions
static float Clamp(float x, float min, float max)
{
    if (x < min) return min;
    if (x > max) return max;

    return x;
}

static float PWM_ToNormalized(uint16_t pwm)
{
    return Clamp(
        (pwm - 1500.0f) / 500.0f,
        -1.0f, 1.0f
    );
}

static uint16_t Normalized_ToPWM(float u)
{
    u = Clamp(u, -1.0f, 1.0f);

    return (uint16_t)(1500.0f + 500.0f * u);
}

static float Wrap180(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}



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

static void Publish_Altitude(float pressure, uint32_t tick_ms)
{
    if (!isfinite(pressure) || pressure <= 0.0f)
        return;

    AltitudeData_t alt = {
        .altitude_m = 44330.0f * (
            1.0f - powf(pressure / 1013.25f, 0.1903f)
        ),
        .tick_ms = tick_ms
    };

    Queue_Overwrite(altitudeQueueHandle, &alt);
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
  Publish_Altitude(pressure_hpa, HAL_GetTick());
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

  // Accel convention: level roll is zero, positive roll is +Y toward down.
  float accel_roll = atan2f(imu->ay_g, imu->az_g) * RAD_TO_DEG
                    - ROLL_MOUNT_BIAS_DEG;

  float accel_pitch = atan2f(
      imu->ax_g,
      sqrtf(imu->ay_g * imu->ay_g +
            imu->az_g * imu->az_g)
  ) * RAD_TO_DEG;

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

  est_roll = Wrap180(est_roll);

  imu->roll_deg  = est_roll;
  imu->pitch_deg = est_pitch;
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

/* USER CODE BEGIN Header_StartFlightControlTask */
/**
* @brief Function implementing the flightControl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFlightControlTask */
void StartFlightControlTask(void *argument)
{
  /* USER CODE BEGIN StartFlightControlTask */
  RCInput rc = rc_failsafe;
  ImuData_t imu = {0};
  AltitudeData_t alt = {0};

  uint8_t have_rc = 0;
  uint8_t have_imu = 0;
  uint8_t have_alt = 0;

  uint8_t alt_hold_active = 0;

  float target_altitude = 0.0f;
  float trim_pitch = 0.0f;

  uint32_t telemetry_counter = 0;

  const uint32_t period =
      MS_TO_TICKS(CONTROL_PERIOD_MS);

  uint32_t next_wake = osKernelGetTickCount();

  uint8_t armed = 0;
  uint8_t arm_ready = 0;
  /* Infinite loop */
  for(;;)
  {
  /* ==========================================
    * 1. Read queues without blocking
    * ========================================== */

    if (osMessageQueueGet(
            rcInputQueueHandle,
            &rc, NULL, 0U) == osOK)
    {
        have_rc = 1;
    }

    if (osMessageQueueGet(
            imuDataQueueHandle,
            &imu, NULL, 0U) == osOK)
    {
        have_imu = 1;
    }

    if (osMessageQueueGet(
            altitudeQueueHandle,
            &alt, NULL, 0U) == osOK)
    {
        have_alt = 1;
    }

    /* ==========================================
      * 2. Check data freshness
      * ========================================== */

    uint32_t now = HAL_GetTick();

    rc_age_ms = have_rc
        ? now - rc.tick_ms
        : UINT32_MAX;

    imu_age_ms = have_imu
        ? now - imu.tick_ms
        : UINT32_MAX;

    uint32_t alt_age_ms = have_alt
        ? now - alt.tick_ms
        : UINT32_MAX;
    
    // aux1 too close to RC_FAILSAFE_AUX_US indicates failsafe output from the receiver
    uint8_t receiver_failsafe =
      have_rc &&
      rc.aux1 >= (RC_FAILSAFE_AUX_US - RC_FAILSAFE_AUX_TOL_US) &&
      rc.aux1 <= (RC_FAILSAFE_AUX_US + RC_FAILSAFE_AUX_TOL_US);

    rc_data_valid =
      have_rc &&
      rc_age_ms < RC_FAILSAFE_MS &&
      !receiver_failsafe;

    imu_data_valid =
        have_imu &&
        imu_age_ms < IMU_STALE_MS &&
        isfinite(imu.roll_deg) &&
        isfinite(imu.pitch_deg) &&
        isfinite(imu.gx_dps) &&
        isfinite(imu.gy_dps);

    uint8_t alt_valid =
        have_alt &&
        alt_age_ms < ALT_STALE_MS &&
        isfinite(alt.altitude_m);

    // Check arm/disarm state
    if (!rc_data_valid)
    {
        // Disarm on RC link loss
        armed = 0;
        arm_ready = 0;
    }
    else if (rc.aux1 < ARM_SWITCH_US)
    {
        // Explicit disarm request
        armed = 0;
        arm_ready = 1;
    }
    else if (arm_ready)
    {
        // Attempt arming only once per switch transition
        arm_ready = 0;

        if (rc.throttle <= ARM_THROTTLE_MAX_US &&
            (!ENABLE_STABILIZATION || imu_data_valid))
        {
            armed = 1;
        }
    }

    /* ==========================================
      * 3. Determine operating mode
      * ========================================== */

    RCInput cmd = rc_data_valid ? rc : rc_failsafe;

    /* Requested operating modes */
    uint8_t stab_requested =
        ENABLE_STABILIZATION;

    uint8_t alt_hold_requested =
        ENABLE_ALT_HOLD &&
        armed &&
        stab_requested &&
        rc_data_valid &&
        cmd.aux2 > ALT_HOLD_SWITCH_US;

    /* Determine whether required data is missing */
    uint8_t failsafe_required =
        !rc_data_valid ||
        (stab_requested && !imu_data_valid) ||
        (alt_hold_requested && !alt_valid);

    /* Determine which controllers can actually run */
    uint8_t stab_active =
        stab_requested &&
        rc_data_valid &&
        imu_data_valid &&
        !failsafe_required;

    uint8_t alt_hold_next =
        alt_hold_requested &&
        stab_active &&
        alt_valid;

    /* Capture altitude when entering altitude hold */
    if (alt_hold_next && !alt_hold_active)
    {
        target_altitude = alt.altitude_m;

        trim_pitch = Clamp(
            imu.pitch_deg,
            -MAX_ALT_PITCH_DEG,
            MAX_ALT_PITCH_DEG
        );
    }

    alt_hold_active = alt_hold_next;

    /* ==========================================
      * 4. Stabilization and altitude control
      * ========================================== */

    if (stab_active)
    {
        float target_roll =
            PWM_ToNormalized(cmd.roll)
            * MAX_ROLL_DEG;

        float target_pitch =
            PWM_ToNormalized(cmd.pitch)
            * MAX_PITCH_DEG;

        /* Outer altitude controller */
        if (alt_hold_active)
        {
            float altitude_error =
                target_altitude - alt.altitude_m;

            target_pitch = Clamp(
                trim_pitch +
                KP_ALTITUDE * altitude_error,
                -MAX_ALT_PITCH_DEG,
                  MAX_ALT_PITCH_DEG
            );
        }

        /* Inner attitude controllers */
        float roll_error = Wrap180(target_roll - imu.roll_deg);

        float roll_u =
            KP_ROLL * roll_error
            - KD_ROLL * imu.gx_dps;

        float pitch_u =
            KP_PITCH * (target_pitch - imu.pitch_deg)
            - KD_PITCH * imu.gy_dps;

        cmd.roll = Normalized_ToPWM(
            ROLL_CMD_SIGN * roll_u
        );

        cmd.pitch = Normalized_ToPWM(
            PITCH_CMD_SIGN * pitch_u
        );
    }

    /* ==========================================
    * 5. Apply failsafe and disarm overrides
    * ========================================== */

    if (failsafe_required)
    {
        cmd.throttle = 1000U;
        cmd.pitch    = 1500U;
        cmd.roll     = 1500U;
        cmd.yaw      = 1500U;
    }

    if (!armed)
    {
        cmd.throttle = 1000U;
    }

    /* Mix and convert final commands */
    ServoOut out = servo_mix(&cmd);

    uint8_t throttle =
        Throttle_FromRC(cmd.throttle);

    /* ==========================================
    * 6. Physical actuator outputs
    * ========================================== */

    #if !HITL_MODE || HITL_PHYSICAL_SERVOS

    servo_set(
        out.left_aileron,
        out.right_aileron,
        out.left_vtail,
        out.right_vtail
    );

    #endif

    #if !HITL_MODE

    RCPWM_Throttle(throttle);

    #endif

    /* ==========================================
      * 7. Construct and publish telemetry
      * ========================================== */

    Telemetry_t t = {0};

    t.imu = imu;
    //t.rc = cmd;
    t.rc = rc; // transmit raw RC input
    t.servos = out;
    t.throttle_pct = throttle;
    t.stab_active = stab_active;
    t.link_ok = rc_data_valid;
    t.extra_data |= (!!watchdog_reset) << TELEM_WATCHDOG;
    t.extra_data |= (!!failsafe_required) << TELEM_FAILSAFE;
    t.extra_data |= (!!armed) << TELEM_ARM;
    t.extra_data |= (!!alt_hold_active) << TELEM_HOLD;

    #if HITL_MODE

    Queue_Overwrite(hitlTxQueueHandle, &t);

    #else

    if (++telemetry_counter >= TELEMETRY_DIVIDER)
    {
        telemetry_counter = 0;

        osMessageQueuePut(
            telemetryQueueHandle,
            &t, 0U, 0U
        );
    }

    #endif

    /* Debug variables */
    last_rc = rc;
    last_out = out;
    last_throttle = throttle;

    /* ==========================================
      * 8. Maintain periodic execution
      * ========================================== */

    next_wake += period;

    uint32_t tick = osKernelGetTickCount();

    // Feed the watchdog only on successful control task run
    // Watchdog alive even if data is stale --- software checks deal with stale data
    HAL_IWDG_Refresh(&hiwdg);

    if ((int32_t)(next_wake - tick) > 0)
    {
        osDelayUntil(next_wake);
    }
    else
    {
        // Missed deadline: avoid catch-up iterations.
        next_wake = tick + period;
        osDelayUntil(next_wake);
    }
  }
  /* USER CODE END StartFlightControlTask */
}

/* USER CODE BEGIN Header_StartIMUReadTask */
/**
* @brief Function implementing the imuReading thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartIMUReadTask */
void StartIMUReadTask(void *argument)
{
  /* USER CODE BEGIN StartIMUReadTask */
  ImuData_t imu = {0};

  uint32_t prev_sample_ms = 0;
  uint8_t first_sample = 1;
  uint32_t slow_sensor_counter = 0;

  float gyro_bias_gx = 0.0f;
  float gyro_bias_gy = 0.0f;
  float gyro_bias_gz = 0.0f;
  float gyro_cal_gx_sum = 0.0f;
  float gyro_cal_gy_sum = 0.0f;
  float gyro_cal_gz_sum = 0.0f;
  uint16_t gyro_cal_count = 0;
  // ponytail: assumes the board is still for 200 samples at startup; repeat calibration if it moves
#if !HITL_MODE
// Periodic if not in HITL (thus, set period and next wait)
// If in HITL mode, sensor readings are event driven (dependent on UART Rx)
  const uint32_t period = MS_TO_TICKS(IMU_PERIOD_MS);
  uint32_t next_wake = osKernelGetTickCount();
#endif
  /* Infinite loop */
  for(;;)
  {
    uint32_t sample_ms;

#if HITL_MODE

    /* Wait for simulated sensor measurements */
    HitlRxSample_t sample;

    if (osMessageQueueGet(
            hitlRxQueueHandle,
            &sample,
            NULL,
            MS_TO_TICKS(20)) != osOK)
    {
        continue;
    }

    imu.ax_g = sample.sensors.ax_g;
    imu.ay_g = sample.sensors.ay_g;
    imu.az_g = sample.sensors.az_g;

    imu.gx_dps = sample.sensors.gx_dps;
    imu.gy_dps = sample.sensors.gy_dps;
    imu.gz_dps = sample.sensors.gz_dps;

    // Local timestamp for freshness checks
    imu.tick_ms = sample.rx_tick_ms;

    // Simulation timestamp for integration
    sample_ms = sample.sensors.sim_tick_ms;

#else

    /* Maintain periodic acquisition */
    uint32_t now = osKernelGetTickCount();

    if ((int32_t)(next_wake - now) > 0)
    {
        osDelayUntil(next_wake);
    }
    else
    {
        // Resynchronize if we missed the deadline
        next_wake = now;
    }

    next_wake += period;

    /* Read physical accelerometer and gyroscope */
    if (Read_LSM6DSO(&imu) != HAL_OK)
    {
        continue;
    }

    sample_ms = imu.tick_ms;

    // Startup-only calibration; no filter integration until 200 static samples are averaged.
    if (gyro_cal_count < IMU_GYRO_CAL_SAMPLES)
    {
      gyro_cal_gx_sum += imu.gx_dps;
      gyro_cal_gy_sum += imu.gy_dps;
      gyro_cal_gz_sum += imu.gz_dps;
      gyro_cal_count++;

      if (gyro_cal_count == IMU_GYRO_CAL_SAMPLES)
      {
        gyro_bias_gx = gyro_cal_gx_sum / IMU_GYRO_CAL_SAMPLES;
        gyro_bias_gy = gyro_cal_gy_sum / IMU_GYRO_CAL_SAMPLES;
        gyro_bias_gz = gyro_cal_gz_sum / IMU_GYRO_CAL_SAMPLES;
      }

      continue;
    }

    imu.gx_dps -= gyro_bias_gx;
    imu.gy_dps -= gyro_bias_gy;
    imu.gz_dps -= gyro_bias_gz;

#endif

    /* Calculate actual sample interval */
    float dt = IMU_PERIOD_MS / 1000.0f;

    if (!first_sample)
    {
        uint32_t elapsed_ms = sample_ms - prev_sample_ms;

        if (elapsed_ms == 0)
            continue;

        dt = elapsed_ms / 1000.0f;
    }

    prev_sample_ms = sample_ms;
    first_sample = 0;

    /* Estimate attitude */
    Update_Attitude_Complementary(&imu, dt);

    /* Publish to flight control task */
    Queue_Overwrite(imuDataQueueHandle, &imu);

    /* Debug / live-watch variable */
    last_imu = imu;

    /* Read slower sensors at approximately 10 Hz */
    if (++slow_sensor_counter >= SLOW_SENSOR_DIVIDER)
    {
        slow_sensor_counter = 0;

#if HITL_MODE

        pressure_hpa = sample.sensors.pressure_pa / 100.0f;
        temp_c = sample.sensors.temperature_c;

        Publish_Altitude(pressure_hpa, sample.rx_tick_ms);

        // Simulated magnetometer data is available
        // in sample.sensors.mx_uT, my_uT, mz_uT.

#else

        Read_LIS3MDL_Mag();
        Read_LPS22DF_Baro();

#endif
        }
  }
  /* USER CODE END StartIMUReadTask */
}

/* USER CODE BEGIN Header_StartRCInputTask */
/**
* @brief Function implementing the rcInput thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRCInputTask */
void StartRCInputTask(void *argument)
{
  /* USER CODE BEGIN StartRCInputTask */
	RCInput rc;

#if !HITL_VIRTUAL_RC
	PpmFrame_t frame;
#endif
  /* Infinite loop */
  for(;;)
  {

#if HITL_VIRTUAL_RC

    /* Receive virtual RC command from UART */
    if (osMessageQueueGet(
            virtualRcQueueHandle,
            &rc,
            NULL,
            osWaitForever) != osOK)
    {
        continue;
    }

#else

    /* Receive decoded physical PPM frame */
    if (osMessageQueueGet(
            ppmFrameQueueHandle,
            &frame,
            NULL,
            osWaitForever) != osOK)
    {
        continue;
    }

    /* Convert PPM channels into RCInput */
    rc = RC_FromPpm(&frame);

#endif

    /* Publish latest RC command */
    Queue_Overwrite(rcInputQueueHandle, &rc);
  }
  /* USER CODE END StartRCInputTask */
}

/* USER CODE BEGIN Header_StartUARTTxTask */
/**
* @brief Function implementing the uartTxTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUARTTxTask */
void StartUARTTxTask(void *argument)
{
  /* USER CODE BEGIN StartUARTTxTask */
  Telemetry_t packet;
  uint32_t telemetry_counter = 0;

#if HITL_MODE
    osThreadSetPriority(
        osThreadGetId(), osPriorityAboveNormal
    );

    osMessageQueueId_t txQueue = hitlTxQueueHandle;
#else
    osThreadSetPriority(
        osThreadGetId(), osPriorityLow
    );

    osMessageQueueId_t txQueue = telemetryQueueHandle;
#endif

    dbg_tx_task_started++;
  /* Infinite loop */
  for(;;)
  {
    // Wait for a new control cycle's telemetry
    if (osMessageQueueGet(
          txQueue,
          &packet,
          NULL,
          osWaitForever) != osOK)
    {
        continue;
    }
    dbg_tx_dequeued++;

    // Add sentinel
    uart_tx_buffer[0] = 0xAA;
    uart_tx_buffer[1] = 0x55;

    // Serialize telemetry directly into DMA buffer
    memcpy(
        &uart_tx_buffer[2],
        &packet,
        sizeof(packet)
    );

    // Clear any previous completion flag
    osThreadFlagsClear(UART_TX_DONE);

    // Begin nonblocking DMA transmission
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(
      &huart2,
      uart_tx_buffer,
      sizeof(uart_tx_buffer)
    );

    if (status != HAL_OK) {
      hitl_tx_errors++;
      dbg_tx_error++;
      continue;
    } else {
      dbg_tx_ok++;
    }


    // Block until the UART finishes transmitting
    uint32_t flags = osThreadFlagsWait(
        UART_TX_DONE,
        osFlagsWaitAny,
        MS_TO_TICKS(UART_TX_TIMEOUT_MS)
    );

    if (flags & osFlagsError)
    {
        hitl_tx_errors++;

        // Stop outstanding transmission before reusing buffer
        if (HAL_UART_AbortTransmit(&huart2) != HAL_OK)
            osThreadExit();

        continue;
    }

    hitl_tx_count++;
  }
  /* USER CODE END StartUARTTxTask */
}

/* USER CODE BEGIN Header_StartHITLRx */
/**
* @brief Function implementing the hitlRx thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartHITLRx */
void StartHITLRx(void *argument)
{
  /* USER CODE BEGIN StartHITLRx */
  static const uint8_t sentinel_prefix[] = {
      0xA5, 0x5A, 0xC3
  };

  uint8_t payload[sizeof(SensorPacket_t)];

  uint16_t read_pos = 0;
  uint16_t payload_idx = 0;
  uint16_t payload_size = 0;

  uint8_t sentinel_idx = 0;
  uint8_t packet_type = 0;

  HitlRxSample_t sample;

  if (!HITL_MODE)
      osThreadExit();

  // Start continuous circular DMA reception
  if (HAL_UARTEx_ReceiveToIdle_DMA(
          &huart2,
          uart_rx_dma_buffer,
          HITL_RX_BUFFER_SIZE) != HAL_OK)
  {
      hitl_rx_errors++;
      osThreadExit();
  }

  uint32_t last_drain_ms = HAL_GetTick();
  /* Infinite loop */
  for(;;)
  {
    // Wake on UART/DMA event, or periodically as a fallback
    uint32_t flags = osThreadFlagsWait(
        UART_RX_EVENT | UART_RX_ERROR,
        osFlagsWaitAny,
        MS_TO_TICKS(5)
    );

    // Recover from UART reception errors
    if (!(flags & osFlagsError) &&
        (flags & UART_RX_ERROR))
    {
        hitl_rx_errors++;

        if (HAL_UART_AbortReceive(&huart2) != HAL_OK)
            osThreadExit();

        read_pos = 0;
        payload_idx = 0;
        sentinel_idx = 0;

        osThreadFlagsClear(
            UART_RX_EVENT | UART_RX_ERROR
        );

        if (HAL_UARTEx_ReceiveToIdle_DMA(
                &huart2,
                uart_rx_dma_buffer,
                HITL_RX_BUFFER_SIZE) != HAL_OK)
        {
            osThreadExit();
        }

        last_drain_ms = HAL_GetTick();
        continue;
    }

    // Determine the DMA's current write position
    uint16_t write_pos =
        HITL_RX_BUFFER_SIZE -
        __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);

    write_pos %= HITL_RX_BUFFER_SIZE;

    uint32_t now_ms = HAL_GetTick();

    // Conservative overrun protection at 115200 baud
    if ((uint32_t)(now_ms - last_drain_ms) >= 40U)
    {
        hitl_rx_overruns++;

        read_pos = write_pos;
        payload_idx = 0;
        sentinel_idx = 0;
        payload_size = 0;
        packet_type = 0;
    }

    last_drain_ms = now_ms;

    // Process all newly received bytes
    while (read_pos != write_pos)
    {
        uint8_t byte =
            ((volatile uint8_t *)uart_rx_dma_buffer)[read_pos];

        read_pos = (read_pos + 1) % HITL_RX_BUFFER_SIZE;

        /* ==========================================
        * State 1: Search for common sentinel prefix
        * ========================================== */

        if (sentinel_idx < sizeof(sentinel_prefix))
        {
            if (byte == sentinel_prefix[sentinel_idx])
            {
                sentinel_idx++;
            }
            else
            {
                sentinel_idx =
                    (byte == sentinel_prefix[0]) ? 1 : 0;
            }

            continue;
        }

        /* ==========================================
        * State 2: Determine packet type and length
        * ========================================== */

        if (sentinel_idx == sizeof(sentinel_prefix))
        {
            switch (byte)
            {
                case HITL_TYPE_SENSOR:
                    payload_size = sizeof(SensorPacket_t);
                    break;

                case HITL_TYPE_RC:
                    payload_size = sizeof(RCInput);
                    break;

                default:
                    // Invalid packet type; restart search
                    sentinel_idx =
                        (byte == sentinel_prefix[0]) ? 1 : 0;

                    continue;
            }

            packet_type = byte;
            payload_idx = 0;
            sentinel_idx++;

            continue;
        }

        /* ==========================================
        * State 3: Accumulate payload
        * ========================================== */

        payload[payload_idx++] = byte;

        if (payload_idx < payload_size)
            continue;

        /* ==========================================
        * State 4: Dispatch complete packet
        * ========================================== */

        switch (packet_type)
        {
            case HITL_TYPE_SENSOR:

                memcpy(
                    &sample.sensors,
                    payload,
                    sizeof(SensorPacket_t)
                );

                sample.rx_tick_ms = HAL_GetTick();

                if (osMessageQueuePut(
                        hitlRxQueueHandle,
                        &sample,
                        0U,
                        0U) != osOK)
                {
                    hitl_rx_dropped++;
                }
                else
                {
                    hitl_rx_count++;
                }

                break;

            case HITL_TYPE_RC:

#if HITL_VIRTUAL_RC

                Publish_VirtualRC(payload);

#endif

                break;
        }

        /* Reset parser for next packet */
        payload_idx = 0;
        payload_size = 0;
        sentinel_idx = 0;
        packet_type = 0;
    }
  }
  /* USER CODE END StartHITLRx */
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
