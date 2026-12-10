/* USER CODE BEGIN Header */
/**
  ******************************************************************************
- @file           : main.c
- @brief          : Main program body
  ******************************************************************************
- @attention
  *
- Copyright (c) 2026 STMicroelectronics.
- All rights reserved.
  *
- This software is licensed under terms that can be found in the LICENSE file
- in the root directory of this software component.
- If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdint.h"
#include "receiver.h"
#include "servo.h"
#include "math.h"
#include "stdio.h"
#include "string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define NUM_CHANNELS 8
#define SYNC_GAP_US  3000
#define MIN_PULSE_US 900
#define MAX_PULSE_US 2100
// Define 8-bit shifted addresses (using default SA0 High values)
#define LSM6DSO_ADDR  (0x6B << 1)
#define LIS3MDL_ADDR  (0x1E << 1)
#define LPS22DF_ADDR  (0x5D << 1)

#define WHO_AM_I_REG  0x0F

#define RAD_TO_DEG   57.2957795f
// cap out so we don't flip the plane
#define MAX_ROLL_DEG 45.0f
#define MAX_PITCH_DEG 25.0f

#define KP_ROLL = 0.0f
#define KD_ROLL = 0.0f
#define KP_PITCH = 0.0f
#define KD_PITCH = 0.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint16_t ppm_channels[NUM_CHANNELS];
volatile uint32_t ppm_last_frame_ms;
volatile uint8_t ppm_frame_ready = 0;

volatile uint32_t count_RC_in = 0;

static uint16_t buffer[NUM_CHANNELS];
static uint8_t channel_idx = 0;
static uint8_t synced = 0;

ServoOut last_out;
uint8_t id_lsm6dso = 0;
uint8_t id_lis3mdl = 0;
uint8_t id_lps22df = 0;

uint8_t ctrl_val = 0x40; // 104 Hz Output Data Rate
volatile uint8_t accel_raw[6];
volatile uint8_t imu_raw[12];
volatile int16_t accel_x;
volatile int16_t accel_y;
volatile int16_t accel_z;

volatile int16_t gyro_x;
volatile int16_t gyro_y;
volatile int16_t gyro_z;

uint8_t mag_mode = 0x00; // Continuous conversion mode
uint8_t mag_raw[6];

volatile int16_t mag_x;
volatile int16_t mag_y;
volatile int16_t mag_z;

uint8_t baro_cfg = 0x18; // 25 Hz ODR
uint8_t baro_raw[5];
int32_t raw_press;
volatile float pressure_hpa;
int16_t raw_temp;
volatile float temp_c;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Read_Sensor_IDs(void);
static void Read_LSM6DSO_Accel(void);
static void Read_LIS3MDL_Mag(void);
static void Read_LPS22DF_Baro(void);
static void RCPWM_Throttle(uint8_t throttle);
static void Update_Attitude_Complementary(float dt);
volatile int last_throttle = 0;
volatile int last_raw_throttle = 0;
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1 ||
        htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1)
        return;

    count_RC_in++;
    uint32_t dt = HAL_TIM_ReadCapturedValue(
        htim, TIM_CHANNEL_1);

    if (dt > SYNC_GAP_US)
    {
        // Publish the previous frame if complete (we got all channels)
        if (synced && channel_idx == NUM_CHANNELS)
        {
            for (int i = 0; i < NUM_CHANNELS; i++)
                ppm_channels[i] = buffer[i];

            ppm_last_frame_ms = HAL_GetTick();
            ppm_frame_ready = 1;
        }

        channel_idx = 0;
        synced = 1;
    }
    else if (synced)
    {
        if (channel_idx < NUM_CHANNELS &&
            dt >= MIN_PULSE_US &&
            dt <= MAX_PULSE_US)
        {
            buffer[channel_idx++] = dt;
        }
        else
        {
            // Invalid frame; wait for next sync gap.
            synced = 0;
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
  HAL_StatusTypeDef ppm_status = HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
  servo_init();
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  RCPWM_Throttle(0);
  HAL_Delay(5000);
  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    Read_Sensor_IDs();
    Read_LSM6DSO_Accel();
    Read_LIS3MDL_Mag();
    Read_LPS22DF_Baro();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (ppm_frame_ready) {
		  RCInput rc_in = {ppm_channels[3],ppm_channels[1],ppm_channels[0],ppm_channels[2],ppm_channels[4],ppm_channels[5]};
		  last_out = servo_mix(&rc_in);

		  int16_t throttle = rc_in.throttle;
		  last_raw_throttle = throttle;
		  throttle = (throttle - 1000) / 10;
		  if (throttle < 0) {
			  throttle = 0;
		  }
		  if (throttle > 100) {
			  throttle = 100;
		  }
		  last_throttle = throttle;
		  RCPWM_Throttle(throttle);
	  }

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
static void Read_Sensor_IDs(void)
{
  HAL_I2C_Mem_Read(&hi2c1, LSM6DSO_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id_lsm6dso, 1, HAL_MAX_DELAY);
  HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id_lis3mdl, 1, HAL_MAX_DELAY);
  HAL_I2C_Mem_Read(&hi2c1, LPS22DF_ADDR, WHO_AM_I_REG, I2C_MEMADD_SIZE_8BIT, &id_lps22df, 1, HAL_MAX_DELAY);
}

static void Read_LSM6DSO_Accel(void)
{
  HAL_I2C_Mem_Write(&hi2c1, LSM6DSO_ADDR, 0x10, I2C_MEMADD_SIZE_8BIT, &ctrl_val, 1, HAL_MAX_DELAY); // Accel
  HAL_I2C_Mem_Write(&hi2c1, LSM6DSO_ADDR, 0x11, I2C_MEMADD_SIZE_8BIT, &ctrl_val, 1, HAL_MAX_DELAY); // Gyro

  HAL_I2C_Mem_Read(&hi2c1, LSM6DSO_ADDR, 0x22, I2C_MEMADD_SIZE_8BIT, imu_raw, 12, HAL_MAX_DELAY);

  gyro_x  = (int16_t)((imu_raw[1]  << 8) | imu_raw[0]);
  gyro_y  = (int16_t)((imu_raw[3]  << 8) | imu_raw[2]);
  gyro_z  = (int16_t)((imu_raw[5]  << 8) | imu_raw[4]);

  accel_x = (int16_t)((accel_raw[1] << 8) | accel_raw[0]);
  accel_y = (int16_t)((accel_raw[3] << 8) | accel_raw[2]);
  accel_z = (int16_t)((accel_raw[5] << 8) | accel_raw[4]);
}

static void Read_LIS3MDL_Mag(void)
{
  // magnometer
  HAL_I2C_Mem_Write(&hi2c1, LIS3MDL_ADDR, 0x22, I2C_MEMADD_SIZE_8BIT, &mag_mode, 1, HAL_MAX_DELAY);
  HAL_I2C_Mem_Read(&hi2c1, LIS3MDL_ADDR, 0x28, I2C_MEMADD_SIZE_8BIT, mag_raw, 6, HAL_MAX_DELAY);

  mag_x = (int16_t)((mag_raw[1] << 8) | mag_raw[0]);
  mag_y = (int16_t)((mag_raw[3] << 8) | mag_raw[2]);
  mag_z = (int16_t)((mag_raw[5] << 8) | mag_raw[4]);
}

static void Read_LPS22DF_Baro(void)
{
	// barometer + temperature
	HAL_I2C_Mem_Write(&hi2c1, LPS22DF_ADDR, 0x10, I2C_MEMADD_SIZE_8BIT, &baro_cfg, 1, HAL_MAX_DELAY);
	HAL_I2C_Mem_Read(&hi2c1, LPS22DF_ADDR, 0x28, I2C_MEMADD_SIZE_8BIT, baro_raw, 5, 100);

	raw_press = (int32_t)((baro_raw[2] << 16) | (baro_raw[1] << 8) | baro_raw[0]);
	pressure_hpa = raw_press / 4096.0f;

	raw_temp = (int16_t)((baro_raw[4] << 8) | baro_raw[3]);
	temp_c = raw_temp / 100.0f; // Degrees Celsius
}

static void RCPWM_Throttle(uint8_t throttle)
{
	if (throttle > 100)
		throttle = 100;

	uint16_t pulse_us = 1000 + (throttle * 10);

	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse_us);
}

static void Update_Attitude_Complementary(float dt)
{
    float accel_roll  = atan2f(ay_g, az_g) * RAD_TO_DEG;
    float accel_pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g)) * RAD_TO_DEG;

    // 98% gyro integration + 2% accelerometer gravity correction
    // TODO look at if this ratio makes sense 98 2
    est_roll  = 0.98f * (est_roll  + gx_dps * dt) + 0.02f * accel_roll;
    est_pitch = 0.98f * (est_pitch + gy_dps * dt) + 0.02f * accel_pitch;
}

static void Apply_FBWA_Stabilization(RCInput *rc, float dt)
{
	// Safety Switch on Channel 5 (aux1): < 1500 us = Pure Manual Passthrough
	// find what it actually is, idk if aux1 is correct, also why are we passing in a variable instead of using a shared variable
    if (rc->aux1 < 1500)
        return;

    // Map RC sticks (1000..2000 us) to [-1.0, +1.0]
    float stick_roll  = (rc->roll  - 1500.0f) / 500.0f;
    float stick_pitch = (rc->pitch - 1500.0f) / 500.0f;

    // Target angles in degrees
    float target_roll  = stick_roll  * MAX_ROLL_DEG;
    float target_pitch = stick_pitch * MAX_PITCH_DEG;

    // PD Control Law (normalized output [-1.0, +1.0])
    float roll_cmd  = KP_ROLL  * (target_roll  - est_roll)  - KD_ROLL  * gx_dps;
    float pitch_cmd = KP_PITCH * (target_pitch - est_pitch) - KD_PITCH * gy_dps;

    // Clamp to [-1.0, +1.0]
    if (roll_cmd > 1.0f)  roll_cmd = 1.0f;
    if (roll_cmd < -1.0f) roll_cmd = -1.0f;
    if (pitch_cmd > 1.0f)  pitch_cmd = 1.0f;
    if (pitch_cmd < -1.0f) pitch_cmd = -1.0f;

    // Convert back to 1000..2000 us so servo_mix() works identically
    rc->roll  = (uint16_t)(1500.0f + roll_cmd  * 500.0f);
    rc->pitch = (uint16_t)(1500.0f + pitch_cmd * 500.0f);
}
/* USER CODE END 4 */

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
