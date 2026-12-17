#include "sensors.h"
#include "main.h"
#include "cmsis_os.h"
#include "app_rtos.h"
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "receiver.h"
#include "servo.h"
#include "flight_types.h"
#include "flight_config.h"

extern I2C_HandleTypeDef hi2c1;

/* ---- Task timing ---- */
#define IMU_PERIOD_MS        10       // 100 Hz (sensor ODR is 104 Hz)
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
//#define COMP_FILTER_ALPHA    0.999f    // Gyro weight
#define COMP_FILTER_ALPHA    0.95f    // Gyro weight


#define I2C_READ_DONE       (1U << 0)
#define I2C_READ_ERROR      (1U << 1)
#define I2C_READ_FLAGS      (I2C_READ_DONE | I2C_READ_ERROR)

static float Wrap180(float angle)
{
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

ImuData_t         last_imu;
uint8_t id_lsm6dso = 0;
uint8_t id_lis3mdl = 0;
uint8_t id_lps22df = 0;
volatile uint8_t sensors_ok = 0;      // SENSOR_OK_* bits

/* Slow sensor measurements */
volatile int16_t mag_x;
volatile int16_t mag_y;
volatile int16_t mag_z;
volatile float   pressure_hpa;
volatile float   temp_c;

// I2C related
#if !HITL_MODE
static uint8_t i2c_faulted = 0;
#endif

volatile uint32_t i2c_read_errors = 0;
volatile uint32_t i2c_read_timeouts = 0;
volatile uint32_t i2c_start_errors = 0;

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

/**
  * One-time sensor setup: check WHO_AM_I and write config registers.
  * Called once from main() before the scheduler starts (used to be done on
  * every loop iteration).
  */
void Sensors_Init(void)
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


#if !HITL_MODE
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
  * Read gyro + accel in one 12-byte burst and scale to g / dps.
  * Register order from 0x22: gyro X,Y,Z then accel X,Y,Z (little endian).
  */
static HAL_StatusTypeDef Read_LSM6DSO(ImuData_t *out)
{
  uint8_t raw[12];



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

#endif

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

#if !HITL_MODE
static void Read_LPS22DF_Baro(void)
{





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

}
#endif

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
  float accel_roll = Wrap180(
      atan2f(imu->ay_g, imu->az_g) * RAD_TO_DEG
  );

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

void Sensors_Run(void)
{
  ImuData_t imu = {0};

  uint32_t prev_sample_ms = 0;
  uint8_t first_sample = 1;
  uint32_t slow_sensor_counter = 0;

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
}
