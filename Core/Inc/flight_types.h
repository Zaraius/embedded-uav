/**
  * @file    flight_types.h
  * @brief   Message types passed between the flight-controller RTOS tasks.
  *
  * These live in their own header (not main.c) so that:
  *  - the CubeMX-generated queue creation code can use sizeof() on them, and
  *  - NUM_CHANNELS is visible before the types that need it.
  *
  * In CubeMX (Middleware > FREERTOS > Tasks and Queues), set each queue's
  * "Item Size" to the matching type name so regeneration keeps the sizes:
  *    ppmFrameQueue  -> PpmFrame_t
  *    imuDataQueue   -> ImuData_t
  *    rcInputQueue   -> RCInput
  *    telemetryQueue -> Telemetry_t
  */
#ifndef FLIGHT_TYPES_H
#define FLIGHT_TYPES_H

#include <stdint.h>
#include "receiver.h"   /* RCInput  */
#include "servo.h"      /* ServoOut */

#define NUM_CHANNELS 8

/* ISR -> rcInput task: one complete, validated PPM frame (pulse widths in us) */
typedef struct
{
  uint16_t ch[NUM_CHANNELS];
  uint32_t tick_ms;
} PpmFrame_t;

/* imuReading task -> flightControl task: scaled IMU sample + attitude estimate */
typedef struct
{
  float ax_g,   ay_g,   az_g;     /* accelerometer, g        */
  float gx_dps, gy_dps, gz_dps;   /* gyro, degrees / second  */
  float roll_deg, pitch_deg;      /* complementary filter    */
  uint32_t tick_ms;
} ImuData_t;

/* flightControl task -> telemetry task: snapshot of one control cycle */
typedef struct
{
  ImuData_t imu;
  RCInput   rc;            /* command actually used (after failsafe / FBWA) */
  ServoOut  servos;
  uint8_t   throttle_pct;
  uint8_t   stab_active;   /* 1 = FBWA engaged, 0 = manual passthrough */
  uint8_t   link_ok;       /* 0 = RC failsafe active */
  uint8_t extra_data; // watchdog, armed, alt hold, failsafe, on offsets 0, 1, 2, 3
} Telemetry_t;

typedef struct
{
    float ax_g, ay_g, az_g;
    float gx_dps, gy_dps, gz_dps;

    float mx_uT, my_uT, mz_uT;

    float pressure_pa;
    float temperature_c;
    float altitude_m;

    uint32_t sim_tick_ms;

} SensorPacket_t;

typedef struct
{
    float altitude_m;
    uint32_t tick_ms;

} AltitudeData_t;

typedef struct
{
    SensorPacket_t sensors;
    uint32_t rx_tick_ms;

} HitlRxSample_t;


#endif /* FLIGHT_TYPES_H */
