#ifndef SERVO_H
#define SERVO_H
#include "stm32f4xx_hal.h"
#include "receiver.h"
#include <stdint.h>


#define LEFT_AILERON_CHANNEL  TIM_CHANNEL_3
#define RIGHT_AILERON_CHANNEL TIM_CHANNEL_1
#define LEFT_RUDDERVATOR_CHANNEL  TIM_CHANNEL_2
#define RIGHT_RUDDERVATOR_CHANNEL  TIM_CHANNEL_4

typedef enum {
	SERVO_LEFT_AILERON = 0,
	SERVO_RIGHT_AILERON,
	SERVO_LEFT_RUDDERVATOR,
	SERVO_RIGHT_RUDDERVATOR,
	SERVO_COUNT
} ServoIndex;

typedef struct {
	uint16_t min_us;
	uint16_t max_us;
	uint16_t trim_us;
	uint8_t reverse;
} ServoCalibration;

extern ServoCalibration servo_calibration[SERVO_COUNT];

/* Bench test: enable and select one surface, then rebuild and power the servos. */
#define SERVO_TEST_MODE 0
#define SERVO_TEST_SERVO SERVO_LEFT_RUDDERVATOR
#define SERVO_TEST_INTERVAL_MS 1000U

typedef struct
{
    uint16_t left_aileron;
    uint16_t right_aileron;
    uint16_t left_vtail;
    uint16_t right_vtail;
} ServoOut;

void servo_init(void);

ServoOut servo_mix(const RCInput* rc);

void servo_set(uint16_t left_aileron,
               uint16_t right_aileron,
               uint16_t left_vtail,
               uint16_t right_vtail);

ServoOut servo_test_update(uint32_t now_ms);

#endif
