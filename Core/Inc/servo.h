#ifndef SERVO_H
#define SERVO_H

#include "stm32f4xx_hal.h"
#include "receiver.h"

#define LEFT_AILERON_CHANNEL  TIM_CHANNEL_1
#define RIGHT_AILERON_CHANNEL TIM_CHANNEL_2
#define RUDDER_CHANNEL        TIM_CHANNEL_3
#define ELEVATOR_CHANNEL      TIM_CHANNEL_4

#define SERVO_MIN_US 1000
#define SERVO_MAX_US 2000

typedef struct {
	uint16_t left_aileron;
	uint16_t right_aileron;
	uint16_t rudder;
	uint16_t elevator;
} ServoOut;

void servo_init(void);

ServoOut servo_mix(const RCInput* rc);

void servo_set(uint16_t left_aileron,
               uint16_t right_aileron,
               uint16_t rudder,
               uint16_t elevator);

#endif
