#include "servo.h"

extern TIM_HandleTypeDef htim3;

static uint16_t clamp_pulse(uint16_t pulse)
{
    if (pulse < SERVO_MIN_US) return SERVO_MIN_US;
    if (pulse > SERVO_MAX_US) return SERVO_MAX_US;
    return pulse;
}

void servo_init(void)
{
    servo_set(1500, 1500, 1500, 1500);

    HAL_TIM_PWM_Start(&htim3, LEFT_AILERON_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, RIGHT_AILERON_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, RUDDER_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, ELEVATOR_CHANNEL);
}

ServoOut servo_mix(const RCInput *rc)
{
    int32_t roll  = (int32_t)rc->roll  - 1500;
    int32_t pitch = (int32_t)rc->pitch - 1500;
    int32_t yaw   = (int32_t)rc->yaw   - 1500;

    servo_set(
        1500 - roll,   // Left aileron
        1500 + roll,   // Right aileron
        1500 + yaw,    // Rudder
        1500 + pitch   // Elevator
    );

    ServoOut out = {1500 - roll, 1500 + roll, 1500 + yaw, 1500 + pitch};
    return out;
}

void servo_set(uint16_t left_aileron,
               uint16_t right_aileron,
               uint16_t rudder,
               uint16_t elevator)
{
    __HAL_TIM_SET_COMPARE(&htim3, LEFT_AILERON_CHANNEL,
                          clamp_pulse(left_aileron));

    __HAL_TIM_SET_COMPARE(&htim3, RIGHT_AILERON_CHANNEL,
                          clamp_pulse(right_aileron));

    __HAL_TIM_SET_COMPARE(&htim3, RUDDER_CHANNEL,
                          clamp_pulse(rudder));

    __HAL_TIM_SET_COMPARE(&htim3, ELEVATOR_CHANNEL,
                          clamp_pulse(elevator));
}
