#include "servo.h"

extern TIM_HandleTypeDef htim3;

static uint16_t clamp_pulse(uint16_t pulse)
{
    if (pulse < SERVO_MIN_US) return SERVO_MIN_US;
    if (pulse > SERVO_MAX_US) return SERVO_MAX_US;
    return pulse;
}

typedef struct
{
    uint16_t min_us;
    uint16_t neutral_us;
    uint16_t max_us;
    uint8_t reversed;

} ServoConfig_t;

static const ServoConfig_t LEFT_AILERON_CFG = {
    1000, 1500, 2000, 0
};

static const ServoConfig_t RIGHT_AILERON_CFG = {
    1000, 1500, 2000, 0
};

static const ServoConfig_t LEFT_VTAIL_CFG = {
    1000, 1500, 2000, 0
};

static const ServoConfig_t RIGHT_VTAIL_CFG = {
    1000, 1500, 2000, 0
};

void servo_init(void)
{
    servo_set(
        LEFT_AILERON_CFG.neutral_us,
        RIGHT_AILERON_CFG.neutral_us,
        LEFT_VTAIL_CFG.neutral_us,
        RIGHT_VTAIL_CFG.neutral_us
    );

    HAL_TIM_PWM_Start(&htim3, LEFT_AILERON_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, RIGHT_AILERON_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, RUDDER_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, ELEVATOR_CHANNEL);
}

static uint16_t calibrate_pwm(
    int32_t offset,
    const ServoConfig_t *cfg)
{
    if (cfg->reversed)
        offset = -offset;

    if (offset > 500)  offset = 500;
    if (offset < -500) offset = -500;

    int32_t span;

    if (offset >= 0)
        span = cfg->max_us - cfg->neutral_us;
    else
        span = cfg->neutral_us - cfg->min_us;

    return (uint16_t)(
        cfg->neutral_us + offset * span / 500
    );
}

ServoOut servo_mix(const RCInput *rc)
{
    int32_t roll  = (int32_t)rc->roll  - 1500;
    int32_t pitch = (int32_t)rc->pitch - 1500;
    int32_t yaw   = (int32_t)rc->yaw   - 1500;

    ServoOut out = {
        .left_aileron = calibrate_pwm(
            -roll, &LEFT_AILERON_CFG
        ),

        .right_aileron = calibrate_pwm(
            roll, &RIGHT_AILERON_CFG
        ),

        .left_vtail = calibrate_pwm(
            pitch + yaw, &LEFT_VTAIL_CFG
        ),

        .right_vtail = calibrate_pwm(
            pitch - yaw, &RIGHT_VTAIL_CFG
        )
    };

    return out;
}

void servo_set(uint16_t left_aileron,
               uint16_t right_aileron,
               uint16_t left_vtail,
               uint16_t right_vtail)
{
    __HAL_TIM_SET_COMPARE(
        &htim3, LEFT_AILERON_CHANNEL,
        clamp_pulse(left_aileron)
    );

    __HAL_TIM_SET_COMPARE(
        &htim3, RIGHT_AILERON_CHANNEL,
        clamp_pulse(right_aileron)
    );

    __HAL_TIM_SET_COMPARE(
        &htim3, LEFT_VTAIL_CHANNEL,
        clamp_pulse(left_vtail)
    );

    __HAL_TIM_SET_COMPARE(
        &htim3, RIGHT_VTAIL_CHANNEL,
        clamp_pulse(right_vtail)
    );
}
