#include "servo.h"

extern TIM_HandleTypeDef htim3;

ServoCalibration servo_calibration[SERVO_COUNT] = {
    [SERVO_LEFT_AILERON] = {900, 2100, 1500, 1},
    [SERVO_RIGHT_AILERON] = {900, 2100, 1500, 1},
    [SERVO_LEFT_RUDDERVATOR] = {1100, 2000, 1500, 1},
    [SERVO_RIGHT_RUDDERVATOR] = {1100, 2000, 1500, 0}
};

/** Keep a servo pulse inside its calibrated limits. */
static uint16_t clamp_pulse(uint16_t pulse, ServoIndex servo)
{
    if (pulse < servo_calibration[servo].min_us)
        return servo_calibration[servo].min_us;
    if (pulse > servo_calibration[servo].max_us)
        return servo_calibration[servo].max_us;
    return pulse;
}

/** Turn a centered control deflection into a calibrated pulse width. */
static uint16_t pulse_from_deflection(int32_t deflection, ServoIndex servo)
{
    if (deflection > 500) deflection = 500;
    if (deflection < -500) deflection = -500;

    ServoCalibration *cal = &servo_calibration[servo];
    if (cal->reverse) deflection = -deflection;
    int32_t pulse = cal->trim_us;
    if (deflection >= 0)
        pulse += deflection * (cal->max_us - cal->trim_us) / 500;
    else
        pulse += deflection * (cal->trim_us - cal->min_us) / 500;

    return clamp_pulse((uint16_t)pulse, servo);
}

/** Center the servos and start their PWM outputs. */
void servo_init(void)
{
    servo_set(servo_calibration[SERVO_LEFT_AILERON].trim_us,
              servo_calibration[SERVO_RIGHT_AILERON].trim_us,
              servo_calibration[SERVO_LEFT_RUDDERVATOR].trim_us,
              servo_calibration[SERVO_RIGHT_RUDDERVATOR].trim_us);

    HAL_TIM_PWM_Start(&htim3, LEFT_AILERON_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, RIGHT_AILERON_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, LEFT_RUDDERVATOR_CHANNEL);
    HAL_TIM_PWM_Start(&htim3, RIGHT_RUDDERVATOR_CHANNEL);
}

/** Mix roll, pitch, and yaw commands for the four control surfaces. */
ServoOut servo_mix(const RCInput *rc)
{
    int32_t roll  = (int32_t)rc->roll  - 1500;
    int32_t pitch = (int32_t)rc->pitch - 1500;
    int32_t yaw   = (int32_t)rc->yaw   - 1500;

    ServoOut out = {
        .left_aileron = pulse_from_deflection(
            -roll, SERVO_LEFT_AILERON),

        .right_aileron = pulse_from_deflection(
            roll, SERVO_RIGHT_AILERON),

        .left_vtail = pulse_from_deflection(
            pitch + yaw, SERVO_LEFT_RUDDERVATOR),

        .right_vtail = pulse_from_deflection(
            pitch - yaw, SERVO_RIGHT_RUDDERVATOR)
    };

    return out;
}

/** Write calibrated pulse widths to all servo channels. */
void servo_set(uint16_t left_aileron,
               uint16_t right_aileron,
               uint16_t left_ruddervator,
               uint16_t right_ruddervator)
{
    __HAL_TIM_SET_COMPARE(&htim3, LEFT_AILERON_CHANNEL,
                          clamp_pulse(left_aileron, SERVO_LEFT_AILERON));

    __HAL_TIM_SET_COMPARE(&htim3, RIGHT_AILERON_CHANNEL,
                          clamp_pulse(right_aileron, SERVO_RIGHT_AILERON));

    __HAL_TIM_SET_COMPARE(&htim3, LEFT_RUDDERVATOR_CHANNEL,
                          clamp_pulse(left_ruddervator, SERVO_LEFT_RUDDERVATOR));

    __HAL_TIM_SET_COMPARE(&htim3, RIGHT_RUDDERVATOR_CHANNEL,
                          clamp_pulse(right_ruddervator, SERVO_RIGHT_RUDDERVATOR));
}

/** Move the selected servo between its limits during a bench test. */
ServoOut servo_test_update(uint32_t now_ms)
{
    static uint32_t last_toggle_ms;
    static uint8_t at_max;
    static uint8_t started;

    if (!started)
    {
        last_toggle_ms = now_ms;
        started = 1;
    }
    else if ((uint32_t)(now_ms - last_toggle_ms) >= SERVO_TEST_INTERVAL_MS)
    {
        at_max = !at_max;
        last_toggle_ms = now_ms;
    }

    ServoOut out = {
        servo_calibration[SERVO_LEFT_AILERON].trim_us,
        servo_calibration[SERVO_RIGHT_AILERON].trim_us,
        servo_calibration[SERVO_LEFT_RUDDERVATOR].trim_us,
        servo_calibration[SERVO_RIGHT_RUDDERVATOR].trim_us
    };
    uint16_t pulse = at_max
        ? servo_calibration[SERVO_TEST_SERVO].max_us
        : servo_calibration[SERVO_TEST_SERVO].min_us;

    switch (SERVO_TEST_SERVO)
    {
    case SERVO_LEFT_AILERON:  out.left_aileron = pulse; break;
    case SERVO_RIGHT_AILERON: out.right_aileron = pulse; break;
    case SERVO_LEFT_RUDDERVATOR:  out.left_vtail = pulse; break;
    case SERVO_RIGHT_RUDDERVATOR: out.right_vtail = pulse; break;
    default: break;
    }

    servo_set(out.left_aileron, out.right_aileron,
              out.left_vtail, out.right_vtail);
    return out;
}
