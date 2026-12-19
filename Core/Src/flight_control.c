#include "flight_control.h"
#include "main.h"
#include "cmsis_os.h"
#include "app_rtos.h"
#include <stdint.h>
#include <math.h>
#include "receiver.h"
#include "servo.h"
#include "flight_types.h"
#include "flight_config.h"

// Shared debug and hardware objects
extern IWDG_HandleTypeDef hiwdg;
extern uint8_t watchdog_reset;
extern volatile uint32_t rc_age_ms, imu_age_ms;
extern volatile uint8_t rc_data_valid, imu_data_valid;
extern volatile int last_throttle;
extern RCInput last_rc;
extern ServoOut last_out;
void RCPWM_Throttle(uint8_t throttle);

typedef struct
{
    RCInput rc, cmd;
    ImuData_t imu;
    AltitudeData_t alt;
    ServoOut out;
    uint8_t have_rc, have_imu, have_alt, alt_valid;
    uint8_t armed, arm_ready, stab_active, alt_hold_active;
    uint8_t failsafe_required, throttle;
    float target_altitude, trim_pitch;
    uint32_t telemetry_counter;
} FlightState;

static const RCInput rc_failsafe = {
  .roll = 1500, .pitch = 1500, .yaw = 1500, .throttle = 1000
};

/** Limit a value to the supplied range. */
static float Clamp(float x, float min, float max)
{
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

/** Convert a 1000-2000 us command into a -1 to 1 value. */
static float PWM_ToNormalized(uint16_t pwm)
{
    return Clamp(
        (pwm - 1500.0f) / 500.0f,
        -1.0f, 1.0f
    );
}

/** Convert a normalized command back into a PWM value. */
static uint16_t Normalized_ToPWM(float u)
{
    u = Clamp(u, -1.0f, 1.0f);
    return (uint16_t)(1500.0f + 500.0f * u);
}

/** Keep an angle within the usual -180 to 180 degree range. */
static float Wrap180(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/** Convert an RC throttle pulse into a percentage. */
static uint8_t Throttle_FromRC(uint16_t pulse_us)
{
  int32_t pct = ((int32_t)pulse_us - 1000) / 10;
  if (pct < 0)   pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
}

/** Pull any new RC, IMU, and altitude samples into the state. */
static void ReadInputs(FlightState *s)
{
    if (osMessageQueueGet(
            rcInputQueueHandle,
            &s->rc, NULL, 0U) == osOK)
    {
        s->have_rc = 1;
    }

    if (osMessageQueueGet(
            imuDataQueueHandle,
            &s->imu, NULL, 0U) == osOK)
    {
        s->have_imu = 1;
    }

    if (osMessageQueueGet(
            altitudeQueueHandle,
            &s->alt, NULL, 0U) == osOK)
    {
        s->have_alt = 1;
    }
}

/** Mark each input valid only while its timestamp is still fresh. */
static void CheckFreshness(FlightState *s)
{
    uint32_t now = HAL_GetTick();

    rc_age_ms = s->have_rc
        ? now - s->rc.tick_ms
        : UINT32_MAX;

    imu_age_ms = s->have_imu
        ? now - s->imu.tick_ms
        : UINT32_MAX;

    uint32_t alt_age_ms = s->have_alt
        ? now - s->alt.tick_ms
        : UINT32_MAX;

    // AUX1 at 1500 us indicates the receiver's failsafe output.
    uint8_t receiver_failsafe =
      s->have_rc &&
      s->rc.aux1 >= (RC_FAILSAFE_AUX_US - RC_FAILSAFE_AUX_TOL_US) &&
      s->rc.aux1 <= (RC_FAILSAFE_AUX_US + RC_FAILSAFE_AUX_TOL_US);

    rc_data_valid =
      s->have_rc &&
      rc_age_ms < RC_FAILSAFE_MS &&
      !receiver_failsafe;

    imu_data_valid =
        s->have_imu &&
        imu_age_ms < IMU_STALE_MS &&
        isfinite(s->imu.roll_deg) &&
        isfinite(s->imu.pitch_deg) &&
        isfinite(s->imu.gx_dps) &&
        isfinite(s->imu.gy_dps);

    s->alt_valid =
        s->have_alt &&
        alt_age_ms < ALT_STALE_MS &&
        isfinite(s->alt.altitude_m);
}

/** Apply the arm switch and low-throttle safety checks. */
static void UpdateArming(FlightState *s)
{
    if (!rc_data_valid)
    {
        // Disarm on RC link loss
        s->armed = 0;
        s->arm_ready = 0;
    }
    else if (s->rc.aux1 < ARM_SWITCH_US)
    {
        // Explicit disarm request
        s->armed = 0;
        s->arm_ready = 1;
    }
    else if (s->arm_ready)
    {
        // Attempt arming only once per switch transition
        s->arm_ready = 0;

        if (s->rc.throttle <= ARM_THROTTLE_MAX_US &&
            (!ENABLE_STABILIZATION || imu_data_valid))
        {
            s->armed = 1;
        }
    }
}

/** Choose manual, stabilization, altitude hold, or failsafe behavior. */
static void SelectMode(FlightState *s)
{
    s->cmd = rc_data_valid ? s->rc : rc_failsafe;

    // Requested operating modes
    uint8_t stab_requested =
        ENABLE_STABILIZATION;

    uint8_t alt_hold_requested =
        ENABLE_ALT_HOLD &&
        s->armed &&
        stab_requested &&
        rc_data_valid &&
        s->cmd.aux2 > ALT_HOLD_SWITCH_US;

    // Determine whether required data is missing.
    s->failsafe_required =
        !rc_data_valid ||
        (stab_requested && !imu_data_valid) ||
        (alt_hold_requested && !s->alt_valid);

    // Determine which controllers can actually run.
    s->stab_active =
        stab_requested &&
        rc_data_valid &&
        imu_data_valid &&
        !s->failsafe_required;

    uint8_t alt_hold_next =
        alt_hold_requested &&
        s->stab_active &&
        s->alt_valid;

    // Capture altitude when entering altitude hold.
    if (alt_hold_next && !s->alt_hold_active)
    {
        s->target_altitude = s->alt.altitude_m;

        s->trim_pitch = Clamp(
            s->imu.pitch_deg,
            -MAX_ALT_PITCH_DEG,
            MAX_ALT_PITCH_DEG
        );
    }

    s->alt_hold_active = alt_hold_next;
}
//fbwa
/** Turn attitude errors into roll and pitch commands. */
static void ApplyStabilization(FlightState *s)
{
    if (s->stab_active)
    {
        float target_roll =
            PWM_ToNormalized(s->cmd.roll)
            * MAX_ROLL_DEG;

        float target_pitch =
            PWM_ToNormalized(s->cmd.pitch)
            * MAX_PITCH_DEG;

        // Outer altitude controller
        if (s->alt_hold_active)
        {
            float altitude_error =
                s->target_altitude - s->alt.altitude_m;

            target_pitch = Clamp(
                s->trim_pitch +
                KP_ALTITUDE * altitude_error,
                -MAX_ALT_PITCH_DEG,
                  MAX_ALT_PITCH_DEG
            );
        }

        // Inner attitude controllers
        float roll_error = Wrap180(target_roll - s->imu.roll_deg);
        float roll_u =
            KP_ROLL * roll_error
            - KD_ROLL * s->imu.gx_dps;

        float pitch_u =
            KP_PITCH * (target_pitch - s->imu.pitch_deg)
            - KD_PITCH * s->imu.gy_dps;

        s->cmd.roll = Normalized_ToPWM(
            ROLL_CMD_SIGN * roll_u
        );

        s->cmd.pitch = Normalized_ToPWM(
            PITCH_CMD_SIGN * pitch_u
        );
    }
}

/** Apply failsafe and disarmed overrides to the control command. */
static void ApplyOverrides(FlightState *s)
{
    if (s->failsafe_required)
    {
        s->cmd.throttle = 1000U;
        s->cmd.pitch    = 1500U;
        s->cmd.roll     = 1500U;
        s->cmd.yaw      = 1500U;
    }

    if (!s->armed)
    {
        s->cmd.throttle = 1000U;
    }
}

/** Mix the command and write it to the servos and motor. */
static void WriteOutputs(FlightState *s)
{
    // Mix and convert final commands
    s->out = servo_mix(&s->cmd);

    s->throttle =
        Throttle_FromRC(s->cmd.throttle);

#if !HITL_MODE || HITL_PHYSICAL_SERVOS

    servo_set(
        s->out.left_aileron,
        s->out.right_aileron,
        s->out.left_vtail,
        s->out.right_vtail
    );

#endif

#if !HITL_MODE

    RCPWM_Throttle(s->throttle);

#endif
}

/** Package the current flight state and queue it for telemetry. */
static void PublishTelemetry(FlightState *s)
{
    Telemetry_t t = {0};

    t.imu = s->imu;
    t.rc = s->rc; // transmit raw RC input
    t.servos = s->out;
    t.throttle_pct = s->throttle;
    t.stab_active = s->stab_active;
    t.link_ok = rc_data_valid;
    t.extra_data |= (!!watchdog_reset) << TELEM_WATCHDOG;
    t.extra_data |= (!!s->failsafe_required) << TELEM_FAILSAFE;
    t.extra_data |= (!!s->armed) << TELEM_ARM;
    t.extra_data |= (!!s->alt_hold_active) << TELEM_HOLD;

#if HITL_MODE

    Queue_Overwrite(hitlTxQueueHandle, &t);

#else

    if (++s->telemetry_counter >= TELEMETRY_DIVIDER)
    {
        s->telemetry_counter = 0;

        osMessageQueuePut(
            telemetryQueueHandle,
            &t, 0U, 0U
        );
    }

#endif

    /* Debug variables */
    last_rc = s->rc;
    last_out = s->out;
    last_throttle = s->throttle;
}

/** Run the fixed-rate flight-control loop. */
void FlightControl_Run(void)
{
    FlightState state = {0};
    state.rc = rc_failsafe;
    const uint32_t period = MS_TO_TICKS(CONTROL_PERIOD_MS);
    uint32_t next_wake = osKernelGetTickCount();

    for (;;)
    {
        ReadInputs(&state);
        CheckFreshness(&state);
        UpdateArming(&state);
        SelectMode(&state);
        ApplyStabilization(&state);
        ApplyOverrides(&state);
        WriteOutputs(&state);
        PublishTelemetry(&state);

        next_wake += period;

        uint32_t tick = osKernelGetTickCount();

        // Keep the watchdog alive while the control loop runs.
        // Software freshness checks handle stale sensor and RC data.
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
}
