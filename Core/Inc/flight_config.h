#ifndef FLIGHT_CONFIG_H
#define FLIGHT_CONFIG_H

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
#define HITL_PHYSICAL_SERVOS 0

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

#define CONTROL_PERIOD_MS    10       // 100 Hz

// Cap target angles so we don't flip the plane
#define MAX_ROLL_DEG         45.0f
#define MAX_PITCH_DEG        25.0f

// TODO: tune. NOTE: with all gains at 0, stabilized mode holds roll/pitch surfaces
// at neutral and ignores the sticks. Start with small KP (~0.02) and KD = 0.
#define KP_ROLL     0.1f
#define KD_ROLL     0.003f
#define KP_PITCH    0.03f
#define KD_PITCH    0.005f

// When an IMU reading is treated as stale (ms)
#define IMU_STALE_MS    100U

#endif
