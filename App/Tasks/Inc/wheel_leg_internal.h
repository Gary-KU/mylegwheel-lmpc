#ifndef WHEEL_LEG_INTERNAL_H
#define WHEEL_LEG_INTERNAL_H

#include "wheel_leg_task.h"
#include "wheel_leg_config.h"
#include "motor_command.h"
#include "motor_foc.h"
#include "balance_motion_reference.h"
#include <math.h>
#include <stdint.h>

#define LMPC_MODEL_PERIOD_MS 5U

#if MOTOR_FOC_GROUP_CURRENT && MOTOR_COMMAND_TX_ENABLED && ROBOT_LEG_PD_TEST_SIDE < 0
#define LMPC_FAST_CONTROL 1
#define CONTROL_PERIOD_MS MOTOR_FOC_TARGET_PERIOD_MS
#define LMPC_FAST_SOLVE_DEADLINE_US 1500U
#if CONTROL_PERIOD_MS != 2U || MOTOR_FOC_COMMAND_PERIOD_MS != CONTROL_PERIOD_MS
#error "Fast balance requires matching 2 ms target and group CAN periods"
#endif
#else
#define LMPC_FAST_CONTROL 0
#define CONTROL_PERIOD_MS LMPC_MODEL_PERIOD_MS
#endif

#define FEEDBACK_MAX_AGE_MS 10U
#define FEEDBACK_MAX_SKEW_MS 5U
#define DEG_TO_RAD 0.017453292519943295f
#define HALF_PI_RAD 1.5707963267948966f
#define TWO_PI_RAD 6.28318530718f

/* Shared private controller coordination state across the wheel_leg_* modules. */
typedef struct {
    uint32_t control_active;
    uint32_t remote_armed;
    uint32_t remote_off_seen;
    RobotStartupPhase startup_phase;
    float startup_elapsed_s;
    float startup_blend;
    float startup_settle_s;
    uint32_t startup_wheel_quiet_ms;

    BalanceMotionReferenceState motion_reference;
    uint32_t startup_rollback_ms;
    uint32_t startup_lqr_wheel_quiet_ms;
    float startup_parking_blend;
    float startup_servo_blend;
    float startup_lqr_ramp_s;
    unsigned startup_parking;
    unsigned startup_lqr_ready;
    unsigned startup_handover_retreat;

    unsigned parking_recovery_active;
    uint32_t parking_saturation_ms;
    float parking_recovery_phi;
    uint32_t parking_outward_ms;
    float parking_wheel_bias;
    float balance_wheel_window_nm[2];

    float startup_theta_reference;
    float startup_applied_nm[2];

    float balance_pitch_trim;
    float balance_parking_lean;
    float balance_parking_speed;
    uint32_t balance_parking_settle_ms;
    uint32_t balance_active;
    uint32_t balance_position_locked;
    float balance_origin;

#if LMPC_FAST_CONTROL
    struct {
        uint32_t valid;
        uint32_t elapsed_ms;
        float target_nm[2];
        float error[6];
        float parking_damping_nm;
        float parking_bias_nm;
    } fast_lmpc;
#ifndef LMPC_HOST_TEST
    uint32_t fast_cycle_start;
#endif
#endif
} WheelLegRuntime;

extern WheelLegRuntime g_wheel_leg_rt;

static inline float clamp_symmetric(float x, float limit) {
    return x > limit ? limit : (x < -limit ? -limit : x);
}

static inline float continuous_deadband(float value, float band) {
    return value > band ? (value - band) : (value < -band ? (value + band) : 0.0f);
}

static inline float smooth_extension(float extension, float width) {
    if (extension <= 0.0f) {
        return 0.0f;
    }
    if (width > 0.0f && extension < width) {
        return (extension * extension) / (2.0f * width);
    }
    return extension - 0.5f * width;
}

static inline uint32_t robot_standup_active(void) {
    return g_wheel_leg_rt.control_active && g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_PREPARE;
}

static inline uint32_t robot_handover_active(void) {
    return g_wheel_leg_rt.control_active && g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_RAMP;
}

static inline unsigned robot_wheels_stopped(const WheelLegDebug *state) {
    return state->wheel_valid[0] && state->wheel_valid[1] &&
           fabsf(state->wheel_speed_rad_s[0]) * WHEEL_RADIUS_M <= ROBOT_WHEEL_STOP_SPEED_M_S &&
           fabsf(state->wheel_speed_rad_s[1]) * WHEEL_RADIUS_M <= ROBOT_WHEEL_STOP_SPEED_M_S;
}

#ifndef LMPC_HOST_TEST
#include "main.h"
static inline uint32_t lmpc_cycle_clock(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    return DWT->CYCCNT;
}
#endif

/* Observer module */
void WheelLegObserver_Acquire(WheelLegDebug *out);
void WheelLegObserver_Preview(WheelLegDebug *out);

/* Safety & remote supervisor module */
void WheelLegSafety_HandlePendingTransportFault(void);
uint32_t WheelLegSafety_ThermalStop(const WheelLegDebug *state);
void WheelLegSafety_UpdateRemote(void);
void WheelLegSafety_Stop(uint32_t status);
uint32_t WheelLegSafety_Prepare(const WheelLegDebug *state);
void WheelLegSafety_RecordFault(const WheelLegDebug *state, uint32_t status);
void WheelLegSafety_Finish(uint32_t requested, const WheelLegDebug *state);

/* Standup, handover & motion reference module */
void WheelLegStandup_ClearMotion(RobotMotionStatus status);
void WheelLegStandup_UpdateMotion(const WheelLegDebug *state);
void WheelLegStandup_UpdatePhase(const WheelLegDebug *state);
int WheelLegStandup_NativeControl(const WheelLegDebug *state, float length, const float x[6],
                                  const float reference[6], float u[2], float wheel_component[6]);

/* Sagittal balance & wheel allocation module */
#if BALANCE_WHEEL_DOB_ENABLE
extern volatile float g_balance_wheel_dob_nm;
extern volatile float g_balance_wheel_dob_side_nm[2];
#endif
extern volatile float g_id3_parking_stiction_nm;
void WheelLegBalance_ClearReference(void);
void WheelLegBalance_ClearWheelOutput(void);
void WheelLegBalance_Update(const WheelLegDebug *state, uint32_t dual_active);
int WheelLegBalance_ComputeWheelOutput(const WheelLegDebug *state, float torque,
                                       float torque_limit_nm, unsigned use_motion_yaw,
                                       const float wheel_window_nm[2]);
uint32_t WheelLegBalance_RunWheelTest(const WheelLegDebug *state);

/* Leg VMC support & synchronization module */
extern volatile float g_balance_roll_rad;
extern volatile float g_balance_roll_rate_rad_s;
extern volatile float g_balance_roll_force_n;
void WheelLegVmc_ClearJointOutput(void);
uint32_t WheelLegVmc_Update(const WheelLegDebug *state, uint32_t output_owned);
#if ROBOT_LEG_PD_TEST_SIDE >= 0
void WheelLegVmc_RunLegPdTest(const WheelLegDebug *state);
#endif

/* Trace & shadow benchmark module */
void WheelLegTrace_CaptureStartup(const WheelLegDebug *state, uint32_t requested, uint32_t phase);
void WheelLegTrace_CaptureBalance(const WheelLegDebug *state);
#if LMPC_SHADOW_BUILD
void WheelLegTrace_RunShadow(const WheelLegDebug *state);
#endif

#endif /* WHEEL_LEG_INTERNAL_H */
