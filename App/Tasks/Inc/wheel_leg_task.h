#ifndef WHEEL_LEG_TASK_H
#define WHEEL_LEG_TASK_H

#include <stdint.h>
#include "leg_model.h"
#include "robot_motion_command.h"

typedef enum {
    WHEEL_LEG_WAIT_FEEDBACK = 0,
    WHEEL_LEG_BAD_GEOMETRY,
    WHEEL_LEG_BAD_TIMING,
    WHEEL_LEG_OBSERVE,        /* All observation channels valid */
    WHEEL_LEG_OBSERVE_PARTIAL /* Some channels valid; check individual flags */
} WheelLegStatus;

typedef enum {
    WHEEL_LEG_FEEDBACK_OK = 0,
    WHEEL_LEG_FEEDBACK_IMU,
    WHEEL_LEG_FEEDBACK_MOTOR,
    WHEEL_LEG_FEEDBACK_STALE,
    WHEEL_LEG_FEEDBACK_CALIBRATION,
    WHEEL_LEG_FEEDBACK_NONFINITE,
    WHEEL_LEG_FEEDBACK_SKEW
} WheelLegFeedbackDetail;

typedef struct {
    uint32_t updates;
    uint32_t tick_ms;
    uint32_t period_ms;
    uint32_t stack_free_min_bytes;
    uint32_t status;
    float body_pitch_rad;
    float gyro_rad_s[3];
    LegModel leg[2];
    float length_speed_m_s[2];
    float length_speed_from_position_m_s[2];
    uint32_t length_speed_position_valid[2];
    float angle_speed_rad_s[2];
    float wheel_speed_rad_s[2];
    uint32_t feedback_detail;
    uint32_t feedback_motor_id;
    uint32_t feedback_ms;
    uint32_t imu_valid;
    uint32_t leg_valid[2];
    uint32_t wheel_valid[2];
    float body_pitch_rate_rad_s;
    float state[2][6]; /* [theta, dtheta, x, dx, phi, dphi] */
    float reference[2][6];
    float lqr_torque_nm[2][2]; /* Diagnostic preview only */
    uint32_t state_valid[2];
    uint32_t lqr_valid[2];
    float joint_speed_rad_s[2][2];
} WheelLegDebug;

extern volatile WheelLegDebug g_wheel_leg;
extern volatile float g_wheel_leg_reference[2][6];

typedef enum {
    ROBOT_FAULT_NONE = 0,
    ROBOT_FAULT_LENGTH_RANGE,
    ROBOT_FAULT_FEEDBACK,
    ROBOT_FAULT_TIMING,
    ROBOT_FAULT_GEOMETRY,
    ROBOT_FAULT_PARAMETERS,
    ROBOT_FAULT_TX,
    ROBOT_FAULT_TX_DISABLED,
    ROBOT_FAULT_STATE,
    ROBOT_FAULT_LMPC,
    ROBOT_FAULT_CPU_OVERTEMP,
    ROBOT_FAULT_CPU_TEMP_SENSOR,
    ROBOT_FAULT_MODEL_REGION,
    ROBOT_FAULT_STANDUP_TIMEOUT
} RobotControlFaultReason;

typedef struct {
    uint32_t count;
    uint32_t tick_ms;
    RobotControlFaultReason reason;
    uint32_t dual_status;
    uint32_t balance_status;
    uint32_t feedback_detail;
    uint32_t motor_id;
    uint32_t feedback_ms;
    uint32_t period_ms;
    float leg_length_m[2];
    uint32_t leg_valid[2];
} RobotControlFaultDebug;

typedef enum {
    ROBOT_STARTUP_OFF = 0,
    ROBOT_STARTUP_PREPARE,
    ROBOT_STARTUP_RAMP,
    ROBOT_STARTUP_BALANCE
} RobotStartupPhase;

enum {
    ROBOT_READY_GAP = 1U,
    ROBOT_READY_LENGTH = 2U,
    ROBOT_READY_POSE = 4U,
    ROBOT_READY_SPEED = 8U,
    ROBOT_READY_SUPPORT = 16U,
    ROBOT_READY_ALL = 31U,
    ROBOT_READY_WHEELS_STOPPED = 32U
};

typedef struct {
    uint32_t enable;
    uint32_t status;
    RobotControlFaultDebug last_fault;
    uint32_t startup_enable;
    RobotStartupPhase startup_phase;
    uint32_t startup_ready_mask;
    float startup_elapsed_s;
    float startup_settle_s;
    float startup_blend;
    float wheel_forward_m[2];
    float wheel_forward_gap_m;
    uint32_t remote_enable;
    uint32_t remote_on_raw;
    uint32_t remote_ch5_raw;
    uint32_t remote_link_ok;
    uint32_t remote_switch_on;
    uint32_t remote_rearm_ready;
    uint32_t remote_status;
    uint32_t remote_center_raw;
    uint32_t remote_off_raw;
    uint32_t remote_tolerance_raw;
    uint32_t feedback_only;
    float remote_ch5_percent;
    uint32_t startup_wheel_quiet_ms;
} RobotControlDebug;

extern volatile RobotControlDebug g_robot_control;

typedef struct {
    RobotMotionCommand command;
    uint32_t neutral_ms;
    uint32_t armed;
    float applied_yaw_torque_nm;
} LmpcMotionDebug;

extern volatile LmpcMotionDebug g_lmpc_motion;

typedef struct {
    uint32_t valid;
    uint32_t tick_ms;
    uint32_t quiet_ms;
    float wheel_rim_m_s[2];
} LmpcMotionArmDebug;

extern volatile LmpcMotionArmDebug g_lmpc_motion_arm;

typedef enum { LEG_ANGLE_CAPTURE = 0, LEG_ANGLE_NEUTRAL = 1 } LegAngleReferenceMode;

typedef struct {
    uint32_t enable;
    uint32_t status;
    float target_m;
    float position_kp;
    float speed_kp;
    float speed_ki;
    float max_speed_m_s;
    float filter_tau_s;
    float max_force_n;
    float feedforward_target_n;
    float feedforward_rate_n_s;
    float overlength_kp_n_per_m;
    float overlength_margin_m;
    float overlength_startup_s;
    float overlength_transition_m;
    float length_error_deadband_m;
    float length_speed_deadband_m_s;
    uint32_t support_only;
    float angle_kp_nm_per_rad;
    float angle_kd_nm_s_per_rad;
    float angle_limit_nm;
    LegAngleReferenceMode angle_reference_mode;
    float angle_target_rad;
    float angle_reference_rate_rad_s;
    int32_t direction[4];
    float feedforward_n;
    float error_m[2];
    float force_n[2];
    float length_error_control_m[2];
    float length_speed_control_m_s[2];
    float overlength_force_n[2];
    float overlength_blend;
    float force_requested_n[2];
    float force_limit_n[2];
    uint32_t force_saturated[2];
    float joint_torque_nm[4];
    float angle_reference_rad[2];
    float angle_error_rad[2];
    float pitch_torque_nm[2];
    float angle_hold_torque_nm[2];
    float lqr_pitch_torque_nm[2];
    int16_t voltage_mv[8]; /* Zeroed in current mode; retained for telemetry/trace compatibility */
    float sync_ratio;
    float sync_position_kp;
    float sync_speed_kp;
    float sync_max_speed_rad_s;
    float sync_filter_tau_s;
    float sync_limit_nm;
    float sync_rate_nm_s;
    float sync_angle_difference_rad;
    float sync_speed_difference_rad_s;
    float sync_filtered_error_rad;
    float sync_target_speed_rad_s;
    float sync_torque_nm[2];
    uint32_t load_enable;
    float load_ki_n_per_m_s;
    float load_limit_n;
    float load_rate_n_s;
    float load_force_n[2];
    uint32_t load_frozen[2];
    uint32_t sync_recovery_priority_enable;
    float sync_raw_torque_nm[2];
    float sync_priority_scale;
    uint32_t sync_priority_active;
} DualHoldDebug;

extern volatile DualHoldDebug g_dual_hold;

typedef struct {
    uint32_t enable;
    uint32_t status;
    float wheel_scale;
    float leg_scale;
    float leg_hold_ratio;
    float state[6];
    float reference[6];
    float leg_length_m;
    float torque_nm[2];
    float wheel_torque_component_nm[6];
    uint32_t saturated;
    float startup_wheel_damping_nm_s_per_rad;
    float startup_wheel_limit_nm;
    float startup_wheel_damping_torque_nm;
    float position_window_m;
    float pitch_trim_deg;
    float pitch_trim_applied_deg;
    uint32_t position_locked;
    float parking_correction_limit_m;
    float parking_target_m;
    float parking_error_m;
    float parking_damping_gain_nm_per_m_s;
    float parking_damping_torque_nm;
    uint32_t parking_damping_active;
    uint32_t parking_lean_enable;
    float parking_lean_gain_rad_per_m;
    float parking_lean_rad;
    float parking_lean_filtered_speed_m_s;
    uint32_t parking_lean_learning;
} BalanceDebug;

extern volatile BalanceDebug g_balance;

typedef struct {
    uint32_t enable;
    uint32_t learning;
    uint32_t quiet_ms;
    uint32_t samples;
    float estimated_offset_m;
    float applied_phi_rad;
} BalanceComDebug;

extern volatile BalanceComDebug g_balance_com;

typedef struct {
    uint32_t episode;
    uint32_t tick_ms;
    uint32_t gate_mask;
    uint32_t settle_ms;
    uint32_t samples;
    uint32_t learning_samples;
    uint32_t blocked_samples;
    uint32_t gate_count[8];
    uint32_t input_limited_samples;
    float filtered_speed_m_s;
    float lean_rad;
    float body_pitch_rad;
    float body_rate_rad_s;
    float leg_split_rad;
} ParkingLearningDebug;

extern volatile ParkingLearningDebug g_parking_learning_debug;

typedef struct {
    uint32_t enable;
    uint32_t status;
    float leg_length_m;
    float scale;
    uint32_t zero_request;
    uint32_t zero_status;
    uint32_t zero_samples;
    float pitch_zero_deg;
    float pitch_rate_bias_rad_s;
    float pitch_deadband_deg;
    float rate_deadband_rad_s;
    float pitch_error_deg;
    float pitch_rate_error_rad_s;
    uint32_t centered;
    float state[6];
    float torque_nm;
    int16_t voltage_mv[8];
    uint32_t saturated;
} WheelTestDebug;

extern volatile WheelTestDebug g_wheel_test;

typedef struct {
    float speed_rad_s[2];
    uint32_t speed_valid[2];
    int16_t voltage_mv[2];
    uint32_t saturated;
    float requested_torque_nm;
    float applied_torque_nm;
    uint32_t torque_saturated;
    float applied_per_side_nm[2];
} WheelOutputDebug;

extern volatile WheelOutputDebug g_wheel_output;

typedef struct {
    float speed_rad_s[4];
    int16_t voltage_mv[4];
    uint32_t saturated;
} JointOutputDebug;

extern volatile JointOutputDebug g_joint_output;

/* Binary-compatible RAM ring trace (51.2 s @ 10 Hz) read by scripts/capture_lmpc_startup.py */
typedef struct {
    uint32_t tick_ms;
    uint32_t flags;
    float state[6];
    float position_error_m;
    float wheel_requested_nm;
    float wheel_applied_nm;
    float leg_tp_nm;
    float parking_lean_rad;
    float parking_filtered_speed_m_s;
    int16_t wheel_voltage_mv[2];
    float leg_length_m;
} WheelBalanceTraceRow;

#define WHEEL_BALANCE_TRACE_ROWS 512U
#define WHEEL_BALANCE_TRACE_PERIOD_MS 100U
#define WHEEL_BALANCE_TRACE_PROPULSION_LIMIT (1U << 4)

typedef struct {
    uint32_t next;
    uint32_t count;
    uint32_t sequence;
    WheelBalanceTraceRow rows[WHEEL_BALANCE_TRACE_ROWS];
} WheelBalanceTraceDebug;

extern volatile WheelBalanceTraceDebug g_balance_trace;

/* Binary-compatible startup & fault RAM trace read by scripts/capture_lmpc_startup.py */
#define LMPC_STARTUP_TRACE_ROWS 128U

typedef struct {
    uint32_t tick_ms;
    uint32_t active;
    uint32_t phase;
    uint32_t fault;
    float state[6];
    float reference[6];
    float leg_angle_rad[2];
    float angle_reference_rad[2];
    float lmpc_tp_nm;
    float local_tp_nm[2];
    float sync_tp_nm[2];
    float axial_force_n[2];
    float leg_length_m[2];
    float wheel_torque_nm;
    int16_t voltage_mv[8];
    uint32_t ready_mask;
    uint32_t control_mode;
    float handover_blend;
    float wheel_shaft_speed_rad_s[2];
    float joint_request_nm[4];
} LmpcStartupTraceRow;

typedef struct {
    uint32_t count;
    uint32_t episode;
    uint32_t fault_valid;
    uint32_t reserved;
    LmpcStartupTraceRow fault_row;
    LmpcStartupTraceRow rows[LMPC_STARTUP_TRACE_ROWS];
} LmpcStartupTraceDebug;

extern volatile LmpcStartupTraceDebug g_lmpc_startup_trace;

void WheelLeg_Update(void);
void WheelLeg_Task_Create(void);
void WheelLeg_NotifyCanTransportFault(void);
void WheelLeg_NotifyGroupCycle(void);
uint32_t WheelLeg_CanCommunicationStopped(void);

#endif /* WHEEL_LEG_TASK_H */
