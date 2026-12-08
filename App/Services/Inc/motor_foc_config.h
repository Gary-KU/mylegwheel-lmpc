#ifndef MOTOR_FOC_CONFIG_H
#define MOTOR_FOC_CONFIG_H

#if defined(__has_include)
#if __has_include("robot_local_config.h")
#include "robot_local_config.h"
#endif
#endif

/*
 * Safe-by-default open-source policy:
 * Unless `ROBOT_COMMISSIONED_PRESET` is explicitly enabled (via `robot_local_config.h`,
 * `--commissioned`, or `-DROBOT_COMMISSIONED_PRESET=1`), motor dynamic-response and
 * multi-turn joint-anchor approval masks default to 0U so uncalibrated hardware
 * remains inhibited on first power-up.
 */
#ifndef ROBOT_COMMISSIONED_PRESET
#define ROBOT_COMMISSIONED_PRESET 0
#endif

#ifndef MOTOR_FOC_NODE_MASK
#define MOTOR_FOC_NODE_MASK 0x77U /* bit(ID - 1): joints 1/2/5/6, wheels 3/7 */
#endif

#ifndef ROBOT_LEGS_ONLY_CALIBRATION
#define ROBOT_LEGS_ONLY_CALIBRATION 0
#endif

#ifndef MOTOR_FOC_OUTPUT_ENABLE_MASK
#define MOTOR_FOC_OUTPUT_ENABLE_MASK 0x77U
#endif

#if ROBOT_LEGS_ONLY_CALIBRATION && (MOTOR_FOC_OUTPUT_ENABLE_MASK & 0x44U)
#error "Leg calibration profile must inhibit wheel motion"
#endif

#define MOTOR_FOC_STATUS_TIMEOUT_MS 40U
#define MOTOR_FOC_DIAGNOSTIC_TIMEOUT_MS 50U
#define MOTOR_FOC_ANGLE_TIMEOUT_MS 70U /* page2 is sent every 30 ms */
#define MOTOR_FOC_FAST_TIMEOUT_MS 10U  /* 0x700 + ID: angle + speed at 200 Hz */
#define MOTOR_FOC_ACK_TIMEOUT_MS 40U

#ifndef MOTOR_FOC_GROUP_CURRENT
#define MOTOR_FOC_GROUP_CURRENT 1
#endif

#if MOTOR_FOC_GROUP_CURRENT
#define MOTOR_FOC_COMMAND_PERIOD_MS 2U
#define MOTOR_FOC_GROUP_PROGRESS_TIMEOUT_MS 12U
#if (MOTOR_FOC_NODE_MASK & ~0x77U) != 0U
#error "Group current supports motor IDs 1, 2, 3, 5, 6 and 7"
#endif
#else
#define MOTOR_FOC_COMMAND_PERIOD_MS 5U
#endif

#if MOTOR_FOC_GROUP_CURRENT || (defined(MOTOR_FOC_GROUP_BENCH) && MOTOR_FOC_GROUP_BENCH)
#define MOTOR_FOC_TARGET_PERIOD_MS 2U
#else
#define MOTOR_FOC_TARGET_PERIOD_MS 5U
#endif

#define MOTOR_FOC_STOP_PERIOD_MS 100U

#ifndef MOTOR_FOC_CURRENT_HARD_LIMIT_A
#define MOTOR_FOC_CURRENT_HARD_LIMIT_A 3.0f
#endif

#ifndef MOTOR_FOC_JOINT_CURRENT_HARD_LIMIT_A
#define MOTOR_FOC_JOINT_CURRENT_HARD_LIMIT_A 3.0f
#endif

/* Driver capability ceiling; actual transmitted Iq is bounded by
 * min(role hard limit, local calibration limit, verified remote limit). */
#define MOTOR_FOC_REMOTE_IQ_LIMIT_MAX_A 3.3f
#define MOTOR_FOC_WHEEL_VOLTAGE_LIMIT_MAX_V 7.2f
#define MOTOR_FOC_JOINT_VOLTAGE_LIMIT_MAX_V 5.0f

#define MOTOR_FOC_ALIGN_TIMEOUT_MS 5000U
#define MOTOR_FOC_CALIBRATION_TIMEOUT_MS 1000U

/* Shaft torque constant Kt (Nm / FOC Iq A). Zero means uncalibrated. */
#define MOTOR_FOC_DEFAULT_KT_NM_PER_A 0.0f
#define MOTOR_FOC_WHEEL_ESTIMATED_KT_NM_PER_A 0.07643f /* 9.55 / KV125 nominal estimate */
#define MOTOR_FOC_WHEEL_KV_RPM_PER_V 125.0f
#define MOTOR_FOC_WHEEL_LINE_RESISTANCE_OHM 9.0f
#define MOTOR_FOC_WHEEL_PHASE_RESISTANCE_OHM 4.5f
#define MOTOR_FOC_WHEEL_LINE_INDUCTANCE_H 0.0034f
#define MOTOR_FOC_WHEEL_DATASHEET_MAX_CURRENT_A 3.3f
#define MOTOR_FOC_WHEEL_DATASHEET_MAX_TORQUE_NM 0.1f
#define MOTOR_FOC_DEFAULT_CALIBRATION_CONFIRMED 0U

#ifndef MOTOR_FOC_DEFAULT_CURRENT_LIMIT_A
#define MOTOR_FOC_DEFAULT_CURRENT_LIMIT_A 3.0f
#endif

#ifndef MOTOR_FOC_FIXED_IQ_LIMIT_A
#define MOTOR_FOC_FIXED_IQ_LIMIT_A 3.0f
#endif

#define MOTOR_FOC_IQ_SLEW_MAX_A_PER_S 30.0f
#ifndef MOTOR_FOC_FIXED_IQ_SLEW_A_PER_S
#define MOTOR_FOC_FIXED_IQ_SLEW_A_PER_S 30.0f
#endif
#define MOTOR_FOC_COMMISSIONED_MIN_IQ_SLEW_A_PER_S                                                 \
    (MOTOR_FOC_FIXED_IQ_SLEW_A_PER_S > 0.0f ? MOTOR_FOC_FIXED_IQ_SLEW_A_PER_S : 1.0f)

#define MOTOR_FOC_JOINT_KT_NM_PER_A 0.23f /* 4015 joint motor nominal Kt */
#define MOTOR_FOC_DEFAULT_DIRECTIONS {-1, -1, -1, 1, 1, 1, -1, 1}
#define MOTOR_FOC_JOINT_NODE_MASK 0x33U /* LF=1, LR=2, RF=5, RR=6 */

#ifndef MOTOR_FOC_COMMISSIONED_RESPONSE_MASK
#if ROBOT_COMMISSIONED_PRESET
#define MOTOR_FOC_COMMISSIONED_RESPONSE_MASK 0x77U
#else
#define MOTOR_FOC_COMMISSIONED_RESPONSE_MASK 0U
#endif
#endif

#ifndef MOTOR_FOC_JOINT_ANCHOR_CONFIRMED_MASK
#if ROBOT_COMMISSIONED_PRESET
#define MOTOR_FOC_JOINT_ANCHOR_CONFIRMED_MASK 0x33U
#else
#define MOTOR_FOC_JOINT_ANCHOR_CONFIRMED_MASK 0U
#endif
#endif

#ifndef MOTOR_FOC_JOINT_TIMING_CONFIRMED_MASK
#if ROBOT_COMMISSIONED_PRESET
#define MOTOR_FOC_JOINT_TIMING_CONFIRMED_MASK 0x33U
#else
#define MOTOR_FOC_JOINT_TIMING_CONFIRMED_MASK 0U
#endif
#endif

#if MOTOR_FOC_NODE_MASK & ~0xffU
#error "Motor FOC mask supports IDs 1 through 8"
#endif

#if (MOTOR_FOC_JOINT_ANCHOR_CONFIRMED_MASK | MOTOR_FOC_JOINT_TIMING_CONFIRMED_MASK) &              \
    ~MOTOR_FOC_JOINT_NODE_MASK
#error "Joint feedback confirmations must refer to configured joint nodes only"
#endif

#endif /* MOTOR_FOC_CONFIG_H */
