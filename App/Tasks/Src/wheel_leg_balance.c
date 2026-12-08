/* Sagittal balance control, COM adaptation, parking learner, and wheel torque allocation. */
#include "wheel_leg_internal.h"
#include "joint_calibration.h"
#include "lmpc.h"
#include "lmpc_control.h"
#include "lmpc_tables.h"
#include "lqr_k.h"
#include <stddef.h>

volatile float g_id3_parking_stiction_nm;

#if BALANCE_WHEEL_DOB_ENABLE
static float wheel_dob_z_nm[2];
volatile float g_balance_wheel_dob_nm;
volatile float g_balance_wheel_dob_side_nm[2];
#endif

#ifndef BALANCE_PARKING_STICTION_ENABLE
#if !BALANCE_WHEEL_DOB_ENABLE && MOTOR_FOC_GROUP_CURRENT && MOTOR_COMMAND_TX_ENABLED &&            \
    ROBOT_LEG_PD_TEST_SIDE < 0 && !defined(LMPC_HOST_TEST)
#define BALANCE_PARKING_STICTION_ENABLE 1U
#else
#define BALANCE_PARKING_STICTION_ENABLE 0U
#endif
#endif

#if BALANCE_PARKING_STICTION_ENABLE
#include "parking_stiction.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

static ParkingStiction left_stiction;

static float parking_left_assist(const WheelLegDebug *state, float base_nm, float cap_nm) {
    const unsigned input_neutral =
        g_lmpc_motion.command.status == ROBOT_MOTION_TARGET_READY &&
        g_lmpc_motion.command.requested_forward_m_s == 0.0f &&
        g_lmpc_motion.command.requested_turn_rad_s == 0.0f &&
        g_lmpc_motion.command.forward_m_s == 0.0f && g_lmpc_motion.command.turn_rad_s == 0.0f;
    if (!g_wheel_leg_rt.control_active || !g_robot_control.enable ||
        g_robot_control.startup_phase != ROBOT_STARTUP_BALANCE ||
        !g_robot_control.remote_link_ok || !g_robot_control.remote_switch_on || !input_neutral ||
        !g_balance.position_locked ||
        (g_wheel_leg_rt.motion_reference.initialized &&
         g_wheel_leg_rt.motion_reference.phase != BALANCE_MOTION_PARKED) ||
        !state->wheel_valid[0] || !state->wheel_valid[1] || !state->imu_valid ||
        !(fabsf(state->wheel_speed_rad_s[1]) <= 1.0f)) {
        left_stiction = (ParkingStiction){0};
        return 0.0f;
    }

    ParkingStictionSample sample;
    unsigned valid;
    taskENTER_CRITICAL();
    const volatile MotorFocNode *node = &g_motor_foc.node[WHEEL_LEFT_CAN_ID - 1U];
    sample = (ParkingStictionSample){node->fast_angle_rad, node->fast_speed_rad_s, node->fast_iq_a,
                                     node->fast_ms, node->fast_count};
    valid = node->fast_valid && node->fast_seen && !node->fast_speed_clipped &&
            node->epoch == g_motor_foc.transport_epoch && node->mode == 3U &&
            (node->fast_flags & 1U) && !node->faults && !node->board_faults &&
            (HAL_GetTick() - node->fast_ms) <= MOTOR_FOC_FAST_TIMEOUT_MS;
    taskEXIT_CRITICAL();

    return ParkingStiction_Update(&left_stiction, valid ? &sample : NULL, base_nm,
                                  MotorCommand_CurrentForTorque(WHEEL_LEFT_CAN_ID, base_nm),
                                  cap_nm - fabsf(base_nm), state->period_ms);
}
#endif

volatile BalanceDebug g_balance = {
    .wheel_scale = BALANCE_DEFAULT_WHEEL_SCALE,
    .leg_scale = BALANCE_DEFAULT_LEG_SCALE,
    .leg_hold_ratio = BALANCE_DEFAULT_LEG_HOLD_RATIO,
    .startup_wheel_damping_nm_s_per_rad = ROBOT_STARTUP_WHEEL_DAMPING_NM_S_PER_RAD,
    .startup_wheel_limit_nm = ROBOT_STARTUP_WHEEL_TORQUE_LIMIT_NM,
    .position_window_m = BALANCE_DEFAULT_POSITION_WINDOW_M,
    .pitch_trim_deg = BALANCE_DEFAULT_PITCH_TRIM_DEG,
    .parking_correction_limit_m = BALANCE_DEFAULT_PARKING_CORRECTION_M,
    .parking_damping_gain_nm_per_m_s = BALANCE_DEFAULT_PARKING_DAMPING_NM_PER_M_S,
    .parking_lean_enable = BALANCE_DEFAULT_PARKING_LEAN_ENABLE,
    .parking_lean_gain_rad_per_m = BALANCE_DEFAULT_PARKING_LEAN_GAIN_RAD_M,
};

volatile BalanceComDebug g_balance_com = {
    .enable = 1U,
    .estimated_offset_m = BALANCE_COM_DEFAULT_OFFSET_M,
    .applied_phi_rad = BALANCE_COM_DEFAULT_PHI_RAD,
};

volatile ParkingLearningDebug g_parking_learning_debug;

volatile WheelTestDebug g_wheel_test = {
    .leg_length_m = WHEEL_TEST_DEFAULT_LEG_LENGTH_M,
    .scale = WHEEL_TEST_DEFAULT_SCALE,
    .pitch_deadband_deg = WHEEL_TEST_DEFAULT_PITCH_DEADBAND_DEG,
    .rate_deadband_rad_s = WHEEL_TEST_DEFAULT_RATE_DEADBAND_RAD_S,
};

volatile WheelOutputDebug g_wheel_output;

void WheelLegBalance_ClearReference(void) {
    LmpcControl_Reset();
#if LMPC_FAST_CONTROL
    g_wheel_leg_rt.fast_lmpc.valid = 0U;
    g_wheel_leg_rt.fast_lmpc.elapsed_ms = 0U;
#endif
    WheelLegStandup_ClearMotion(ROBOT_MOTION_OFF);
    g_wheel_leg_rt.parking_outward_ms = 0U;
    g_wheel_leg_rt.parking_wheel_bias = 0.0f;

    g_wheel_leg_rt.balance_pitch_trim = 0.0f;
    g_wheel_leg_rt.balance_parking_lean = 0.0f;
    g_wheel_leg_rt.balance_parking_speed = 0.0f;
    g_wheel_leg_rt.balance_parking_settle_ms = 0U;
    g_wheel_leg_rt.balance_active = 0U;
    g_wheel_leg_rt.balance_position_locked = 0U;
    g_wheel_leg_rt.balance_origin = 0.0f;

    g_balance.parking_lean_rad = 0.0f;
    g_balance.parking_lean_filtered_speed_m_s = 0.0f;
    g_balance.parking_lean_learning = 0U;
    g_balance.parking_damping_torque_nm = 0.0f;
    g_balance.parking_damping_active = 0U;
    g_balance.pitch_trim_applied_deg = 0.0f;
    g_balance.position_locked = 0U;
    g_balance.parking_target_m = 0.0f;
    g_balance.parking_error_m = 0.0f;

    g_balance_com.learning = 0U;
    g_balance_com.quiet_ms = 0U;
#if BALANCE_WHEEL_DOB_ENABLE
    wheel_dob_z_nm[0] = 0.0f;
    wheel_dob_z_nm[1] = 0.0f;
    g_balance_wheel_dob_side_nm[0] = 0.0f;
    g_balance_wheel_dob_side_nm[1] = 0.0f;
    g_balance_wheel_dob_nm = 0.0f;
#endif
}

static void wheel_output_clear_debug(void) {
    g_wheel_output = (WheelOutputDebug){0};
}

void WheelLegBalance_ClearWheelOutput(void) {
#if BALANCE_PARKING_STICTION_ENABLE
    left_stiction = (ParkingStiction){0};
    g_id3_parking_stiction_nm = 0.0f;
#endif
    wheel_output_clear_debug();
}

int WheelLegBalance_ComputeWheelOutput(const WheelLegDebug *state, float torque,
                                       float torque_limit_nm, unsigned use_motion_yaw,
                                       const float wheel_window_nm[2]) {
    const int encoder_direction[2] = {WHEEL_LEFT_DIRECTION, WHEEL_RIGHT_DIRECTION};
    const unsigned id[2] = {WHEEL_LEFT_CAN_ID, WHEEL_RIGHT_CAN_ID};
    WheelOutputDebug out = {0};

    wheel_output_clear_debug();
    if (!isfinite(torque) || !isfinite(torque_limit_nm) || torque_limit_nm < 0.0f) {
        return 0;
    }

    out.requested_torque_nm = torque;
    out.applied_torque_nm =
        WHEEL_REQUEST_TORQUE_LIMIT_ENABLED ? clamp_symmetric(torque, torque_limit_nm) : torque;

    for (unsigned side = 0U; side < 2U; ++side) {
        const float cap = MotorCommand_CurrentTorqueLimitNm((uint8_t)id[side]);
        if (!(cap > 0.0f) || !isfinite(cap) || !state->wheel_valid[side] ||
            !isfinite(state->wheel_speed_rad_s[side])) {
            return 0;
        }
        out.applied_torque_nm = clamp_symmetric(out.applied_torque_nm, cap);
        out.speed_rad_s[side] = (float)encoder_direction[side] * state->wheel_speed_rad_s[side];
        out.speed_valid[side] = 1U;
    }

    out.torque_saturated = out.applied_torque_nm != out.requested_torque_nm;
    out.saturated = out.torque_saturated;

    float differential = 0.0f;
    if (use_motion_yaw && g_lmpc_motion.command.status == ROBOT_MOTION_TARGET_READY) {
        const float turn = g_lmpc_motion.command.turn_rad_s;
        float headroom = fmaxf(
            0.0f, fminf(torque_limit_nm, fminf(MotorCommand_CurrentTorqueLimitNm((uint8_t)id[0]),
                                               MotorCommand_CurrentTorqueLimitNm((uint8_t)id[1]))) -
                      fabsf(out.applied_torque_nm));
        if (wheel_window_nm != NULL) {
            const float directional_headroom = fminf(wheel_window_nm[1] - out.applied_torque_nm,
                                                     out.applied_torque_nm - wheel_window_nm[0]);
            headroom = fminf(headroom, fmaxf(0.0f, directional_headroom));
        }

        const float target =
            (turn != 0.0f)
                ? clamp_symmetric(ROBOT_MOTION_YAW_KP_NM_PER_RAD_S * (turn + state->gyro_rad_s[2]),
                                  ROBOT_MOTION_YAW_TORQUE_LIMIT_NM)
                : 0.0f;
        differential =
            g_lmpc_motion.applied_yaw_torque_nm +
            clamp_symmetric(target - g_lmpc_motion.applied_yaw_torque_nm,
                            ROBOT_MOTION_YAW_TORQUE_RATE_NM_S * (float)state->period_ms * 0.001f);
        differential = clamp_symmetric(differential, headroom);
        g_lmpc_motion.applied_yaw_torque_nm = differential;
    } else if (use_motion_yaw) {
        g_lmpc_motion.applied_yaw_torque_nm = 0.0f;
    }

    out.applied_per_side_nm[0] = out.applied_torque_nm + differential;
    out.applied_per_side_nm[1] = out.applied_torque_nm - differential;
    if (use_motion_yaw) {
        for (unsigned side = 0U; side < 2U; ++side) {
            float side_cap = MotorCommand_CurrentTorqueLimitNm((uint8_t)id[side]);
            if (WHEEL_REQUEST_TORQUE_LIMIT_ENABLED) {
                side_cap = fminf(side_cap, torque_limit_nm);
            }
#if BALANCE_WHEEL_DOB_ENABLE
            const float correction = g_balance_wheel_dob_side_nm[side];
            if (isfinite(correction) && correction != 0.0f) {
                const float requested = out.applied_per_side_nm[side] + correction;
                out.applied_per_side_nm[side] = clamp_symmetric(requested, side_cap);
                if (out.applied_per_side_nm[side] != requested) {
                    out.torque_saturated = 1U;
                    out.saturated = 1U;
                }
            }
#elif BALANCE_PARKING_STICTION_ENABLE
            if (side == 0U) {
                g_id3_parking_stiction_nm =
                    parking_left_assist(state, out.applied_per_side_nm[side], side_cap);
                out.applied_per_side_nm[side] += g_id3_parking_stiction_nm;
            }
#endif
        }
    }
    g_wheel_output = out;
    return 1;
}

static int balance_parameters_valid(const BalanceDebug *c) {
    if (!isfinite(c->wheel_scale) || c->wheel_scale < 0.0f || c->wheel_scale > 1.0f ||
        !isfinite(c->leg_scale) || c->leg_scale < 0.0f || c->leg_scale > 1.0f ||
        !isfinite(c->leg_hold_ratio) || c->leg_hold_ratio < 0.0f || c->leg_hold_ratio > 1.0f ||
        !isfinite(c->startup_wheel_damping_nm_s_per_rad) ||
        c->startup_wheel_damping_nm_s_per_rad < 0.0f ||
        c->startup_wheel_damping_nm_s_per_rad > 0.02f || !isfinite(c->startup_wheel_limit_nm) ||
        c->startup_wheel_limit_nm < 0.0f || c->startup_wheel_limit_nm > 0.02f ||
        !isfinite(c->position_window_m) || c->position_window_m < 0.0f ||
        c->position_window_m > 0.5f || !isfinite(c->parking_correction_limit_m) ||
        c->parking_correction_limit_m < 0.0f || c->parking_correction_limit_m > 0.1f ||
        !isfinite(c->pitch_trim_deg) || fabsf(c->pitch_trim_deg) > 10.0f ||
        !isfinite(c->parking_damping_gain_nm_per_m_s) ||
        c->parking_damping_gain_nm_per_m_s < 0.0f ||
        c->parking_damping_gain_nm_per_m_s > BALANCE_PARKING_DAMPING_MAX_GAIN ||
        c->parking_lean_enable > 1U || !isfinite(c->parking_lean_gain_rad_per_m) ||
        c->parking_lean_gain_rad_per_m < 0.0f ||
        c->parking_lean_gain_rad_per_m > BALANCE_PARKING_LEAN_MAX_GAIN_RAD_M) {
        return 0;
    }
    return 1;
}

static uint32_t measured_leg_pitch(const WheelLegDebug *state, float *mean_tp) {
    float torque[4];
    *mean_tp = 0.0f;
    for (unsigned i = 0U; i < 4U; ++i) {
        const JointCalibration *cal = &g_joint_calibration[i];
        if (!MotorCommand_MeasuredTorqueNm((uint8_t)cal->motor_id, &torque[i])) {
            return 0U;
        }
        torque[i] *= cal->ratio;
    }
    for (unsigned side = 0U; side < 2U; ++side) {
        const float *j = state->leg[side].jacobian;
        const float det = j[0] * j[3] - j[1] * j[2];
        if (!isfinite(det) || fabsf(det) < 1e-7f) {
            return 0U;
        }
        *mean_tp += 0.5f * (j[0] * torque[2U * side] - j[1] * torque[2U * side + 1U]) / det;
    }
    return isfinite(*mean_tp);
}

static float balance_com_update(const WheelLegDebug *state, const float x[6],
                                uint32_t learning_mode) {
    const float dt = (float)state->period_ms * 0.001f;
    const uint32_t enabled = g_balance_com.enable == 1U;
    const float applied = clamp_symmetric(g_balance_com.applied_phi_rad, BALANCE_COM_MAX_PHI_RAD);
    float target = applied;
    float tp = 0.0f;

    unsigned quiet =
        enabled && learning_mode && g_wheel_leg_rt.balance_active &&
        fabsf(state->body_pitch_rad) < BALANCE_COM_LEARN_BODY_RAD && fabsf(x[5]) < 0.12f &&
        fabsf(state->leg[0].angle - state->leg[1].angle) < ROBOT_STARTUP_ANGLE_ERROR_RAD &&
        fabsf(g_dual_hold.feedforward_n - g_dual_hold.feedforward_target_n) <=
            ROBOT_STARTUP_SUPPORT_ERROR_N &&
        !g_wheel_output.saturated && !g_wheel_output.torque_saturated && !g_joint_output.saturated;

    for (unsigned side = 0U; side < 2U; ++side) {
        quiet &= fabsf(state->wheel_speed_rad_s[side]) <= ROBOT_STANDUP_MAX_WHEEL_SPEED_RAD_S &&
                 fabsf(state->state[side][0]) < ROBOT_STANDUP_ENTRY_LEG_RAD &&
                 fabsf(state->angle_speed_rad_s[side]) < 0.15f &&
                 fabsf(state->length_speed_m_s[side]) <= ROBOT_STARTUP_LENGTH_SPEED_M_S &&
                 g_dual_hold.force_n[side] >= BALANCE_COM_MIN_SUPPORT_N &&
                 !g_dual_hold.force_saturated[side];
    }

    g_balance_com.learning = 0U;
    if (quiet && measured_leg_pitch(state, &tp)) {
        const float offset =
            BALANCE_COM_HEIGHT_M * x[4] + tp / (BALANCE_COM_BODY_MASS_PER_SIDE_KG * 9.80665f);
        if (fabsf(offset) <= BALANCE_COM_MAX_SAMPLE_OFFSET_M) {
            if (g_balance_com.quiet_ms < BALANCE_COM_QUIET_MS) {
                g_balance_com.quiet_ms += state->period_ms;
            }
            if (g_balance_com.quiet_ms >= BALANCE_COM_QUIET_MS) {
                g_balance_com.estimated_offset_m +=
                    dt / (BALANCE_COM_FILTER_S + dt) * (offset - g_balance_com.estimated_offset_m);
                const float correction =
                    clamp_symmetric(g_balance_com.estimated_offset_m / BALANCE_COM_HEIGHT_M -
                                        BALANCE_COM_DEFAULT_PHI_RAD,
                                    BALANCE_COM_ADAPT_LIMIT_RAD);
                target = clamp_symmetric(BALANCE_COM_DEFAULT_PHI_RAD + correction,
                                         BALANCE_COM_MAX_PHI_RAD);
                ++g_balance_com.samples;
                g_balance_com.learning = 1U;
            }
        } else {
            g_balance_com.quiet_ms = 0U;
        }
    } else {
        g_balance_com.quiet_ms = 0U;
    }

    if (!enabled) {
        target = 0.0f;
    }
    g_balance_com.applied_phi_rad =
        applied + clamp_symmetric(target - applied, BALANCE_COM_PHI_RATE_RAD_S * dt);
    return g_balance_com.applied_phi_rad;
}

static float parking_roll_wheel_bias(const WheelLegDebug *state, float length, const float x[6],
                                     const float reference[6], unsigned enabled) {
    if (!enabled) {
        g_wheel_leg_rt.parking_outward_ms = 0U;
        g_wheel_leg_rt.parking_wheel_bias = 0.0f;
        return 0.0f;
    }

    const float error = x[2] - g_wheel_leg_rt.balance_origin;
    const float outward_speed = x[3] * copysignf(1.0f, error);
    if (fabsf(error) >= BALANCE_PARKING_ROLL_ENTER_M &&
        outward_speed >= BALANCE_PARKING_ROLL_OUTWARD_M_S) {
        if (g_wheel_leg_rt.parking_outward_ms < BALANCE_PARKING_ROLL_DWELL_MS) {
            g_wheel_leg_rt.parking_outward_ms += state->period_ms;
        }
    } else {
        g_wheel_leg_rt.parking_outward_ms = 0U;
    }

    const float pitch_error = x[4] - reference[4];
    const float predicted_pitch =
        fmaxf(fabsf(pitch_error), fabsf(pitch_error + x[5] * ROBOT_HANDOVER_ABORT_LOOKAHEAD_S));
    const float leg_error =
        fmaxf(fabsf(state->state[0][0] - reference[0]), fabsf(state->state[1][0] - reference[0]));
    const float pitch_authority =
        fmaxf(0.0f, fminf(1.0f, (BALANCE_PARKING_ROLL_ZERO_PITCH_RAD - predicted_pitch) /
                                    (BALANCE_PARKING_ROLL_ZERO_PITCH_RAD -
                                     BALANCE_PARKING_ROLL_FULL_PITCH_RAD)));
    const float leg_authority = fmaxf(
        0.0f,
        fminf(1.0f, (BALANCE_PARKING_ROLL_ZERO_LEG_RAD - leg_error) /
                        (BALANCE_PARKING_ROLL_ZERO_LEG_RAD - BALANCE_PARKING_ROLL_FULL_LEG_RAD)));
    const float pose_authority = pitch_authority * leg_authority;

    float target = 0.0f;
    if (g_wheel_leg_rt.parking_outward_ms >= BALANCE_PARKING_ROLL_DWELL_MS) {
        const float position_authority =
            fminf(1.0f, (fabsf(error) - BALANCE_PARKING_ROLL_ENTER_M) /
                            (BALANCE_PARKING_ROLL_FULL_ERROR_M - BALANCE_PARKING_ROLL_ENTER_M));
        const float speed_authority = fminf(
            1.0f, (outward_speed - BALANCE_PARKING_ROLL_OUTWARD_M_S) /
                      (BALANCE_PARKING_ROLL_FULL_SPEED_M_S - BALANCE_PARKING_ROLL_OUTWARD_M_S));
        const float *gain = lmpc_reference_gain[LmpcTable_Nearest(length)];
        const float speed_term = gain[6] * (x[3] - reference[3]);
        if (speed_term * error < 0.0f) {
            target = clamp_symmetric(pose_authority * position_authority * speed_authority *
                                         BALANCE_PARKING_ROLL_RATE_TAPER * speed_term,
                                     BALANCE_PARKING_ROLL_BIAS_MAX_NM);
        }
    }

    const float slew = BALANCE_PARKING_ROLL_BIAS_RATE_NM_S * (float)state->period_ms * 0.001f;
    g_wheel_leg_rt.parking_wheel_bias =
        clamp_symmetric(g_wheel_leg_rt.parking_wheel_bias +
                            clamp_symmetric(target - g_wheel_leg_rt.parking_wheel_bias, slew),
                        pose_authority * BALANCE_PARKING_ROLL_BIAS_MAX_NM);
    return g_wheel_leg_rt.parking_wheel_bias;
}

static void normal_wheel_window(float speed_m_s, float limit_nm, uint32_t period_ms,
                                float window_nm[2]) {
    const float taper =
        fmaxf(0.0f, fminf(1.0f, (fabsf(speed_m_s) - ROBOT_WHEEL_PROPULSION_TAPER_M_S) /
                                    (ROBOT_WHEEL_PROPULSION_FULL_TAPER_M_S -
                                     ROBOT_WHEEL_PROPULSION_TAPER_M_S)));
    const float high_speed_cap = fminf(limit_nm, ROBOT_WHEEL_HIGH_SPEED_PROPULSION_NM);
    const float propulsion = limit_nm - taper * (limit_nm - high_speed_cap);
    const float previous = g_wheel_output.applied_torque_nm;
    const float step = lmpc_step[0] * (float)period_ms / LMPC_MODEL_PERIOD_MS;

    if (speed_m_s > 0.0f) {
        window_nm[1] = fminf(limit_nm, fmaxf(propulsion, previous - step));
    } else if (speed_m_s < 0.0f) {
        window_nm[0] = fmaxf(-limit_nm, fminf(-propulsion, previous + step));
    }
}

static void update_parking_lean_learner(const WheelLegDebug *state, const BalanceDebug *c,
                                        const float x[6], unsigned fixed_parking) {
    unsigned learn_mode = c->parking_lean_enable && c->parking_lean_gain_rad_per_m > 0.0f &&
                          fixed_parking && c->wheel_scale > 0.0f && c->leg_scale > 0.0f &&
                          g_dual_hold.angle_reference_mode == LEG_ANGLE_NEUTRAL &&
                          fabsf(g_dual_hold.angle_target_rad - HALF_PI_RAD) < 0.0001f;

    g_balance.parking_lean_learning = 0U;
    if (!learn_mode) {
        g_parking_learning_debug.gate_mask = 128U;
        ++g_parking_learning_debug.gate_count[7];
        ++g_parking_learning_debug.blocked_samples;
        if (!g_wheel_leg_rt.parking_recovery_active) {
            g_wheel_leg_rt.balance_parking_lean = 0.0f;
        }
        g_wheel_leg_rt.balance_parking_speed = 0.0f;
        g_wheel_leg_rt.balance_parking_settle_ms = 0U;
    } else {
        float dt = (float)state->period_ms * 0.001f;
        g_wheel_leg_rt.balance_parking_speed += dt / (BALANCE_PARKING_LEAN_FILTER_S + dt) *
                                                (x[3] - g_wheel_leg_rt.balance_parking_speed);

        uint32_t gates = 0U;
        if (fabsf(x[3]) > BALANCE_PARKING_LEAN_MAX_SPEED_M_S) {
            gates |= 1U;
        }
        if (fabsf(state->body_pitch_rad) > BALANCE_PARKING_LEAN_POSE_RAD) {
            gates |= 2U;
        }
        if (fabsf(x[5]) > BALANCE_PARKING_LEAN_BODY_RATE_RAD_S) {
            gates |= 4U;
        }
        if (fabsf(state->leg[0].angle - state->leg[1].angle) > BALANCE_PARKING_LEAN_POSE_RAD) {
            gates |= 8U;
        }
        if (g_wheel_output.saturated) {
            gates |= 16U;
        }
        if (g_wheel_output.torque_saturated) {
            gates |= 32U;
        }
        if (g_joint_output.saturated) {
            gates |= 64U;
        }

        g_parking_learning_debug.gate_mask = gates;
        if (gates != 0U) {
            ++g_parking_learning_debug.blocked_samples;
            for (unsigned i = 0U; i < 7U; ++i) {
                if (gates & (1U << i)) {
                    ++g_parking_learning_debug.gate_count[i];
                }
            }
            g_wheel_leg_rt.balance_parking_settle_ms = 0U;
        } else {
            if (g_wheel_leg_rt.balance_parking_settle_ms < BALANCE_PARKING_LEAN_SETTLE_MS) {
                g_wheel_leg_rt.balance_parking_settle_ms += state->period_ms;
            }
            if (g_wheel_leg_rt.balance_parking_settle_ms >= BALANCE_PARKING_LEAN_SETTLE_MS) {
                float speed = g_wheel_leg_rt.balance_parking_speed;
                speed = (fabsf(speed) <= BALANCE_PARKING_LEAN_SPEED_DEADBAND_M_S)
                            ? 0.0f
                            : (speed - copysignf(BALANCE_PARKING_LEAN_SPEED_DEADBAND_M_S, speed));
                float rate = clamp_symmetric(-c->parking_lean_gain_rad_per_m * speed,
                                             BALANCE_PARKING_LEAN_RATE_RAD_S);
                g_wheel_leg_rt.balance_parking_lean =
                    clamp_symmetric(g_wheel_leg_rt.balance_parking_lean + rate * dt,
                                    BALANCE_PARKING_LEAN_LIMIT_RAD);
                g_balance.parking_lean_learning = 1U;
            }
        }

        if (c->saturated || fabsf(c->torque_nm[0]) >= lmpc_limit[0] * c->wheel_scale - 1e-6f) {
            ++g_parking_learning_debug.input_limited_samples;
        }
    }

    ++g_parking_learning_debug.samples;
    if (g_balance.parking_lean_learning) {
        ++g_parking_learning_debug.learning_samples;
    }
    g_parking_learning_debug.tick_ms = state->tick_ms;
    g_parking_learning_debug.settle_ms = g_wheel_leg_rt.balance_parking_settle_ms;
    g_parking_learning_debug.filtered_speed_m_s = g_wheel_leg_rt.balance_parking_speed;
    g_parking_learning_debug.lean_rad = g_wheel_leg_rt.balance_parking_lean;
    g_parking_learning_debug.body_pitch_rad = state->body_pitch_rad;
    g_parking_learning_debug.body_rate_rad_s = x[5];
    g_parking_learning_debug.leg_split_rad = state->leg[0].angle - state->leg[1].angle;

    g_balance.parking_lean_rad = g_wheel_leg_rt.balance_parking_lean;
    g_balance.parking_lean_filtered_speed_m_s = g_wheel_leg_rt.balance_parking_speed;
}

static void publish_balance_result(uint32_t status, uint32_t lqr_running, uint32_t leg_lqr_limited,
                                   float length, const float x[6], const float reference[6],
                                   const float u[2], const float component[6], float wheel_scale) {
    g_wheel_leg_rt.balance_active = (status == 1U) && (lqr_running != 0U);
    if (!g_wheel_leg_rt.balance_active) {
        WheelLegBalance_ClearReference();
        if (status == 0U) {
            Lmpc_Reset();
        }
    } else {
        g_balance.pitch_trim_applied_deg = g_wheel_leg_rt.balance_pitch_trim;
    }

    g_balance.position_locked = g_wheel_leg_rt.balance_position_locked;
    g_balance.parking_target_m =
        g_wheel_leg_rt.balance_active ? g_wheel_leg_rt.balance_origin : 0.0f;
    g_balance.parking_error_m =
        g_wheel_leg_rt.balance_active ? (x[2] - g_wheel_leg_rt.balance_origin) : 0.0f;

    g_balance.status = status;
    g_balance.leg_length_m = length;
    g_balance.torque_nm[0] = (status == 1U) ? u[0] : 0.0f;
    g_balance.torque_nm[1] = (status == 1U) ? u[1] : 0.0f;
    g_balance.startup_wheel_damping_torque_nm = 0.0f;
    g_balance.saturated = (status == 1U) ? leg_lqr_limited : 0U;

    for (unsigned i = 0U; i < 6U; ++i) {
        g_balance.state[i] = x[i];
        g_balance.reference[i] = reference[i];
        g_balance.wheel_torque_component_nm[i] =
            (status == 1U) ? (component[i] * wheel_scale) : 0.0f;
    }
}

void WheelLegBalance_Update(const WheelLegDebug *state, uint32_t dual_active) {
    const BalanceDebug c = g_balance;
    float x[6] = {0.0f};
    float reference[6] = {0.0f};
    float u[2] = {0.0f};
    float startup_lqr[2] = {0.0f};
    float component[6] = {0.0f};
    float length = 0.0f;

    const uint32_t standing_up = robot_standup_active();
    const uint32_t handing_over = robot_handover_active();
    const unsigned startup_controller_only =
        standing_up || (handing_over && !g_wheel_leg_rt.startup_lqr_ready);
    const float startup_blend = g_wheel_leg_rt.control_active ? g_wheel_leg_rt.startup_blend : 1.0f;

    if (!c.enable || !dual_active) {
        publish_balance_result(0U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
        return;
    }
    if ((g_wheel_leg_rt.control_active && g_robot_control.startup_enable > 1U) ||
        !balance_parameters_valid(&c) ||
        ((c.pitch_trim_deg != 0.0f || g_wheel_leg_rt.balance_pitch_trim != 0.0f) &&
         (g_dual_hold.angle_reference_mode != LEG_ANGLE_NEUTRAL ||
          fabsf(g_dual_hold.angle_target_rad - HALF_PI_RAD) > 0.0001f))) {
        publish_balance_result(3U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
        return;
    }

    if (standing_up) {
        if (state->period_ms == 0U || state->period_ms > 10U ||
            state->feedback_detail != WHEEL_LEG_FEEDBACK_OK || !state->imu_valid ||
            !state->wheel_valid[0] || !state->wheel_valid[1]) {
            publish_balance_result(2U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
        for (unsigned side = 0U; side < 2U; ++side) {
            if (!state->leg_valid[side] || state->leg[side].length < LQR_LEG_MIN_M ||
                state->leg[side].length > LQR_LEG_MAX_M) {
                publish_balance_result(2U, 0U, 0U, length, x, reference, u, component,
                                       c.wheel_scale);
                return;
            }
        }
        if (fabsf(state->body_pitch_rad) > LMPC_MAX_PHI_RAD ||
            fabsf(state->leg[0].angle - HALF_PI_RAD) > ROBOT_STANDUP_MAX_LEG_ANGLE_RAD ||
            fabsf(state->leg[1].angle - HALF_PI_RAD) > ROBOT_STANDUP_MAX_LEG_ANGLE_RAD) {
            publish_balance_result(4U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
    }

    if (c.wheel_scale == 0.0f && c.leg_scale == 0.0f) {
        for (unsigned side = 0U; side < 2U; ++side) {
            if (!state->leg_valid[side] || state->leg[side].length < LQR_LEG_MIN_M ||
                state->leg[side].length > LQR_LEG_MAX_M) {
                publish_balance_result(2U, 0U, 0U, length, x, reference, u, component,
                                       c.wheel_scale);
                return;
            }
        }
        length = 0.5f * (state->leg[0].length + state->leg[1].length);
        publish_balance_result(1U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
        return;
    }

    for (unsigned side = 0U; side < 2U; ++side) {
        if (!state->state_valid[side] || !state->lqr_valid[side]) {
            publish_balance_result(2U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
    }
    for (unsigned side = 0U; side < 2U; ++side) {
        const float theta_limit =
            standing_up ? ROBOT_STANDUP_MAX_LEG_ANGLE_RAD : LMPC_MAX_THETA_RAD;
        const float relative_limit =
            standing_up ? ROBOT_STANDUP_MAX_LEG_ANGLE_RAD : LMPC_MAX_RELATIVE_LEG_RAD;
        if (fabsf(state->state[side][0]) > theta_limit ||
            fabsf(state->state[side][4]) > LMPC_MAX_PHI_RAD ||
            fabsf(state->leg[side].angle - HALF_PI_RAD) > relative_limit) {
            publish_balance_result(4U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
    }

    for (unsigned i = 0U; i < 6U; ++i) {
        x[i] = 0.5f * (state->state[0][i] + state->state[1][i]);
    }
    if (!g_wheel_leg_rt.balance_active) {
        g_wheel_leg_rt.balance_origin = x[2];
        g_wheel_leg_rt.startup_theta_reference = x[0];
        ParkingLearningDebug debug = {0};
        debug.episode = g_parking_learning_debug.episode + 1U;
        g_parking_learning_debug = debug;
    }

    unsigned normal_balance =
        !g_wheel_leg_rt.control_active || g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE;
    unsigned fixed_parking = (c.position_window_m == 0.0f) && normal_balance;
    const unsigned handover_parking = handing_over && (c.position_window_m == 0.0f);

    if (standing_up || handing_over) {
        g_wheel_leg_rt.balance_position_locked = 1U;
    } else if (fixed_parking || handover_parking) {
        if (!g_wheel_leg_rt.balance_position_locked) {
            g_wheel_leg_rt.balance_origin = x[2];
            g_wheel_leg_rt.balance_position_locked = 1U;
        }
    } else {
        g_wheel_leg_rt.balance_position_locked = 0U;
    }

    float window = c.position_window_m;
    if (standing_up || handing_over) {
        window = 0.0f;
    } else if (!normal_balance && window == 0.0f) {
        window = BALANCE_STARTUP_POSITION_WINDOW_M;
    }

    reference[2] = g_wheel_leg_rt.balance_origin;
    if (window > 0.0f && fabsf(g_wheel_leg_rt.balance_origin - x[2]) > window) {
        reference[2] = x[2] + clamp_symmetric(g_wheel_leg_rt.balance_origin - x[2], window);
        if (!standing_up && !handing_over) {
            g_wheel_leg_rt.balance_origin = reference[2];
        }
    }

    if (normal_balance && g_lmpc_motion.command.status == ROBOT_MOTION_TARGET_READY) {
        static const BalanceMotionReferenceConfig motion_cfg = {
            .max_speed_m_s = ROBOT_MOTION_MAX_FORWARD_M_S,
            .acceleration_m_s2 = ROBOT_MOTION_ACCEL_M_S2,
            .brake_acceleration_m_s2 = ROBOT_MOTION_BRAKE_M_S2,
            .stop_speed_m_s = ROBOT_WHEEL_STOP_SPEED_M_S,
            .stop_dwell_s = (float)ROBOT_WHEEL_STOP_DWELL_MS * 0.001f,
            .tracking_window_m = ROBOT_MOTION_POSITION_WINDOW_M,
        };
        if (!g_wheel_leg_rt.motion_reference.initialized) {
            g_wheel_leg_rt.motion_reference = (BalanceMotionReferenceState){
                .initialized = 1U,
                .goal_m = g_wheel_leg_rt.balance_origin,
                .position_reference_m = g_wheel_leg_rt.balance_origin,
                .previous_position_m = x[2],
            };
        }
        BalanceMotionReferenceOutput motion;
        if (!BalanceMotionReference_Update(&g_wheel_leg_rt.motion_reference, &motion_cfg, x[2],
                                           x[3], g_lmpc_motion.command.requested_forward_m_s,
                                           g_lmpc_motion.command.forward_m_s,
                                           (float)state->period_ms * 0.001f, &motion)) {
            publish_balance_result(2U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
        g_wheel_leg_rt.balance_origin = motion.goal_m;
        reference[2] = motion.position_reference_m;
        reference[3] = motion.velocity_m_s;
        g_wheel_leg_rt.balance_position_locked = motion.position_locked;
        fixed_parking = (c.position_window_m == 0.0f) && motion.position_locked &&
                        (g_lmpc_motion.command.turn_rad_s == 0.0f);
    }

    if (normal_balance && g_wheel_leg_rt.balance_position_locked && c.position_window_m == 0.0f &&
        c.parking_correction_limit_m > 0.0f) {
        reference[2] = x[2] - clamp_symmetric(x[2] - g_wheel_leg_rt.balance_origin,
                                              c.parking_correction_limit_m);
    }

    if (!g_wheel_leg_rt.balance_active) {
        g_wheel_leg_rt.balance_pitch_trim = 0.0f;
    }
    if (!g_wheel_leg_rt.control_active || g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE) {
        g_wheel_leg_rt.balance_pitch_trim +=
            clamp_symmetric(c.pitch_trim_deg - g_wheel_leg_rt.balance_pitch_trim,
                            BALANCE_PITCH_TRIM_RATE_DEG_S * (float)state->period_ms * 0.001f);
    } else if (!g_wheel_leg_rt.parking_recovery_active) {
        g_wheel_leg_rt.balance_pitch_trim = 0.0f;
    }

    reference[4] = -g_wheel_leg_rt.balance_pitch_trim * DEG_TO_RAD;
    if (c.wheel_scale > 0.0f && c.leg_scale > 0.0f) {
        reference[4] +=
            normal_balance
                ? balance_com_update(state, x, g_wheel_leg_rt.control_active && fixed_parking)
                : BALANCE_COM_DEFAULT_PHI_RAD;
    }
    if (g_wheel_leg_rt.parking_recovery_active) {
        reference[4] = g_wheel_leg_rt.parking_recovery_phi;
    }

    uint32_t leg_lqr_limited = 0U;
    if (standing_up || handing_over) {
        if (g_wheel_leg_rt.balance_active && !g_wheel_leg_rt.parking_recovery_active) {
            g_wheel_leg_rt.startup_theta_reference -= clamp_symmetric(
                g_wheel_leg_rt.startup_theta_reference,
                g_dual_hold.angle_reference_rate_rad_s * (float)state->period_ms * 0.001f);
        }
        reference[0] = g_wheel_leg_rt.startup_theta_reference;
        length = 0.5f * (state->leg[0].length + state->leg[1].length);
        if (!WheelLegStandup_NativeControl(state, length, x, reference, startup_lqr, component)) {
            publish_balance_result(2U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
        float startup_wheel_limit = g_wheel_leg_rt.parking_recovery_active
                                        ? WHEEL_TORQUE_LIMIT_NM
                                        : ROBOT_STANDUP_WHEEL_LIMIT_NM;
        startup_lqr[0] = clamp_symmetric(startup_lqr[0] * c.wheel_scale, startup_wheel_limit);
        startup_lqr[1] = clamp_symmetric(startup_lqr[1] * c.leg_scale * ROBOT_STANDUP_LQR_LEG_SCALE,
                                         ROBOT_STANDUP_SWING_LIMIT_NM);
        if (handover_parking && c.parking_correction_limit_m > 0.0f && !startup_controller_only) {
            reference[2] = x[2] - clamp_symmetric(x[2] - g_wheel_leg_rt.balance_origin,
                                                  c.parking_correction_limit_m);
        }
    }

    if (startup_controller_only) {
#if LMPC_FAST_CONTROL
        g_wheel_leg_rt.fast_lmpc.valid = 0U;
        g_wheel_leg_rt.fast_lmpc.elapsed_ms = 0U;
#endif
    } else {
        update_parking_lean_learner(state, &c, x, fixed_parking);
        reference[0] = handing_over ? (g_wheel_leg_rt.startup_theta_reference +
                                       startup_blend * (g_wheel_leg_rt.balance_parking_lean -
                                                        g_wheel_leg_rt.startup_theta_reference))
                                    : g_wheel_leg_rt.balance_parking_lean;
        if (g_wheel_leg_rt.parking_recovery_active) {
            reference[0] = g_wheel_leg_rt.startup_theta_reference;
        }

        float parking_damping = 0.0f;
        if (fixed_parking && c.wheel_scale > 0.0f) {
            parking_damping = -clamp_symmetric(c.parking_damping_gain_nm_per_m_s * x[3],
                                               BALANCE_PARKING_DAMPING_LIMIT_NM);
        }
        if (!LmpcControl_SetParkingDamping(parking_damping)) {
            publish_balance_result(3U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
        g_balance.parking_damping_torque_nm = parking_damping;
        g_balance.parking_damping_active =
            fixed_parking && c.wheel_scale > 0.0f && c.parking_damping_gain_nm_per_m_s > 0.0f;

        length = 0.5f * (state->leg[0].length + state->leg[1].length);
        const RobotMotionCommand command = g_lmpc_motion.command;
        const unsigned neutral =
            fixed_parking && g_lmpc_motion.armed &&
            state->feedback_detail == WHEEL_LEG_FEEDBACK_OK &&
            command.status == ROBOT_MOTION_TARGET_READY && command.forward_m_s == 0.0f &&
            command.requested_forward_m_s == 0.0f && command.turn_rad_s == 0.0f &&
            command.requested_turn_rad_s == 0.0f && c.wheel_scale > 0.0f && c.leg_scale > 0.0f;
        float parking_bias = parking_roll_wheel_bias(state, length, x, reference, neutral);

        float wheel_limit = (handing_over && !g_wheel_leg_rt.parking_recovery_active)
                                ? ROBOT_HANDOVER_WHEEL_LIMIT_NM
                                : WHEEL_TORQUE_LIMIT_NM;
        float swing_limit = normal_balance ? lmpc_limit[1] : ROBOT_HANDOVER_SWING_LIMIT_NM;
        float limits[2] = {
            wheel_limit * c.wheel_scale,
            swing_limit * c.leg_scale * (handing_over ? 1.0f : startup_blend),
        };
        float wheel_window[2] = {-limits[0], limits[0]};
        if (g_wheel_leg_rt.control_active && normal_balance) {
            normal_wheel_window(x[3], limits[0], state->period_ms, wheel_window);
            g_wheel_leg_rt.balance_wheel_window_nm[0] = wheel_window[0];
            g_wheel_leg_rt.balance_wheel_window_nm[1] = wheel_window[1];
        }

#if LMPC_FAST_CONTROL
        g_wheel_leg_rt.fast_lmpc.elapsed_ms += state->period_ms;
        if (!g_wheel_leg_rt.fast_lmpc.valid ||
            g_wheel_leg_rt.fast_lmpc.elapsed_ms >= LMPC_MODEL_PERIOD_MS) {
            g_wheel_leg_rt.fast_lmpc.elapsed_ms =
                g_wheel_leg_rt.fast_lmpc.valid
                    ? (g_wheel_leg_rt.fast_lmpc.elapsed_ms - LMPC_MODEL_PERIOD_MS)
                    : 0U;
            const uint32_t solve_period_ms = LMPC_MODEL_PERIOD_MS;
#ifndef LMPC_HOST_TEST
            const uint32_t deadline = (SystemCoreClock / 1000000U) * LMPC_FAST_SOLVE_DEADLINE_US;
            const uint32_t spent = lmpc_cycle_clock() - g_wheel_leg_rt.fast_cycle_start;
            const uint32_t budget = spent < deadline ? (deadline - spent) : 1U;
            if (!LmpcControl_UpdateWithWheelWindow(length, x, reference, limits, startup_blend,
                                                   solve_period_ms, parking_bias, wheel_window, u,
                                                   lmpc_cycle_clock, budget)) {
                publish_balance_result(2U, 0U, 0U, length, x, reference, u, component,
                                       c.wheel_scale);
                return;
            }
#else
            extern uint32_t LMPC_TestBudget;
            extern uint32_t LMPC_TestClock(void);
            if (!LmpcControl_UpdateWithWheelWindow(
                    length, x, reference, limits, startup_blend, solve_period_ms, parking_bias,
                    wheel_window, u, LMPC_TestBudget ? LMPC_TestClock : NULL, LMPC_TestBudget)) {
                publish_balance_result(2U, 0U, 0U, length, x, reference, u, component,
                                       c.wheel_scale);
                return;
            }
#endif
            for (unsigned i = 0U; i < 6U; ++i) {
                g_wheel_leg_rt.fast_lmpc.error[i] = x[i] - reference[i];
            }
            g_wheel_leg_rt.fast_lmpc.parking_damping_nm = parking_damping;
            g_wheel_leg_rt.fast_lmpc.parking_bias_nm = parking_bias;
            g_wheel_leg_rt.fast_lmpc.target_nm[0] = u[0];
            g_wheel_leg_rt.fast_lmpc.target_nm[1] = u[1];
            g_wheel_leg_rt.fast_lmpc.valid = 1U;
        } else {
            const float *gain = lmpc_reference_gain[LmpcTable_Nearest(length)];
            float correction = (parking_damping - g_wheel_leg_rt.fast_lmpc.parking_damping_nm) +
                               (parking_bias - g_wheel_leg_rt.fast_lmpc.parking_bias_nm);
            for (unsigned i = 0U; i < 6U; ++i) {
                const float error = x[i] - reference[i];
                if (!isfinite(error) || fabsf(error) > 1e6f) {
                    publish_balance_result(2U, 0U, 0U, length, x, reference, u, component,
                                           c.wheel_scale);
                    return;
                }
                correction -=
                    c.wheel_scale * gain[2U * i] * (error - g_wheel_leg_rt.fast_lmpc.error[i]);
            }
            u[0] =
                g_wheel_leg_rt.fast_lmpc.target_nm[0] + clamp_symmetric(correction, lmpc_step[0]);
            u[1] = g_wheel_leg_rt.fast_lmpc.target_nm[1];
        }

        u[0] = fmaxf(wheel_window[0], fminf(wheel_window[1], u[0]));
        u[1] = clamp_symmetric(u[1], limits[1]);
        if (!handing_over) {
            const float previous[2] = {g_wheel_output.applied_torque_nm, g_balance.torque_nm[1]};
            const float step_ratio = (float)state->period_ms / LMPC_MODEL_PERIOD_MS;
            for (unsigned i = 0U; i < 2U; ++i) {
                const float lower = (i == 0U) ? wheel_window[0] : -limits[i];
                const float upper = (i == 0U) ? wheel_window[1] : limits[i];
                const float anchor = clamp_symmetric(previous[i], limits[i]);
                const float command =
                    anchor + clamp_symmetric(u[i] - anchor, lmpc_step[i] * step_ratio);
                u[i] = fmaxf(lower, fminf(upper, command));
            }
        }
#else
#ifndef LMPC_HOST_TEST
        const uint32_t budget = (SystemCoreClock / 1000U) * 4U;
        if (!LmpcControl_UpdateWithWheelWindow(length, x, reference, limits, startup_blend,
                                               state->period_ms, parking_bias, wheel_window, u,
                                               lmpc_cycle_clock, budget)) {
            publish_balance_result(2U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
#else
        extern uint32_t LMPC_TestBudget;
        extern uint32_t LMPC_TestClock(void);
        if (!LmpcControl_UpdateWithWheelWindow(
                length, x, reference, limits, startup_blend, state->period_ms, parking_bias,
                wheel_window, u, LMPC_TestBudget ? LMPC_TestClock : NULL, LMPC_TestBudget)) {
            publish_balance_result(2U, 0U, 0U, length, x, reference, u, component, c.wheel_scale);
            return;
        }
#endif
        if (g_wheel_leg_rt.control_active && normal_balance) {
            const float anchor = clamp_symmetric(g_wheel_output.applied_torque_nm, limits[0]);
            const float step = lmpc_step[0] * (float)state->period_ms / LMPC_MODEL_PERIOD_MS;
            const float command = anchor + clamp_symmetric(u[0] - anchor, step);
            u[0] = fmaxf(wheel_window[0], fminf(wheel_window[1], command));
        }
#endif
        leg_lqr_limited = (fabsf(u[1]) >= limits[1]) && (limits[1] > 0.0f);
    }

    if (standing_up || handing_over) {
        const float blend = startup_controller_only ? 0.0f : startup_blend;
        for (unsigned i = 0U; i < 2U; ++i) {
            const float candidate = startup_lqr[i] + blend * (u[i] - startup_lqr[i]);
            float step = lmpc_step[i];
#if LMPC_FAST_CONTROL
            step *= (float)state->period_ms / LMPC_MODEL_PERIOD_MS;
#endif
            u[i] = g_wheel_leg_rt.startup_applied_nm[i] +
                   clamp_symmetric(candidate - g_wheel_leg_rt.startup_applied_nm[i], step);
        }
    }

    uint32_t lqr_running =
        standing_up || handing_over || c.wheel_scale > 0.0f || startup_blend > 0.0f;
#if BALANCE_WHEEL_DOB_ENABLE
    {
        const int direction[2] = {WHEEL_LEFT_DIRECTION, WHEEL_RIGHT_DIRECTION};
        const float bandwidth = BALANCE_WHEEL_DOB_BW_RAD_S;
        const float alpha = -expm1f(-bandwidth * (float)state->period_ms * 0.001f);
        const unsigned coasting_brake =
            g_wheel_leg_rt.motion_reference.initialized &&
            g_wheel_leg_rt.motion_reference.phase == BALANCE_MOTION_BRAKING &&
            !robot_wheels_stopped(state);
        const float dob_weight = coasting_brake ? 0.0f : 1.0f;
        for (unsigned side = 0U; side < 2U; ++side) {
            const float speed = state->wheel_speed_rad_s[side];
            if (!normal_balance || dob_weight <= 0.0f || !state->wheel_valid[side] ||
                !isfinite(speed)) {
                wheel_dob_z_nm[side] = 0.0f;
                g_balance_wheel_dob_side_nm[side] = 0.0f;
                continue;
            }
            const float previous = g_wheel_output.applied_per_side_nm[side];
            const float applied = isfinite(previous) ? previous : 0.0f;
            const float momentum =
                bandwidth * BALANCE_WHEEL_DOB_INERTIA_KG_M2 * speed * (float)direction[side];
            float z = wheel_dob_z_nm[side] + alpha * ((applied + momentum) - wheel_dob_z_nm[side]);
            const float disturbance = clamp_symmetric(z - momentum, BALANCE_WHEEL_DOB_LIMIT_NM);
            wheel_dob_z_nm[side] = disturbance + momentum;
            g_balance_wheel_dob_side_nm[side] = dob_weight * BALANCE_WHEEL_DOB_GAIN * disturbance;
        }
        g_balance_wheel_dob_nm =
            0.5f * (g_balance_wheel_dob_side_nm[0] + g_balance_wheel_dob_side_nm[1]);
    }
#endif
    publish_balance_result(1U, lqr_running, leg_lqr_limited, length, x, reference, u, component,
                           c.wheel_scale);
}

uint32_t WheelLegBalance_RunWheelTest(const WheelLegDebug *state) {
    static uint32_t active;
    static uint32_t stops;
    static uint32_t zero_count;
    static uint32_t zero_elapsed;
    static float zero_pitch;
    static float zero_rate;
    static float zero_min;
    static float zero_max;

    const WheelTestDebug c = g_wheel_test;
    uint32_t status = 0U;
    uint32_t saturated = 0U;
    uint32_t centered = 0U;
    float x[6] = {0.0f};
    float reference[6] = {0.0f};
    float u[2] = {0.0f};
    float pitch_error = 0.0f;
    float rate_error = 0.0f;

    if (!c.zero_request) {
        zero_count = 0U;
        zero_elapsed = 0U;
    }
    if (!c.enable && !c.zero_request && !active && !stops) {
        return 0U;
    }

    (void)WheelLegVmc_Update(state, 1U);

    int should_stop = 0;
    if (c.zero_request > 1U) {
        status = 3U;
        should_stop = 1;
    } else if (c.zero_request == 1U) {
        WheelLegBalance_ClearWheelOutput();
        active = 0U;
        if (!MOTOR_COMMAND_TX_ENABLED) {
            status = 5U;
            should_stop = 1;
        } else {
            status = 6U;
            float pitch = state->body_pitch_rad / DEG_TO_RAD;
            float rate = state->body_pitch_rate_rad_s;
            if (!state->imu_valid || !state->period_ms || state->period_ms > 10U ||
                !isfinite(pitch) || !isfinite(rate) || fabsf(rate) > 0.05f) {
                zero_count = 0U;
                zero_elapsed = 0U;
                g_wheel_test.zero_status = 3U;
            } else {
                if (!zero_count) {
                    zero_min = pitch;
                    zero_max = pitch;
                }
                zero_min = fminf(zero_min, pitch);
                zero_max = fmaxf(zero_max, pitch);
                if (zero_max - zero_min > 0.2f) {
                    zero_count = 0U;
                    zero_elapsed = 0U;
                    g_wheel_test.zero_status = 3U;
                } else {
                    ++zero_count;
                    zero_elapsed += state->period_ms;
                    if (zero_count == 1U) {
                        zero_pitch = pitch;
                        zero_rate = rate;
                    } else {
                        zero_pitch += (pitch - zero_pitch) / (float)zero_count;
                        zero_rate += (rate - zero_rate) / (float)zero_count;
                    }
                    g_wheel_test.zero_status = 1U;
                    if (zero_elapsed >= 500U) {
                        g_wheel_test.pitch_zero_deg = zero_pitch;
                        g_wheel_test.pitch_rate_bias_rad_s = zero_rate;
                        g_wheel_test.zero_request = 0U;
                        g_wheel_test.zero_status = 2U;
                        status = c.enable ? 6U : 0U;
                    }
                }
            }
            g_wheel_test.zero_samples = zero_count;
        }
    } else if (!c.enable) {
        should_stop = 1;
    } else if (!isfinite(c.leg_length_m) || c.leg_length_m < LQR_LEG_MIN_M ||
               c.leg_length_m > LQR_LEG_MAX_M || !isfinite(c.scale) || c.scale <= 0.0f ||
               c.scale > 1.0f || !isfinite(c.pitch_zero_deg) || fabsf(c.pitch_zero_deg) > 180.0f ||
               !isfinite(c.pitch_rate_bias_rad_s) || !isfinite(c.pitch_deadband_deg) ||
               c.pitch_deadband_deg < 0.0f || c.pitch_deadband_deg > 5.0f ||
               !isfinite(c.rate_deadband_rad_s) || c.rate_deadband_rad_s < 0.0f ||
               c.rate_deadband_rad_s > 0.1f) {
        status = 3U;
        should_stop = 1;
    } else if (!state->imu_valid || !state->period_ms || state->period_ms > 10U) {
        status = 2U;
        should_stop = 1;
    } else {
        pitch_error = state->body_pitch_rad / DEG_TO_RAD - c.pitch_zero_deg;
        rate_error = state->body_pitch_rate_rad_s - c.pitch_rate_bias_rad_s;
        x[0] = (pitch_error - clamp_symmetric(pitch_error, c.pitch_deadband_deg)) * DEG_TO_RAD;
        x[1] = rate_error - clamp_symmetric(rate_error, c.rate_deadband_rad_s);
        x[4] = -x[0];
        x[5] = -x[1];
        if (!lqr_control(c.leg_length_m, x, reference, u)) {
            status = 3U;
            should_stop = 1;
        } else {
            u[0] *= c.scale;
            centered = fabsf(pitch_error) <= c.pitch_deadband_deg &&
                       fabsf(rate_error) <= c.rate_deadband_rad_s;
            if (centered) {
                WheelLegBalance_ClearWheelOutput();
            } else if (!WheelLegBalance_ComputeWheelOutput(state, u[0], WHEEL_TEST_TORQUE_LIMIT_NM,
                                                           0U, NULL)) {
                status = 3U;
                should_stop = 1;
            } else {
                saturated = g_wheel_output.saturated;
            }
            if (!should_stop) {
                if (!MOTOR_COMMAND_TX_ENABLED) {
                    status = 5U;
                    should_stop = 1;
                } else {
                    status = 1U;
                    active = 1U;
                }
            }
        }
    }

    if (should_stop) {
        WheelLegBalance_ClearWheelOutput();
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        zero_count = 0U;
        zero_elapsed = 0U;
        if (active || c.enable) {
            stops = 3U;
        }
        active = 0U;
        u[0] = 0.0f;
        saturated = 0U;
    }

    float shaft_torque[8] = {0.0f};
    uint32_t active_mask = 0U;
    if (active) {
        shaft_torque[WHEEL_LEFT_CAN_ID - 1U] = g_wheel_output.applied_torque_nm;
        shaft_torque[WHEEL_RIGHT_CAN_ID - 1U] = g_wheel_output.applied_torque_nm;
        active_mask = (1U << (WHEEL_LEFT_CAN_ID - 1U)) | (1U << (WHEEL_RIGHT_CAN_ID - 1U));
    }

    if (!MotorCommand_SendOutputs(shaft_torque, active_mask) && MOTOR_COMMAND_TX_ENABLED) {
        status = 4U;
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        zero_count = 0U;
        zero_elapsed = 0U;
        active = 0U;
        stops = 3U;
        u[0] = 0.0f;
        saturated = 0U;
        WheelLegBalance_ClearWheelOutput();
    } else if (stops) {
        --stops;
    }

    if (status || c.enable || c.zero_request || g_wheel_test.status == 1U ||
        g_wheel_test.status == 6U) {
        g_wheel_test.status = status;
    }
    g_wheel_test.torque_nm = u[0];
    g_wheel_test.centered = centered;
    g_wheel_test.pitch_error_deg = pitch_error;
    g_wheel_test.pitch_rate_error_rad_s = rate_error;
    g_wheel_test.saturated = saturated;
    for (unsigned i = 0U; i < 6U; ++i) {
        g_wheel_test.state[i] = x[i];
    }
    for (unsigned i = 0U; i < 8U; ++i) {
        g_wheel_test.voltage_mv[i] = 0;
    }
    return 1U;
}
