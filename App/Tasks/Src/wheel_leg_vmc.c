/* Dual-leg VMC axial support, local swing PD, differential leg sync, and CAN torque dispatch. */
#include "wheel_leg_internal.h"
#include "joint_calibration.h"
#include "lqr_k.h"
#include <stddef.h>

volatile float g_balance_roll_force_n;
static float roll_rate_filtered;

volatile DualHoldDebug g_dual_hold = {
    .target_m = LEG_DEFAULT_TARGET_M,
    .position_kp = LEG_DEFAULT_POSITION_KP,
    .speed_kp = LEG_DEFAULT_SPEED_KP,
    .speed_ki = LEG_DEFAULT_SPEED_KI,
    .max_speed_m_s = LEG_DEFAULT_MAX_SPEED_M_S,
    .filter_tau_s = LEG_DEFAULT_FILTER_TAU_S,
    .max_force_n = LEG_DEFAULT_MAX_FORCE_N,
    .feedforward_target_n = LEG_DEFAULT_SUPPORT_FORCE_N,
    .feedforward_rate_n_s = LEG_DEFAULT_SUPPORT_RATE_N_S,
    .overlength_kp_n_per_m = LEG_DEFAULT_OVERLENGTH_KP,
    .overlength_margin_m = LEG_DEFAULT_OVERLENGTH_MARGIN_M,
    .overlength_startup_s = LEG_DEFAULT_OVERLENGTH_STARTUP_S,
    .overlength_transition_m = LEG_DEFAULT_OVERLENGTH_TRANSITION_M,
    .length_error_deadband_m = LEG_DEFAULT_LENGTH_ERROR_DEADBAND_M,
    .length_speed_deadband_m_s = LEG_DEFAULT_LENGTH_SPEED_DEADBAND_M_S,
    .support_only = LEG_DEFAULT_SUPPORT_ONLY,
    .angle_kp_nm_per_rad = LEG_DEFAULT_ANGLE_KP_NM_PER_RAD,
    .angle_kd_nm_s_per_rad = LEG_DEFAULT_ANGLE_KD_NM_S_PER_RAD,
    .angle_limit_nm = LEG_DEFAULT_ANGLE_LIMIT_NM,
    .angle_reference_mode = LEG_DEFAULT_ANGLE_REFERENCE_MODE,
    .angle_target_rad = LEG_DEFAULT_ANGLE_TARGET_RAD,
    .angle_reference_rate_rad_s = LEG_DEFAULT_ANGLE_REFERENCE_RATE_RAD_S,
    .sync_ratio = LEG_DEFAULT_SYNC_RATIO,
    .sync_position_kp = LEG_DEFAULT_SYNC_POSITION_KP,
    .sync_speed_kp = LEG_DEFAULT_SYNC_SPEED_KP,
    .sync_max_speed_rad_s = LEG_DEFAULT_SYNC_MAX_SPEED_RAD_S,
    .sync_filter_tau_s = LEG_DEFAULT_SYNC_FILTER_TAU_S,
    .sync_limit_nm = LEG_DEFAULT_SYNC_LIMIT_NM,
    .sync_rate_nm_s = LEG_DEFAULT_SYNC_RATE_NM_S,
    .direction = {-1, -1, 1, 1},
    .load_enable = LEG_DEFAULT_LOAD_ENABLE,
    .load_ki_n_per_m_s = LEG_DEFAULT_LOAD_KI_N_PER_M_S,
    .load_limit_n = LEG_DEFAULT_LOAD_LIMIT_N,
    .load_rate_n_s = LEG_DEFAULT_LOAD_RATE_N_S,
    .sync_recovery_priority_enable = LEG_DEFAULT_SYNC_RECOVERY_PRIORITY,
    .sync_priority_scale = 1.0f,
};

volatile JointOutputDebug g_joint_output;

void WheelLegVmc_ClearJointOutput(void) {
    g_joint_output = (JointOutputDebug){0};
}

static int dual_parameters_valid(const DualHoldDebug *c) {
    if (c->support_only > 1U || c->load_enable > 1U || c->sync_recovery_priority_enable > 1U) {
        return 0;
    }
    if (c->angle_reference_mode != LEG_ANGLE_CAPTURE &&
        c->angle_reference_mode != LEG_ANGLE_NEUTRAL) {
        return 0;
    }
    const float params[] = {
        c->target_m,
        c->position_kp,
        c->speed_kp,
        c->speed_ki,
        c->max_speed_m_s,
        c->filter_tau_s,
        c->max_force_n,
        c->feedforward_target_n,
        c->feedforward_rate_n_s,
        c->overlength_kp_n_per_m,
        c->overlength_margin_m,
        c->overlength_startup_s,
        c->overlength_transition_m,
        c->length_error_deadband_m,
        c->length_speed_deadband_m_s,
        c->angle_kp_nm_per_rad,
        c->angle_kd_nm_s_per_rad,
        c->angle_limit_nm,
        c->angle_target_rad,
        c->angle_reference_rate_rad_s,
        c->sync_ratio,
        c->sync_position_kp,
        c->sync_speed_kp,
        c->sync_max_speed_rad_s,
        c->sync_filter_tau_s,
        c->sync_limit_nm,
        c->sync_rate_nm_s,
        c->load_ki_n_per_m_s,
        c->load_limit_n,
        c->load_rate_n_s,
    };
    for (unsigned i = 0U; i < sizeof(params) / sizeof(params[0]); ++i) {
        if (!isfinite(params[i]) || params[i] < 0.0f) {
            return 0;
        }
    }
    for (unsigned i = 0U; i < 4U; ++i) {
        if (c->direction[i] != 1 && c->direction[i] != -1) {
            return 0;
        }
    }
    if (c->target_m < 0.04f || c->target_m > 0.14f || c->max_speed_m_s <= 0.0f ||
        c->max_force_n <= 0.0f || c->feedforward_target_n > c->max_force_n ||
        c->feedforward_rate_n_s <= 0.0f || c->overlength_margin_m > 0.02f ||
        c->overlength_startup_s > 5.0f || c->overlength_transition_m > 0.01f ||
        c->length_error_deadband_m > 0.005f || c->length_speed_deadband_m_s > 0.02f ||
        c->angle_target_rad <= 0.0f || c->angle_target_rad >= 3.141592653589793f ||
        c->angle_reference_rate_rad_s <= 0.0f || c->angle_reference_rate_rad_s > 1.0f ||
        c->sync_ratio > 1.0f || c->sync_position_kp > 50.0f || c->sync_speed_kp > 0.2f ||
        c->sync_max_speed_rad_s <= 0.0f || c->sync_max_speed_rad_s > 20.0f ||
        c->sync_filter_tau_s > 0.1f || c->sync_limit_nm > 0.3f ||
        c->sync_ratio * c->sync_limit_nm > 0.2f || c->sync_rate_nm_s <= 0.0f ||
        c->sync_rate_nm_s > 2.0f) {
        return 0;
    }
    if (c->load_ki_n_per_m_s > 100.0f || c->load_limit_n > 5.0f || c->load_rate_n_s > 1.0f) {
        return 0;
    }
    if (c->load_enable &&
        (!c->support_only || c->speed_ki != 0.0f || c->load_ki_n_per_m_s <= 0.0f ||
         c->load_limit_n <= 0.0f || c->load_rate_n_s <= 0.0f)) {
        return 0;
    }
    return 1;
}

uint32_t WheelLegVmc_Update(const WheelLegDebug *state, uint32_t output_owned) {
    static uint32_t active;
    static uint32_t stops;
    static float integral[2];
    static float filtered[2];
    static float feedforward;
    static float angle_reference[2];
    static float overlength_elapsed;
    static float sync_error_filtered;
    static float sync_applied[2];
    static float sync_priority_scale = 1.0f;
    static float load_force[2];

    const DualHoldDebug c = g_dual_hold;
    if (!output_owned && !c.enable && !active && !stops) {
        WheelLegBalance_ClearWheelOutput();
        WheelLegVmc_ClearJointOutput();
        return 0U;
    }

    float pitch_trim = (g_balance.enable && g_balance.status == 1U)
                           ? (g_balance.pitch_trim_applied_deg * DEG_TO_RAD)
                           : 0.0f;
    float parking_lean =
        (g_balance.enable && g_balance.status == 1U) ? g_balance.parking_lean_rad : 0.0f;
    float angle_target = c.angle_target_rad - pitch_trim + parking_lean;
    if (g_balance.enable && g_balance.status == 1U && g_balance.wheel_scale > 0.0f &&
        g_balance.leg_scale > 0.0f && c.angle_reference_mode == LEG_ANGLE_NEUTRAL) {
        angle_target += g_balance.reference[4] + pitch_trim;
    }

    const uint32_t standing_up = robot_standup_active();
    float dt = 0.0f;
    JointOutputDebug joint_out = {0};
    float error[2] = {0.0f};
    float force[2] = {0.0f};
    float torque[4] = {0.0f};
    float joint_cap_all[4] = {0.0f};
    float error_control[2] = {0.0f};
    float speed_control[2] = {0.0f};
    float angle_error[2] = {0.0f};
    float pitch[2] = {0.0f};
    float angle_hold[2] = {0.0f};
    float lqr_pitch[2] = {0.0f};
    float force_requested[2] = {0.0f};
    float force_bound[2] = {0.0f};
    float overlength_force[2] = {0.0f};
    float overlength_blend = 0.0f;
    float sync_difference = 0.0f;
    float sync_speed = 0.0f;
    float sync_target_speed = 0.0f;
    float sync_used[2] = {0.0f};
    float sync_previous[2] = {sync_applied[0], sync_applied[1]};
    uint32_t sync_priority_active = 0U;
    uint32_t force_saturated[2] = {0U};
    float load_applied[2] = {0.0f};
    uint32_t load_frozen[2] = {0U};
    uint32_t status = 0U;
    int stop_requested = 0;

    if (output_owned || !c.enable) {
        stop_requested = 1;
    } else if (!dual_parameters_valid(&c)) {
        status = 3U;
        stop_requested = 1;
    } else if (!state->leg_valid[0] || !state->leg_valid[1] || !state->period_ms ||
               state->period_ms > 10U) {
        status = 2U;
        stop_requested = 1;
    } else if (!MOTOR_COMMAND_TX_ENABLED) {
        status = 5U;
        stop_requested = 1;
    } else if (g_balance.enable && g_balance.status != 1U) {
        status = (g_balance.status == 3U) ? 3U : 2U;
        stop_requested = 1;
    } else {
        for (unsigned i = 0U; i < 4U; ++i) {
            joint_out.speed_rad_s[i] = state->joint_speed_rad_s[i / 2U][1U - (i % 2U)];
            if (!isfinite(joint_out.speed_rad_s[i])) {
                status = 3U;
                stop_requested = 1;
                break;
            }
        }
    }

    if (!stop_requested) {
        dt = (float)state->period_ms * 0.001f;
        if (!active) {
            overlength_elapsed = 0.0f;
        }
        overlength_elapsed = fminf(overlength_elapsed + dt, 5.0f);
        overlength_blend = (c.overlength_startup_s > 0.0f)
                               ? fminf(overlength_elapsed / c.overlength_startup_s, 1.0f)
                               : 1.0f;
        feedforward +=
            clamp_symmetric(c.feedforward_target_n - feedforward, c.feedforward_rate_n_s * dt);

        for (unsigned side = 0U; side < 2U; ++side) {
            if (!active || !c.load_enable) {
                load_force[side] = 0.0f;
            }
            load_applied[side] = clamp_symmetric(load_force[side], c.load_limit_n);
            load_force[side] = load_applied[side];
        }

        sync_difference = remainderf(state->leg[0].angle - state->leg[1].angle, TWO_PI_RAD);
        sync_speed = state->angle_speed_rad_s[0] - state->angle_speed_rad_s[1];
        if (!isfinite(sync_difference) || !isfinite(sync_speed)) {
            status = 3U;
            stop_requested = 1;
        }
    }

    if (!stop_requested) {
        if (!active || c.sync_ratio == 0.0f) {
            sync_error_filtered = 0.0f;
            sync_applied[0] = 0.0f;
            sync_applied[1] = 0.0f;
            sync_priority_scale = 1.0f;
        } else {
            sync_error_filtered +=
                dt / (c.sync_filter_tau_s + dt) * (-sync_difference - sync_error_filtered);
            sync_target_speed =
                clamp_symmetric(c.sync_position_kp * sync_error_filtered, c.sync_max_speed_rad_s);
            float correction = c.sync_speed_kp * (sync_target_speed - sync_speed);
            if (!isfinite(correction)) {
                status = 3U;
                stop_requested = 1;
            } else {
                for (unsigned side = 0U; side < 2U; ++side) {
                    float request =
                        (side ? -1.0f : 1.0f) * correction * (state->leg[side].length / 0.07f);
                    request = c.sync_ratio * clamp_symmetric(request, c.sync_limit_nm);
                    sync_applied[side] = clamp_symmetric(request, c.sync_ratio * c.sync_limit_nm);
                }
            }
        }
    }

    if (!stop_requested) {
        for (unsigned side = 0U; side < 2U; ++side) {
            if (!active) {
                angle_reference[side] = state->leg[side].angle;
            } else if (c.angle_reference_mode == LEG_ANGLE_NEUTRAL ||
                       (g_wheel_leg_rt.control_active &&
                        (g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_PREPARE ||
                         g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_RAMP))) {
                angle_reference[side] += clamp_symmetric(angle_target - angle_reference[side],
                                                         c.angle_reference_rate_rad_s * dt);
            }
            angle_error[side] =
                remainderf(angle_reference[side] - state->leg[side].angle, TWO_PI_RAD);
            const float tp = c.angle_kp_nm_per_rad * angle_error[side] -
                             c.angle_kd_nm_s_per_rad * state->angle_speed_rad_s[side];
            if (!isfinite(tp)) {
                status = 3U;
                stop_requested = 1;
                break;
            }
            float hold_ratio = g_balance.enable ? g_balance.leg_hold_ratio : 1.0f;
            if (standing_up) {
                hold_ratio = 0.0f;
            } else if (robot_handover_active()) {
                hold_ratio *= g_wheel_leg_rt.startup_blend;
            }
            angle_hold[side] = hold_ratio * clamp_symmetric(tp, c.angle_limit_nm);
            lqr_pitch[side] = g_balance.enable ? g_balance.torque_nm[1] : 0.0f;
            pitch[side] = angle_hold[side] + lqr_pitch[side];
        }
    }

    if (!stop_requested) {
        float desired_scale = 1.0f;
        float neutral_error[2] = {
            remainderf(angle_target - state->leg[0].angle, TWO_PI_RAD),
            remainderf(angle_target - state->leg[1].angle, TWO_PI_RAD),
        };
        if (c.sync_recovery_priority_enable && c.angle_reference_mode == LEG_ANGLE_NEUTRAL &&
            g_balance.enable && g_balance.leg_scale > 0.0f && g_balance.status == 1U &&
            neutral_error[0] * neutral_error[1] > 0.0f && pitch[0] * neutral_error[0] > 0.0f &&
            pitch[1] * neutral_error[1] > 0.0f) {
            float budget_scale = 1.0f;
            for (unsigned side = 0U; side < 2U; ++side) {
                if (sync_applied[side] * pitch[side] < 0.0f) {
                    budget_scale =
                        fminf(budget_scale, (1.0f - LEG_SYNC_RECOVERY_RESERVE_RATIO) *
                                                fabsf(pitch[side]) / fabsf(sync_applied[side]));
                }
            }
            float blend = fminf(1.0f, fminf(fabsf(neutral_error[0]), fabsf(neutral_error[1])) /
                                          LEG_SYNC_RECOVERY_BLEND_RAD);
            desired_scale = 1.0f - blend * (1.0f - budget_scale);
        }

        if (desired_scale < sync_priority_scale) {
            sync_priority_scale = desired_scale;
        } else {
            float raw_delta = fmaxf(fabsf(sync_applied[0] - sync_previous[0]),
                                    fabsf(sync_applied[1] - sync_previous[1]));
            float raw_max = fmaxf(fabsf(sync_applied[0]), fabsf(sync_applied[1]));
            float release = fmaxf(0.0f, c.sync_rate_nm_s * dt - raw_delta) / fmaxf(raw_max, 1e-6f);
            sync_priority_scale += fminf(desired_scale - sync_priority_scale, release);
        }
        sync_priority_scale = fmaxf(0.0f, fminf(1.0f, sync_priority_scale));
        sync_priority_active = sync_priority_scale < 0.999999f &&
                               fmaxf(fabsf(sync_applied[0]), fabsf(sync_applied[1])) > 1e-6f;

        float roll_diff_n = 0.0f;
#if BALANCE_ROLL_ENABLE
        if (active && g_balance.enable && state->imu_valid &&
            isfinite(g_balance_roll_rad) && isfinite(g_balance_roll_rate_rad_s)) {
            const float roll_alpha = dt / (BALANCE_ROLL_RATE_FILTER_S + dt);
            roll_rate_filtered += roll_alpha * (g_balance_roll_rate_rad_s - roll_rate_filtered);
            const float roll_err = continuous_deadband(g_balance_roll_rad, BALANCE_ROLL_DEADBAND_RAD);
            roll_diff_n = clamp_symmetric(
                BALANCE_ROLL_KP_N_PER_RAD * roll_err + BALANCE_ROLL_KD_N_S_PER_RAD * roll_rate_filtered,
                BALANCE_ROLL_FORCE_LIMIT_N);
        } else {
            roll_rate_filtered = 0.0f;
        }
#endif
        g_balance_roll_force_n = roll_diff_n;

        for (unsigned side = 0U; side < 2U; ++side) {
            sync_used[side] = sync_priority_scale * sync_applied[side];
            pitch[side] += sync_used[side];
#if ROBOT_LEG_PD_TEST_SIDE >= 0
            if (side != (unsigned)ROBOT_LEG_PD_TEST_SIDE) {
                angle_hold[side] = 0.0f;
                pitch[side] = 0.0f;
            }
#endif
            error[side] = c.target_m - state->leg[side].length;
            error_control[side] = continuous_deadband(error[side], c.length_error_deadband_m);
            float target = c.position_kp * error_control[side];
            if (!isfinite(target)) {
                status = 3U;
                stop_requested = 1;
                break;
            }
            float desired_speed = clamp_symmetric(target, c.max_speed_m_s);
            if (!active) {
                filtered[side] = 0.0f;
            }
            filtered[side] += dt / (c.filter_tau_s + dt) * (desired_speed - filtered[side]);
            speed_control[side] =
                continuous_deadband(state->length_speed_m_s[side], c.length_speed_deadband_m_s);
            float speed_error = filtered[side] - speed_control[side];
            float next = integral[side];

            const float integral_limit = fminf(LEG_HEIGHT_INTEGRAL_LIMIT_N, c.max_force_n);
            if (fabsf(feedforward - c.feedforward_target_n) <=
                LEG_HEIGHT_INTEGRAL_SUPPORT_ERROR_N) {
                next = clamp_symmetric(next + clamp_symmetric(c.speed_ki * speed_error * dt,
                                                              LEG_HEIGHT_INTEGRAL_RATE_N_S * dt),
                                       integral_limit);
            }
            if (c.speed_ki == 0.0f) {
                next = 0.0f;
            }

            overlength_force[side] =
                -overlength_blend * c.overlength_kp_n_per_m *
                smooth_extension(-error[side] - c.overlength_margin_m, c.overlength_transition_m);
            const float roll_force = (side == 0U) ? -roll_diff_n : roll_diff_n;
            float base = c.speed_kp * speed_error + feedforward + overlength_force[side] +
                         load_applied[side] + roll_force;
            if (!isfinite(next) || !isfinite(base) || !isfinite(base + next)) {
                status = 3U;
                stop_requested = 1;
                break;
            }
            next = clamp_symmetric(next, c.max_force_n);

            float force_limit = c.max_force_n;
            float joint_cap[2] = {0.0f, 0.0f};
            for (unsigned joint = 0U; joint < 2U; ++joint) {
                unsigned index = side * 2U + joint;
                const JointCalibration *cal = &g_joint_calibration[index];
                const float shaft_cap = MotorCommand_CurrentTorqueLimitNm((uint8_t)cal->motor_id);
                if (!(shaft_cap > 0.0f) || !isfinite(shaft_cap) || !(cal->ratio > 0.0f) ||
                    !isfinite(cal->ratio)) {
                    status = 3U;
                    stop_requested = 1;
                    break;
                }
                joint_cap[joint] = fminf(JOINT_MAX_MODEL_TORQUE_NM, shaft_cap * cal->ratio);
                joint_cap_all[index] = joint_cap[joint];
                const float jacobian = fabsf(state->leg[side].jacobian[1U - joint]);
                if (!isfinite(jacobian)) {
                    status = 3U;
                    stop_requested = 1;
                    break;
                }
                if (jacobian > 1e-6f) {
                    force_limit = fminf(force_limit, joint_cap[joint] / jacobian);
                }
            }
            if (stop_requested) {
                break;
            }

            float sum = base + next;
            float force_floor = c.support_only ? 0.0f : -force_limit;
            const float previous_sum = base + integral[side];
            const float previous_force = fmaxf(force_floor, fminf(previous_sum, force_limit));
            const float next_force = fmaxf(force_floor, fminf(sum, force_limit));
            unsigned accept = fabsf(sum - next_force) <= fabsf(previous_sum - previous_force);
            for (unsigned joint = 0U; joint < 2U; ++joint) {
                const float jf = state->leg[side].jacobian[1U - joint];
                const float swing = state->leg[side].jacobian[3U - joint] * pitch[side];
                const float previous_violation =
                    fmaxf(0.0f, fabsf(jf * previous_force + swing) - joint_cap[joint]);
                const float next_violation =
                    fmaxf(0.0f, fabsf(jf * next_force + swing) - joint_cap[joint]);
                accept &= next_violation <= previous_violation + 1e-7f;
            }
            if (c.speed_ki == 0.0f || accept) {
                integral[side] = next;
            }

            force_requested[side] = base + integral[side];
            force_bound[side] = force_limit;
            force_saturated[side] =
                (force_requested[side] > force_limit) || (force_requested[side] < force_floor);
            force[side] = fmaxf(force_floor, fminf(force_requested[side], force_limit));

            for (unsigned joint = 0U; joint < 2U; ++joint) {
                unsigned index = side * 2U + joint;
                torque[index] = state->leg[side].jacobian[1U - joint] * force[side] +
                                state->leg[side].jacobian[3U - joint] * pitch[side];
                if (fabsf(torque[index]) > joint_cap[joint]) {
                    torque[index] = clamp_symmetric(torque[index], joint_cap[joint]);
                    joint_out.saturated = 1U;
                }
            }
        }
    }

    if (!stop_requested) {
        if (g_balance.enable) {
            float torque_cap = (standing_up || robot_handover_active())
                                   ? ROBOT_STANDUP_WHEEL_LIMIT_NM
                                   : WHEEL_TORQUE_LIMIT_NM;
            if (g_wheel_leg_rt.parking_recovery_active) {
                torque_cap = WHEEL_TORQUE_LIMIT_NM;
            }
            const float *wheel_window = (g_wheel_leg_rt.control_active &&
                                         g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE)
                                            ? g_wheel_leg_rt.balance_wheel_window_nm
                                            : NULL;
            if (!WheelLegBalance_ComputeWheelOutput(state, g_balance.torque_nm[0], torque_cap, 1U,
                                                    wheel_window)) {
                status = 3U;
                stop_requested = 1;
            } else if (g_wheel_output.saturated) {
                g_balance.saturated = 1U;
            }
        } else {
            WheelLegBalance_ClearWheelOutput();
        }
    }

    if (!stop_requested) {
        status = 1U;
        active = 1U;
        g_joint_output = joint_out;
    } else {
        WheelLegBalance_ClearWheelOutput();
        WheelLegVmc_ClearJointOutput();
        g_dual_hold.enable = 0U;
        g_balance.enable = 0U;
        g_balance.torque_nm[0] = 0.0f;
        g_balance.torque_nm[1] = 0.0f;
        g_balance.startup_wheel_damping_torque_nm = 0.0f;
        for (unsigned i = 0U; i < 6U; ++i) {
            g_balance.wheel_torque_component_nm[i] = 0.0f;
        }
        integral[0] = 0.0f;
        integral[1] = 0.0f;
        filtered[0] = 0.0f;
        filtered[1] = 0.0f;
        feedforward = 0.0f;
        load_force[0] = 0.0f;
        load_force[1] = 0.0f;
        load_applied[0] = 0.0f;
        load_applied[1] = 0.0f;
        WheelLegBalance_ClearReference();
        overlength_elapsed = 0.0f;
        overlength_blend = 0.0f;
        angle_reference[0] = 0.0f;
        angle_reference[1] = 0.0f;
        angle_error[0] = 0.0f;
        angle_error[1] = 0.0f;
        pitch[0] = 0.0f;
        pitch[1] = 0.0f;
        angle_hold[0] = 0.0f;
        angle_hold[1] = 0.0f;
        lqr_pitch[0] = 0.0f;
        lqr_pitch[1] = 0.0f;
        sync_error_filtered = 0.0f;
        sync_applied[0] = 0.0f;
        sync_applied[1] = 0.0f;
        sync_difference = 0.0f;
        sync_speed = 0.0f;
        sync_target_speed = 0.0f;
        sync_used[0] = 0.0f;
        sync_used[1] = 0.0f;
        sync_priority_scale = 1.0f;
        sync_priority_active = 0U;
        for (unsigned i = 0U; i < 4U; ++i) {
            torque[i] = 0.0f;
        }
        force[0] = 0.0f;
        force[1] = 0.0f;
        error_control[0] = 0.0f;
        error_control[1] = 0.0f;
        speed_control[0] = 0.0f;
        speed_control[1] = 0.0f;
        overlength_force[0] = 0.0f;
        overlength_force[1] = 0.0f;
        force_requested[0] = 0.0f;
        force_requested[1] = 0.0f;
        force_bound[0] = 0.0f;
        force_bound[1] = 0.0f;
        force_saturated[0] = 0U;
        force_saturated[1] = 0U;
        if (active || c.enable) {
            stops = 3U;
        }
        active = 0U;
    }

    float shaft_torque[8] = {0.0f};
    uint32_t active_mask = 0U;
    if (active) {
        for (unsigned i = 0U; i < 4U; ++i) {
            const JointCalibration *cal = &g_joint_calibration[i];
            shaft_torque[cal->motor_id - 1U] = torque[i] / cal->ratio;
            active_mask |= 1U << (cal->motor_id - 1U);
        }
        if (g_balance.enable) {
            shaft_torque[WHEEL_LEFT_CAN_ID - 1U] = g_wheel_output.applied_per_side_nm[0];
            shaft_torque[WHEEL_RIGHT_CAN_ID - 1U] = g_wheel_output.applied_per_side_nm[1];
            active_mask |= (1U << (WHEEL_LEFT_CAN_ID - 1U)) | (1U << (WHEEL_RIGHT_CAN_ID - 1U));
        }
    }

    if (output_owned) {
        stops = 0U;
    } else if (!MotorCommand_SendOutputs(shaft_torque, active_mask) && MOTOR_COMMAND_TX_ENABLED) {
        status = 4U;
        g_dual_hold.enable = 0U;
        g_balance.enable = 0U;
        stops = 3U;
        (void)MotorCommand_SendOutputs(NULL, 0U);
        for (unsigned i = 0U; i < 4U; ++i) {
            torque[i] = 0.0f;
        }
        active = 0U;
        WheelLegBalance_ClearWheelOutput();
        WheelLegVmc_ClearJointOutput();
        sync_error_filtered = 0.0f;
        sync_applied[0] = 0.0f;
        sync_applied[1] = 0.0f;
        sync_difference = 0.0f;
        sync_speed = 0.0f;
        sync_target_speed = 0.0f;
        sync_used[0] = 0.0f;
        sync_used[1] = 0.0f;
        sync_priority_scale = 1.0f;
        sync_priority_active = 0U;
        load_force[0] = 0.0f;
        load_force[1] = 0.0f;
        load_applied[0] = 0.0f;
        load_applied[1] = 0.0f;
        WheelLegBalance_ClearReference();
    } else if (stops) {
        --stops;
    }

    if (c.load_enable && status == 1U) {
        unsigned ready =
            state->imu_valid &&
            fabsf(state->body_pitch_rad - pitch_trim) <= ROBOT_STARTUP_ANGLE_ERROR_RAD &&
            fabsf(state->body_pitch_rate_rad_s) <= ROBOT_STARTUP_BODY_RATE_RAD_S &&
            fabsf(feedforward - c.feedforward_target_n) <= ROBOT_STARTUP_SUPPORT_ERROR_N &&
            overlength_blend >= 1.0f &&
            (!g_wheel_leg_rt.control_active ||
             g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE);

        for (unsigned side = 0U; side < 2U; ++side) {
            load_frozen[side] = 1U;
            if (!ready || joint_out.saturated || g_wheel_output.saturated ||
                force_saturated[side] ||
                fabsf(state->leg[side].angle - angle_target) > ROBOT_STARTUP_ANGLE_ERROR_RAD ||
                fabsf(state->angle_speed_rad_s[side]) > ROBOT_STARTUP_ANGLE_SPEED_RAD_S ||
                fabsf(state->length_speed_m_s[side]) > ROBOT_STARTUP_LENGTH_SPEED_M_S) {
                continue;
            }
            float rate =
                clamp_symmetric(c.load_ki_n_per_m_s * error_control[side], c.load_rate_n_s);
            float candidate = clamp_symmetric(load_force[side] + rate * dt, c.load_limit_n);
            float candidate_force = force_requested[side] + candidate - load_applied[side];
            if (!isfinite(candidate_force) || candidate_force < 0.0f ||
                candidate_force > force_bound[side]) {
                continue;
            }
            unsigned headroom_ok = 1U;
            for (unsigned joint = 0U; joint < 2U; ++joint) {
                unsigned index = side * 2U + joint;
                float predicted_nm = state->leg[side].jacobian[1U - joint] * candidate_force +
                                     state->leg[side].jacobian[3U - joint] * pitch[side];
                headroom_ok &=
                    isfinite(predicted_nm) && fabsf(predicted_nm) <= joint_cap_all[index];
            }
            if (headroom_ok) {
                load_force[side] = candidate;
                load_frozen[side] = 0U;
            }
        }
    }

    if (status || c.enable || g_dual_hold.status == 1U) {
        g_dual_hold.status = status;
    }
    g_dual_hold.feedforward_n = feedforward;
    g_dual_hold.overlength_blend = overlength_blend;
    g_dual_hold.sync_angle_difference_rad = sync_difference;
    g_dual_hold.sync_speed_difference_rad_s = sync_speed;
    g_dual_hold.sync_filtered_error_rad = sync_error_filtered;
    g_dual_hold.sync_target_speed_rad_s = sync_target_speed;
    g_dual_hold.sync_priority_scale = sync_priority_scale;
    g_dual_hold.sync_priority_active = sync_priority_active;

    for (unsigned i = 0U; i < 2U; ++i) {
        g_dual_hold.error_m[i] = error[i];
        g_dual_hold.force_n[i] = force[i];
        g_dual_hold.length_error_control_m[i] = error_control[i];
        g_dual_hold.length_speed_control_m_s[i] = speed_control[i];
        g_dual_hold.overlength_force_n[i] = overlength_force[i];
        g_dual_hold.force_requested_n[i] = force_requested[i];
        g_dual_hold.force_limit_n[i] = force_bound[i];
        g_dual_hold.force_saturated[i] = force_saturated[i];
        g_dual_hold.angle_reference_rad[i] = angle_reference[i];
        g_dual_hold.angle_error_rad[i] = angle_error[i];
        g_dual_hold.pitch_torque_nm[i] = pitch[i];
        g_dual_hold.angle_hold_torque_nm[i] = angle_hold[i];
        g_dual_hold.lqr_pitch_torque_nm[i] = lqr_pitch[i];
        g_dual_hold.sync_raw_torque_nm[i] = sync_applied[i];
        g_dual_hold.sync_torque_nm[i] = sync_used[i];
        g_dual_hold.load_force_n[i] = load_applied[i];
        g_dual_hold.load_frozen[i] = load_frozen[i];
    }
    for (unsigned i = 0U; i < 4U; ++i) {
        g_dual_hold.joint_torque_nm[i] = torque[i];
    }
    for (unsigned i = 0U; i < 8U; ++i) {
        g_dual_hold.voltage_mv[i] = 0;
    }
    return 1U;
}

#if ROBOT_LEG_PD_TEST_SIDE >= 0
void WheelLegVmc_RunLegPdTest(const WheelLegDebug *state) {
    static uint32_t active;
    static uint32_t started_ms;
    const unsigned side = (unsigned)ROBOT_LEG_PD_TEST_SIDE;

    g_wheel_test.enable = 0U;
    g_wheel_test.zero_request = 0U;
    g_balance.enable = 0U;
    WheelLegBalance_Update(state, 0U);

    g_dual_hold.position_kp = 0.0f;
    g_dual_hold.speed_kp = 0.0f;
    g_dual_hold.speed_ki = 0.0f;
    g_dual_hold.feedforward_target_n = 0.0f;
    g_dual_hold.overlength_kp_n_per_m = 0.0f;
    g_dual_hold.sync_ratio = 0.0f;
    g_dual_hold.load_enable = 0U;
    g_dual_hold.angle_reference_mode = LEG_ANGLE_NEUTRAL;
    g_dual_hold.angle_target_rad = HALF_PI_RAD;
    g_dual_hold.angle_reference_rate_rad_s = 0.1f;
    g_dual_hold.angle_kp_nm_per_rad = 0.04f;
    g_dual_hold.angle_kd_nm_s_per_rad = 0.004f;
    g_dual_hold.angle_limit_nm = 0.005f;

    if (g_robot_control.enable && !g_robot_control.feedback_only) {
        float error = state->leg[side].angle - HALF_PI_RAD;
        unsigned valid = state->leg_valid[0] && state->leg_valid[1] && state->period_ms != 0U &&
                         state->period_ms <= 10U && isfinite(error) &&
                         fabsf(error) <= (active ? 20.0f : 15.0f) * DEG_TO_RAD &&
                         isfinite(state->angle_speed_rad_s[side]) &&
                         fabsf(state->angle_speed_rad_s[side]) <= 1.0f;
        for (unsigned i = 0U; i < 2U; ++i) {
            valid &= state->leg[i].length >= LQR_LEG_MIN_M && state->leg[i].length <= LQR_LEG_MAX_M;
        }
        if (!valid || (active && (uint32_t)(state->tick_ms - started_ms) >= 3000U)) {
            if (!valid) {
                WheelLegSafety_RecordFault(state, 2U);
            }
            WheelLegSafety_Stop(valid ? 0U : 2U);
        } else {
            if (!active) {
                started_ms = state->tick_ms;
            }
            active = 1U;
        }
    }

    g_dual_hold.enable = g_robot_control.enable && !g_robot_control.feedback_only;
    (void)WheelLegVmc_Update(state, 0U);
    if (g_dual_hold.enable && g_dual_hold.status == 1U) {
        g_robot_control.status = 1U;
    } else {
        if (g_robot_control.enable) {
            uint32_t status = g_dual_hold.status;
            WheelLegSafety_RecordFault(state, status);
            WheelLegSafety_Stop(status);
            (void)WheelLegVmc_Update(state, 0U);
        }
        active = 0U;
    }
}
#endif
