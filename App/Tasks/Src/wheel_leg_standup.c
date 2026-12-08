/* Coupled LQR standup, smooth LQR->LMPC handover/retreat, and low-speed motion permission. */
#include "wheel_leg_internal.h"
#include "balance_parking_gains.h"
#include "balance_servo_gains.h"
#include "lmpc.h"
#include "lmpc_control.h"
#include "lqr_k.h"
#include "sbus_receiver.h"

volatile LmpcMotionDebug g_lmpc_motion;
volatile LmpcMotionArmDebug g_lmpc_motion_arm;

void WheelLegStandup_ClearMotion(RobotMotionStatus status) {
    g_lmpc_motion = (LmpcMotionDebug){.command.status = status};
    BalanceMotionReference_Reset(&g_wheel_leg_rt.motion_reference);
}

void WheelLegStandup_UpdateMotion(const WheelLegDebug *state) {
    static const RobotMotionConfig config = {
        1U,
        ROBOT_MOTION_MAX_FORWARD_M_S,
        ROBOT_MOTION_MAX_YAW_RAD_S,
        ROBOT_MOTION_ACCEL_M_S2,
        ROBOT_MOTION_YAW_ACCEL_RAD_S2,
    };

    RobotMotionCommand command = g_lmpc_motion.command;
    SbusSticks sticks = {0};
    (void)SBUS_GetSticks(&sticks);

    const RobotMotionPermission permission = {
        g_robot_control.remote_enable == 1U,
        g_robot_control.remote_switch_on != 0U,
        g_robot_control.enable && !g_robot_control.feedback_only && g_balance.enable &&
            g_balance.wheel_scale > 0.0f && g_balance.leg_scale > 0.0f && state->imu_valid &&
            state->wheel_valid[0] && state->wheel_valid[1] && state->leg_valid[0] &&
            state->leg_valid[1] && state->period_ms <= 2U * CONTROL_PERIOD_MS,
        g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE,
    };

    RobotMotion_Update(&config, &sticks, &permission, state->tick_ms, state->period_ms, &command);
    if (command.status != ROBOT_MOTION_TARGET_READY) {
        WheelLegStandup_ClearMotion(command.status);
        return;
    }

    if (!g_lmpc_motion.armed) {
        if (robot_wheels_stopped(state) && fabsf(sticks.forward) <= 0.05f &&
            fabsf(sticks.yaw) <= 0.05f) {
            g_lmpc_motion.neutral_ms += state->period_ms;
        } else {
            g_lmpc_motion.neutral_ms = 0U;
        }
        if (g_lmpc_motion.neutral_ms < ROBOT_WHEEL_STOP_DWELL_MS) {
            g_lmpc_motion.command = (RobotMotionCommand){.status = ROBOT_MOTION_NOT_READY};
            return;
        }
        g_lmpc_motion.armed = 1U;
    }
    g_lmpc_motion.command = command;
}

int WheelLegStandup_NativeControl(const WheelLegDebug *state, float length, const float x[6],
                                  const float reference[6], float u[2], float wheel_component[6]) {
    float gain[12];
    lqr_k(length, gain);

    if (g_wheel_leg_rt.startup_rollback_ms < ROBOT_STARTUP_ROLLBACK_DWELL_MS) {
        const unsigned rolling_back =
            state->wheel_valid[0] && state->wheel_valid[1] &&
            state->wheel_speed_rad_s[0] * WHEEL_RADIUS_M * WHEEL_LEFT_DIRECTION <
                -ROBOT_STARTUP_ROLLBACK_SPEED_M_S &&
            state->wheel_speed_rad_s[1] * WHEEL_RADIUS_M * WHEEL_RIGHT_DIRECTION <
                -ROBOT_STARTUP_ROLLBACK_SPEED_M_S;
        g_wheel_leg_rt.startup_rollback_ms =
            rolling_back ? (g_wheel_leg_rt.startup_rollback_ms + state->period_ms) : 0U;
    }

    const unsigned rollback = g_wheel_leg_rt.startup_rollback_ms >= ROBOT_STARTUP_ROLLBACK_DWELL_MS;
    if ((g_robot_control.startup_ready_mask & ROBOT_READY_POSE) || rollback) {
        g_wheel_leg_rt.startup_parking = 1U;
    }

    if (g_wheel_leg_rt.startup_parking) {
        float servo[12];
        float parking[12];
        float unused_integral[2];
        if (!BalanceServo_Gain(length, servo, unused_integral) ||
            !BalanceParking_Gain(length, parking, unused_integral)) {
            return 0;
        }
        const float blend_duration =
            rollback ? ROBOT_STARTUP_ROLLBACK_BLEND_S : ROBOT_NATIVE_PARKING_BLEND_S;
        const float delta = ((float)state->period_ms * 0.001f) / blend_duration;
        g_wheel_leg_rt.startup_parking_blend =
            fminf(1.0f, g_wheel_leg_rt.startup_parking_blend + delta);
        g_wheel_leg_rt.startup_servo_blend =
            fminf(1.0f, g_wheel_leg_rt.startup_servo_blend + delta);
        for (unsigned i = 0U; i < 12U; ++i) {
            servo[i] += g_wheel_leg_rt.startup_parking_blend * (parking[i] - servo[i]);
            gain[i] += g_wheel_leg_rt.startup_servo_blend * (servo[i] - gain[i]);
        }
    }

    u[0] = 0.0f;
    u[1] = 0.0f;
    for (unsigned col = 0U; col < 6U; ++col) {
        const float error = x[col] - reference[col];
        wheel_component[col] = -gain[2U * col] * error;
        u[0] += wheel_component[col];
        u[1] -= gain[2U * col + 1U] * error;
    }
    return isfinite(u[0]) && isfinite(u[1]);
}

static unsigned handover_attitude_quiet(const WheelLegDebug *state) {
    return state->imu_valid && fabsf(state->body_pitch_rad) <= ROBOT_HANDOVER_QUIET_BODY_RAD &&
           fabsf(state->body_pitch_rate_rad_s) <= ROBOT_HANDOVER_QUIET_BODY_RATE_RAD_S;
}

static void robot_handover_update(const WheelLegDebug *state, unsigned ready, float dt) {
    if (!g_wheel_leg_rt.startup_lqr_ready) {
        const unsigned ready_to_stop = ROBOT_READY_POSE | ROBOT_READY_WHEELS_STOPPED;
        g_wheel_leg_rt.startup_lqr_ramp_s =
            fminf(ROBOT_STARTUP_RAMP_S, g_wheel_leg_rt.startup_lqr_ramp_s + dt);
        if ((ready & ready_to_stop) == ready_to_stop &&
            state->feedback_detail == WHEEL_LEG_FEEDBACK_OK) {
            if (g_wheel_leg_rt.startup_lqr_wheel_quiet_ms < ROBOT_WHEEL_STOP_DWELL_MS) {
                g_wheel_leg_rt.startup_lqr_wheel_quiet_ms += state->period_ms;
            }
        } else {
            g_wheel_leg_rt.startup_lqr_wheel_quiet_ms = 0U;
        }

        g_wheel_leg_rt.startup_lqr_ready =
            g_wheel_leg_rt.startup_lqr_ramp_s >= ROBOT_STARTUP_RAMP_S &&
            g_wheel_leg_rt.startup_lqr_wheel_quiet_ms >= ROBOT_WHEEL_STOP_DWELL_MS &&
            (ready & ROBOT_READY_ALL) == ROBOT_READY_ALL && handover_attitude_quiet(state);
        if (!g_wheel_leg_rt.startup_lqr_ready) {
            return;
        }
    }

    const float pitch = state->body_pitch_rad;
    const float rate = state->body_pitch_rate_rad_s;
    if (fabsf(pitch) >= ROBOT_HANDOVER_ABORT_BODY_RAD ||
        (pitch * rate > 0.0f &&
         fabsf(pitch + rate * ROBOT_HANDOVER_ABORT_LOOKAHEAD_S) >= ROBOT_HANDOVER_ABORT_BODY_RAD)) {
        g_wheel_leg_rt.startup_handover_retreat = 1U;
    }

    if (g_wheel_leg_rt.startup_handover_retreat) {
        g_wheel_leg_rt.startup_wheel_quiet_ms = 0U;
        g_wheel_leg_rt.startup_blend =
            fmaxf(0.0f, g_wheel_leg_rt.startup_blend - dt / ROBOT_HANDOVER_RETREAT_S);
        if (g_wheel_leg_rt.startup_blend <= 0.0f) {
            g_wheel_leg_rt.startup_handover_retreat = 0U;
            g_wheel_leg_rt.startup_lqr_ready = 0U;
            g_wheel_leg_rt.startup_lqr_wheel_quiet_ms = 0U;
            g_wheel_leg_rt.startup_lqr_ramp_s = 0.0f;
            g_wheel_leg_rt.startup_settle_s = 0.0f;
            if (!g_wheel_leg_rt.parking_recovery_active) {
                g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_PREPARE;
            }
            LmpcControl_Reset();
        }
        return;
    }

    const unsigned quiet = handover_attitude_quiet(state);
    if (g_wheel_leg_rt.startup_blend < 1.0f) {
        g_wheel_leg_rt.startup_wheel_quiet_ms = 0U;
        if (quiet) {
            g_wheel_leg_rt.startup_blend =
                fminf(1.0f, g_wheel_leg_rt.startup_blend + dt / ROBOT_HANDOVER_BLEND_S);
        }
        return;
    }

    const unsigned ready_at_full =
        quiet && (ready & ROBOT_READY_WHEELS_STOPPED) &&
        state->feedback_detail == WHEEL_LEG_FEEDBACK_OK &&
        g_lmpc_control.mode == LMPC_CONTROL_MPC && g_lmpc.status == 1U &&
        fabsf(g_wheel_leg_rt.startup_applied_nm[0]) < ROBOT_HANDOVER_WHEEL_LIMIT_NM - 1e-6f &&
        fabsf(g_wheel_leg_rt.startup_applied_nm[1]) <= ROBOT_HANDOVER_SWING_LIMIT_NM;

    g_wheel_leg_rt.startup_wheel_quiet_ms =
        ready_at_full ? (g_wheel_leg_rt.startup_wheel_quiet_ms + state->period_ms) : 0U;
    if (g_wheel_leg_rt.startup_wheel_quiet_ms >= ROBOT_WHEEL_STOP_DWELL_MS) {
        g_wheel_leg_rt.parking_recovery_active = 0U;
        g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_BALANCE;
    }
}

static void robot_parking_recovery_update(const WheelLegDebug *state, unsigned ready, float dt) {
    const RobotMotionCommand command = g_lmpc_motion.command;
    const float error = state->body_pitch_rad + g_balance.reference[4];
    const float rate = state->body_pitch_rate_rad_s;
    const float tp_limit = ROBOT_HANDOVER_SWING_LIMIT_NM * g_balance.leg_scale;

    const unsigned neutral = g_balance.position_locked && g_balance.position_window_m == 0.0f &&
                             command.forward_m_s == 0.0f && command.requested_forward_m_s == 0.0f &&
                             command.turn_rad_s == 0.0f && command.requested_turn_rad_s == 0.0f;

    const unsigned growing = fabsf(error) >= ROBOT_PARKING_RETREAT_PITCH_RAD &&
                             fabsf(rate) >= ROBOT_PARKING_RETREAT_RATE_RAD_S &&
                             error * rate > 0.0f &&
                             fabsf(error + rate * ROBOT_HANDOVER_ABORT_LOOKAHEAD_S) >=
                                 ROBOT_PARKING_RETREAT_PREDICTED_RAD;

    const unsigned saturated =
        tp_limit > ROBOT_PARKING_RETREAT_TP_MARGIN_NM &&
        fabsf(g_balance.torque_nm[1]) >= tp_limit - ROBOT_PARKING_RETREAT_TP_MARGIN_NM;

    g_wheel_leg_rt.parking_saturation_ms =
        (g_balance.status == 1U && neutral && growing && saturated &&
         state->feedback_detail == WHEEL_LEG_FEEDBACK_OK)
            ? (g_wheel_leg_rt.parking_saturation_ms + state->period_ms)
            : 0U;

    if (g_wheel_leg_rt.parking_saturation_ms < ROBOT_PARKING_RETREAT_DWELL_MS) {
        return;
    }

    g_wheel_leg_rt.parking_saturation_ms = 0U;
    g_wheel_leg_rt.parking_recovery_active = 1U;
    g_wheel_leg_rt.parking_recovery_phi = g_balance.reference[4];
    g_wheel_leg_rt.startup_theta_reference = g_balance.reference[0];
    g_wheel_leg_rt.startup_handover_retreat = 1U;
    g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_RAMP;
    robot_handover_update(state, ready, dt);
}

void WheelLegStandup_UpdatePhase(const WheelLegDebug *state) {
    uint32_t ready = 0U;
    float forward[2] = {0.0f, 0.0f};
    float gap = 0.0f;
    float dt = (float)state->period_ms * 0.001f;

    if (state->leg_valid[0] && state->leg_valid[1]) {
        unsigned length_ok =
            fabsf(state->leg[0].length - state->leg[1].length) <= ROBOT_STARTUP_LENGTH_ERROR_M;
        unsigned pose_ok =
            state->imu_valid && fabsf(state->body_pitch_rad) <= ROBOT_STARTUP_ANGLE_ERROR_RAD;
        unsigned speed_ok = state->imu_valid && fabsf(state->body_pitch_rate_rad_s) <=
                                                    ROBOT_STANDUP_ENTRY_BODY_RATE_RAD_S;

        for (unsigned side = 0U; side < 2U; ++side) {
            forward[side] = state->leg[side].length * cosf(state->leg[side].angle);
            length_ok &= fabsf(state->leg[side].length - g_dual_hold.target_m) <=
                         ROBOT_STARTUP_LENGTH_ERROR_M;
            pose_ok &= fabsf(state->leg[side].angle - g_dual_hold.angle_target_rad) <=
                       ROBOT_STARTUP_ANGLE_ERROR_RAD;
            speed_ok &=
                fabsf(state->angle_speed_rad_s[side]) <= ROBOT_STARTUP_ANGLE_SPEED_RAD_S &&
                fabsf(state->length_speed_m_s[side]) <= ROBOT_STARTUP_LENGTH_SPEED_M_S &&
                state->wheel_valid[side] &&
                fabsf(state->wheel_speed_rad_s[side]) <= ROBOT_STANDUP_MAX_WHEEL_SPEED_RAD_S;
        }

        gap = forward[0] - forward[1];
        if (isfinite(gap) && fabsf(gap) <= ROBOT_STANDUP_FORWARD_GAP_M) {
            ready |= ROBOT_READY_GAP;
        }
        if (length_ok) {
            ready |= ROBOT_READY_LENGTH;
        }
        if (pose_ok) {
            ready |= ROBOT_READY_POSE;
        }
        if (speed_ok) {
            ready |= ROBOT_READY_SPEED;
        }
        if (isfinite(g_dual_hold.feedforward_n) && isfinite(g_dual_hold.feedforward_target_n) &&
            fabsf(g_dual_hold.feedforward_n - g_dual_hold.feedforward_target_n) <=
                ROBOT_STARTUP_SUPPORT_ERROR_N) {
            ready |= ROBOT_READY_SUPPORT;
        }
    }

    if (robot_wheels_stopped(state)) {
        ready |= ROBOT_READY_WHEELS_STOPPED;
    }

    g_robot_control.wheel_forward_m[0] = forward[0];
    g_robot_control.wheel_forward_m[1] = forward[1];
    g_robot_control.wheel_forward_gap_m = gap;
    g_robot_control.startup_ready_mask = ready;

    unsigned output_requested = (g_balance.wheel_scale != 0.0f) || (g_balance.leg_scale != 0.0f);
    if (!g_robot_control.startup_enable || !output_requested) {
        g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_BALANCE;
        g_wheel_leg_rt.startup_blend = 1.0f;
    } else {
        if (!g_wheel_leg_rt.control_active) {
            g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_PREPARE;
            g_wheel_leg_rt.startup_elapsed_s = 0.0f;
            g_wheel_leg_rt.startup_blend = 0.0f;
            g_wheel_leg_rt.startup_settle_s = 0.0f;
            g_wheel_leg_rt.startup_wheel_quiet_ms = 0U;
        }

        if (state->period_ms != 0U && state->period_ms <= 10U && state->state_valid[0] &&
            state->state_valid[1] && state->lqr_valid[0] && state->lqr_valid[1]) {
            g_wheel_leg_rt.startup_elapsed_s =
                fminf(g_wheel_leg_rt.startup_elapsed_s + dt, 3600.0f);
            if (g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_PREPARE) {
                const float tolerance = fmaxf(1e-5f, g_dual_hold.angle_reference_rate_rad_s * dt);
                unsigned references_ready = g_dual_hold.status == 1U;
                for (unsigned side = 0U; side < 2U; ++side) {
                    references_ready &= fabsf(g_dual_hold.angle_reference_rad[side] -
                                              g_dual_hold.angle_target_rad) <= tolerance;
                }
                const unsigned stable = (ready & ROBOT_READY_POSE) && references_ready &&
                                        state->feedback_detail == WHEEL_LEG_FEEDBACK_OK;
                g_wheel_leg_rt.startup_settle_s =
                    stable ? (g_wheel_leg_rt.startup_settle_s + dt) : 0.0f;
                if (g_wheel_leg_rt.startup_settle_s >= ROBOT_STANDUP_SETTLE_S) {
                    g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_RAMP;
                }
            } else if (g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_RAMP) {
                robot_handover_update(state, ready, dt);
            } else if (g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE) {
                robot_parking_recovery_update(state, ready, dt);
            }
        } else {
            g_wheel_leg_rt.startup_wheel_quiet_ms = 0U;
            g_wheel_leg_rt.startup_lqr_wheel_quiet_ms = 0U;
            g_wheel_leg_rt.parking_saturation_ms = 0U;
        }
    }

    g_robot_control.startup_phase = g_wheel_leg_rt.startup_phase;
    g_robot_control.startup_wheel_quiet_ms = g_wheel_leg_rt.startup_wheel_quiet_ms;
    g_robot_control.startup_elapsed_s = g_wheel_leg_rt.startup_elapsed_s;
    g_robot_control.startup_settle_s = g_wheel_leg_rt.startup_settle_s;
    g_robot_control.startup_blend = g_wheel_leg_rt.startup_blend;
}
