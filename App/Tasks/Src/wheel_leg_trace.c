/* Startup trace, 51.2 s parking ring buffer, and passive LMPC shadow benchmark. */
#include "wheel_leg_internal.h"
#include "lmpc.h"
#include "lmpc_control.h"
#include "lmpc_shadow.h"
#include "lmpc_tables.h"
#include <stddef.h>

#if !defined(LMPC_HOST_TEST) && (defined(__CC_ARM) || defined(__ARMCC_VERSION) || defined(__GNUC__))
__attribute__((section(".bss.lmpc_startup_trace")))
#endif
volatile LmpcStartupTraceDebug g_lmpc_startup_trace;

volatile WheelBalanceTraceDebug g_balance_trace;
volatile LmpcShadowDebug g_lmpc_shadow = {.input_mode = 1U};

void WheelLegTrace_CaptureStartup(const WheelLegDebug *state, uint32_t requested, uint32_t phase) {
    static uint32_t was_requested;
    static uint32_t last_fault;
    static uint32_t previous_tick;
    static uint32_t previous_phase;

    if (!requested) {
        was_requested = 0U;
        return;
    }
    if (!was_requested) {
        g_lmpc_startup_trace.count = 0U;
        g_lmpc_startup_trace.fault_valid = 0U;
        ++g_lmpc_startup_trace.episode;
        last_fault = g_robot_control.last_fault.count;
    }
    was_requested = 1U;

    if (g_robot_control.status == 1U) {
        if (g_lmpc_startup_trace.count >= LMPC_STARTUP_TRACE_ROWS) {
            return;
        }
        if (g_lmpc_startup_trace.count != 0U && phase == previous_phase &&
            (g_lmpc_startup_trace.count >= LMPC_STARTUP_TRACE_ROWS - 2U ||
             state->tick_ms - previous_tick < ROBOT_STARTUP_TRACE_PERIOD_MS)) {
            return;
        }
    }
    previous_tick = state->tick_ms;
    previous_phase = phase;

    LmpcStartupTraceRow row = {0};
    row.tick_ms = state->tick_ms;
    row.active = g_robot_control.enable && (g_robot_control.status == 1U);
    row.phase = phase;
    row.fault = row.active ? 0U : g_robot_control.last_fault.reason;

    for (unsigned i = 0U; i < 6U; ++i) {
        row.state[i] = 0.5f * (state->state[0][i] + state->state[1][i]);
        row.reference[i] = g_balance.reference[i];
    }

    row.ready_mask = g_robot_control.startup_ready_mask;
    row.control_mode =
        (row.active && phase == ROBOT_STARTUP_PREPARE) ? LMPC_CONTROL_LQR : g_lmpc_control.mode;
    row.handover_blend = g_robot_control.startup_blend;

    for (unsigned i = 0U; i < 4U; ++i) {
        row.joint_request_nm[i] = g_dual_hold.joint_torque_nm[i];
    }
    row.wheel_shaft_speed_rad_s[0] = state->wheel_speed_rad_s[0];
    row.wheel_shaft_speed_rad_s[1] = state->wheel_speed_rad_s[1];
    row.lmpc_tp_nm = g_balance.torque_nm[1];
    row.wheel_torque_nm = g_wheel_output.applied_torque_nm;

    for (unsigned side = 0U; side < 2U; ++side) {
        row.leg_angle_rad[side] = state->leg[side].angle;
        row.angle_reference_rad[side] = g_dual_hold.angle_reference_rad[side];
        row.local_tp_nm[side] = g_dual_hold.angle_hold_torque_nm[side];
        row.sync_tp_nm[side] = g_dual_hold.sync_torque_nm[side];
        row.axial_force_n[side] = g_dual_hold.force_n[side];
        row.leg_length_m[side] = state->leg[side].length;
    }
    for (unsigned i = 0U; i < 8U; ++i) {
        row.voltage_mv[i] = g_dual_hold.voltage_mv[i];
    }

    if (g_lmpc_startup_trace.count < LMPC_STARTUP_TRACE_ROWS) {
        g_lmpc_startup_trace.rows[g_lmpc_startup_trace.count++] = row;
    }
    if (!row.active && (g_robot_control.last_fault.count != last_fault || row.fault != 0U)) {
        g_lmpc_startup_trace.fault_row = row;
        g_lmpc_startup_trace.fault_valid = 1U;
    }
    last_fault = g_robot_control.last_fault.count;
}

void WheelLegTrace_CaptureBalance(const WheelLegDebug *state) {
    static uint32_t was_active;
    static uint32_t last_tick;

    uint32_t active = g_robot_control.enable && (g_robot_control.status == 1U) &&
                      (g_dual_hold.status == 1U) && (g_balance.status == 1U);
    if (!active) {
        was_active = 0U;
        return;
    }
    if (!was_active) {
        g_balance_trace.next = 0U;
        g_balance_trace.count = 0U;
        last_tick = state->tick_ms - WHEEL_BALANCE_TRACE_PERIOD_MS;
    }
    was_active = 1U;
    if ((uint32_t)(state->tick_ms - last_tick) < WHEEL_BALANCE_TRACE_PERIOD_MS) {
        return;
    }
    last_tick = state->tick_ms;

    WheelBalanceTraceRow row = {0};
    row.tick_ms = state->tick_ms;
    const float tp_limit = lmpc_limit[1] * g_balance.leg_scale;
    row.flags =
        1U | (g_wheel_output.saturated ? 2U : 0U) | (g_wheel_output.torque_saturated ? 4U : 0U) |
        ((tp_limit > 0.0f && fabsf(g_balance.torque_nm[1]) >= tp_limit - 1e-6f) ? 8U : 0U) |
        ((uint32_t)g_robot_control.startup_phase << 8) |
        (g_balance.parking_lean_learning ? 65536U : 0U) |
        (((robot_standup_active() || robot_handover_active()) &&
          g_wheel_leg_rt.startup_parking_blend > 0.0f)
             ? 131072U
             : 0U) |
        ((g_wheel_leg_rt.startup_phase == ROBOT_STARTUP_BALANCE &&
          (g_wheel_leg_rt.balance_wheel_window_nm[1] - g_wheel_leg_rt.balance_wheel_window_nm[0] <
           2.0f * WHEEL_TORQUE_LIMIT_NM * g_balance.wheel_scale - 1e-6f))
             ? WHEEL_BALANCE_TRACE_PROPULSION_LIMIT
             : 0U) |
        ((g_parking_learning_debug.gate_mask & 255U) << 24);

    for (unsigned i = 0U; i < 6U; ++i) {
        row.state[i] = g_balance.state[i];
    }
    row.position_error_m = g_balance.position_locked
                               ? g_balance.parking_error_m
                               : (g_balance.state[2] - g_balance.reference[2]);
    row.wheel_requested_nm = g_wheel_output.requested_torque_nm;
    row.wheel_applied_nm = g_wheel_output.applied_torque_nm;
    row.leg_tp_nm = g_balance.torque_nm[1];
    row.parking_lean_rad = g_balance.parking_lean_rad;
    row.parking_filtered_speed_m_s = g_balance.parking_lean_filtered_speed_m_s;
    for (unsigned side = 0U; side < 2U; ++side) {
        row.wheel_voltage_mv[side] = g_wheel_output.voltage_mv[side];
    }
    row.leg_length_m = g_balance.leg_length_m;

    unsigned next = g_balance_trace.next;
    g_balance_trace.rows[next] = row;
    g_balance_trace.next = (next + 1U) % WHEEL_BALANCE_TRACE_ROWS;
    if (g_balance_trace.count < WHEEL_BALANCE_TRACE_ROWS) {
        ++g_balance_trace.count;
    }
    ++g_balance_trace.sequence;
}

#if LMPC_SHADOW_BUILD
static uint64_t shadow_total_us;

void WheelLegTrace_RunShadow(const WheelLegDebug *state) {
    static uint32_t mode_previous = UINT32_MAX;
    static uint32_t origin_valid;
    static float origin;

    LmpcShadowDebug d = g_lmpc_shadow;
    float x[6] = {0.0f};
    float ref[6] = {0.0f};
    float u[2] = {0.0f};
    const float zero[2] = {0.0f, 0.0f};
    const float limits[2] = {0.030f, 0.020f};
    float length = 0.07f;

    d.period_ms = state->period_ms;
    d.input_valid = 0U;
    d.solve_status = 0U;
    d.solve_us = 0U;
    d.iterations = 0U;
    d.candidate_nm[0] = 0.0f;
    d.candidate_nm[1] = 0.0f;

    if (d.input_mode != mode_previous) {
        Lmpc_Reset();
        origin_valid = 0U;
        mode_previous = d.input_mode;
    }

    int valid_case = 1;
    if (d.input_mode == 0U) {
        if (!state->state_valid[0] || !state->state_valid[1] || !state->lqr_valid[0] ||
            !state->lqr_valid[1]) {
            valid_case = 0;
        } else {
            for (unsigned i = 0U; i < 6U; ++i) {
                x[i] = 0.5f * (state->state[0][i] + state->state[1][i]);
            }
            length = 0.5f * (state->leg[0].length + state->leg[1].length);
            if (!origin_valid) {
                origin = x[2];
                origin_valid = 1U;
            }
            ref[2] = origin;
        }
    } else if (d.input_mode == 1U) {
        const float test[6] = {0.004f, 0.03f, 0.02f, 0.03f, 0.008f, 0.03f};
        for (unsigned i = 0U; i < 6U; ++i) {
            x[i] = test[i];
        }
    } else if (d.input_mode == 2U) {
        const float test[6] = {0.3f, 2.0f, 2.0f, 2.0f, 0.3f, 2.0f};
        for (unsigned i = 0U; i < 6U; ++i) {
            x[i] = test[i];
        }
    } else {
        valid_case = 0;
    }

    if (!valid_case) {
        ++d.skipped;
        origin_valid = 0U;
        Lmpc_Reset();
    } else {
        d.input_valid = 1U;
        if (d.cold_start) {
            Lmpc_Reset();
        }
        Lmpc_Applied(zero);
#ifndef LMPC_HOST_TEST
        (void)Lmpc_Solve(length, x, ref, limits, u, lmpc_cycle_clock,
                         (SystemCoreClock / 1000U) * 100U);
        d.solve_us =
            SystemCoreClock ? (uint32_t)((uint64_t)g_lmpc.cycles * 1000000U / SystemCoreClock) : 0U;
#else
        (void)Lmpc_Solve(length, x, ref, limits, u, NULL, 0U);
#endif
        ++d.attempts;
        d.solve_status = g_lmpc.status;
        d.iterations = g_lmpc.iterations;
        d.candidate_nm[0] = u[0];
        d.candidate_nm[1] = u[1];
        if (d.solve_us > d.max_solve_us) {
            d.max_solve_us = d.solve_us;
        }
        shadow_total_us += d.solve_us;
        d.mean_solve_us = (uint32_t)(shadow_total_us / d.attempts);
    }

    d.length_m = length;
    if (!MotorCommand_SendOutputs(NULL, 0U) && MOTOR_COMMAND_TX_ENABLED) {
        ++d.zero_failures;
    }

    g_lmpc_shadow.input_valid = d.input_valid;
    g_lmpc_shadow.solve_status = d.solve_status;
    g_lmpc_shadow.attempts = d.attempts;
    g_lmpc_shadow.skipped = d.skipped;
    g_lmpc_shadow.iterations = d.iterations;
    g_lmpc_shadow.solve_us = d.solve_us;
    g_lmpc_shadow.max_solve_us = d.max_solve_us;
    g_lmpc_shadow.mean_solve_us = d.mean_solve_us;
    g_lmpc_shadow.period_ms = d.period_ms;
    g_lmpc_shadow.zero_frames = d.zero_frames;
    g_lmpc_shadow.zero_failures = d.zero_failures;
    g_lmpc_shadow.length_m = d.length_m;
    for (unsigned i = 0U; i < 6U; ++i) {
        g_lmpc_shadow.state[i] = x[i];
        g_lmpc_shadow.reference[i] = ref[i];
    }
    for (unsigned i = 0U; i < 2U; ++i) {
        g_lmpc_shadow.candidate_nm[i] = d.candidate_nm[i];
    }
}
#endif
