/* SBUS CH5 arming interlock, CPU thermal trip, CAN fault hook, and fault latching. */
#include "wheel_leg_internal.h"
#include "cpu_temperature.h"
#include "lmpc.h"
#include "lmpc_shadow.h"
#include "lqr_k.h"
#include "sbus_receiver.h"
#include <stdlib.h>

volatile RobotControlDebug g_robot_control = {
#if ROBOT_LEG_PD_TEST_SIDE >= 0
    .feedback_only = 0U,
#else
    .feedback_only = ROBOT_DEFAULT_FEEDBACK_ONLY,
#endif
    .startup_enable = ROBOT_DEFAULT_STARTUP_ENABLE,
    .remote_enable = ROBOT_DEFAULT_REMOTE_ENABLE,
    .remote_on_raw = ROBOT_REMOTE_DEFAULT_ON_RAW,
    .remote_center_raw = ROBOT_REMOTE_DEFAULT_CENTER_RAW,
    .remote_off_raw = ROBOT_REMOTE_DEFAULT_OFF_RAW,
    .remote_tolerance_raw = ROBOT_REMOTE_DEFAULT_TOLERANCE_RAW,
};

static volatile uint32_t can_transport_fault_pending;

void WheelLeg_NotifyCanTransportFault(void) {
    can_transport_fault_pending = 1U;
}

uint32_t WheelLeg_CanCommunicationStopped(void) {
    return !can_transport_fault_pending && !g_robot_control.enable && !g_dual_hold.enable &&
           !g_balance.enable && !g_wheel_test.enable && !g_wheel_test.zero_request;
}

void WheelLegSafety_HandlePendingTransportFault(void) {
    if (can_transport_fault_pending) {
        can_transport_fault_pending = 0U;
        WheelLegSafety_Stop(4U);
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
    }
}

void WheelLegSafety_Stop(uint32_t status) {
    WheelLegBalance_ClearReference();
    g_robot_control.enable = 0U;
    g_robot_control.status = status;
    g_dual_hold.enable = 0U;
    g_balance.enable = 0U;

    g_wheel_leg_rt.control_active = 0U;
    g_wheel_leg_rt.startup_phase = ROBOT_STARTUP_OFF;
    g_wheel_leg_rt.startup_elapsed_s = 0.0f;
    g_wheel_leg_rt.startup_blend = 0.0f;
    g_wheel_leg_rt.startup_settle_s = 0.0f;
    g_wheel_leg_rt.startup_wheel_quiet_ms = 0U;
    g_robot_control.startup_wheel_quiet_ms = 0U;

    g_wheel_leg_rt.startup_rollback_ms = 0U;
    g_wheel_leg_rt.startup_lqr_wheel_quiet_ms = 0U;
    g_wheel_leg_rt.startup_parking_blend = 0.0f;
    g_wheel_leg_rt.startup_servo_blend = 0.0f;
    g_wheel_leg_rt.startup_lqr_ramp_s = 0.0f;
    g_wheel_leg_rt.startup_parking = 0U;
    g_wheel_leg_rt.startup_lqr_ready = 0U;
    g_wheel_leg_rt.startup_handover_retreat = 0U;
    g_wheel_leg_rt.parking_recovery_active = 0U;
    g_wheel_leg_rt.parking_saturation_ms = 0U;
    g_wheel_leg_rt.startup_applied_nm[0] = 0.0f;
    g_wheel_leg_rt.startup_applied_nm[1] = 0.0f;

    g_robot_control.startup_phase = ROBOT_STARTUP_OFF;
    g_robot_control.startup_elapsed_s = 0.0f;
    g_robot_control.startup_settle_s = 0.0f;
    g_robot_control.startup_blend = 0.0f;
    g_robot_control.startup_ready_mask = 0U;
    g_balance.startup_wheel_damping_torque_nm = 0.0f;

    g_wheel_leg_rt.remote_armed = 0U;
    g_wheel_leg_rt.remote_off_seen = 0U;
    g_robot_control.remote_rearm_ready = 0U;
    if (g_robot_control.remote_enable == 1U && g_robot_control.remote_switch_on) {
        g_robot_control.remote_status = 3U;
    }
}

static uint32_t thermal_manual_off(void) {
    SbusState remote;
    uint32_t tolerance = g_robot_control.remote_tolerance_raw;
    if (g_robot_control.remote_enable != 1U || tolerance == 0U || tolerance > 100U ||
        g_robot_control.remote_center_raw > 2047U || g_robot_control.remote_off_raw > 2047U ||
        !SBUS_GetState(&remote)) {
        return 0U;
    }
    uint32_t raw = remote.frame.channel[ROBOT_REMOTE_CHANNEL_INDEX];
    return raw <= 2047U &&
           (abs((int32_t)raw - (int32_t)g_robot_control.remote_center_raw) <= (int32_t)tolerance ||
            abs((int32_t)raw - (int32_t)g_robot_control.remote_off_raw) <= (int32_t)tolerance);
}

uint32_t WheelLegSafety_ThermalStop(const WheelLegDebug *state) {
    static uint32_t previous_fault;
    CpuTemperature_Tick(state->tick_ms, thermal_manual_off());
    if (CpuTemperature_OutputAllowed()) {
        previous_fault = 0U;
        return 0U;
    }

    uint32_t fault = g_cpu_temperature.status;
    WheelLegSafety_Stop(fault >= CPU_TEMP_OVERTEMP ? 2U : 0U);
    g_wheel_test.enable = 0U;
    g_wheel_test.zero_request = 0U;

    WheelLegBalance_Update(state, 0U);
    (void)WheelLegVmc_Update(state, 0U);
    (void)WheelLegBalance_RunWheelTest(state);

    WheelLegBalance_ClearWheelOutput();
    WheelLegVmc_ClearJointOutput();
    g_balance.enable = 0U;
    g_balance.status = 0U;
    g_balance.torque_nm[0] = 0.0f;
    g_balance.torque_nm[1] = 0.0f;
    g_dual_hold.enable = 0U;
    g_dual_hold.status = 0U;
    for (unsigned i = 0U; i < 8U; ++i) {
        g_dual_hold.voltage_mv[i] = 0;
    }
    Lmpc_Reset();
    (void)MotorCommand_SendOutputs(NULL, 0U);

    if (fault >= CPU_TEMP_OVERTEMP && fault != previous_fault) {
        ++g_robot_control.last_fault.count;
        g_robot_control.last_fault.tick_ms = state->tick_ms;
        g_robot_control.last_fault.reason =
            (fault == CPU_TEMP_OVERTEMP) ? ROBOT_FAULT_CPU_OVERTEMP : ROBOT_FAULT_CPU_TEMP_SENSOR;
    }
    previous_fault = fault;

#if LMPC_SHADOW_BUILD
    g_robot_control.feedback_only = 1U;
    g_lmpc_shadow.solve_us = 0U;
    g_lmpc_shadow.iterations = 0U;
    g_lmpc_shadow.solve_status = 0U;
    g_lmpc_shadow.candidate_nm[0] = 0.0f;
    g_lmpc_shadow.candidate_nm[1] = 0.0f;
    ++g_lmpc_shadow.skipped;
#endif
    return 1U;
}

void WheelLegSafety_UpdateRemote(void) {
    SbusState remote;
    uint32_t mode = g_robot_control.remote_enable;
    uint32_t on = g_robot_control.remote_on_raw;
    uint32_t center = g_robot_control.remote_center_raw;
    uint32_t off = g_robot_control.remote_off_raw;
    uint32_t tolerance = g_robot_control.remote_tolerance_raw;

    g_robot_control.remote_link_ok = 0U;
    g_robot_control.remote_switch_on = 0U;
    g_robot_control.remote_ch5_percent = 0.0f;

    if (mode == 0U) {
        g_wheel_leg_rt.remote_armed = 0U;
        g_wheel_leg_rt.remote_off_seen = 0U;
        g_robot_control.remote_rearm_ready = 0U;
        g_robot_control.remote_status = 0U;
        return;
    }

    int32_t on_span = (on <= 2047U && center <= 2047U) ? ((int32_t)on - (int32_t)center) : 0;
    int32_t off_span = (off <= 2047U && center <= 2047U) ? ((int32_t)off - (int32_t)center) : 0;
    if (mode > 1U || on > 2047U || center > 2047U || off > 2047U || tolerance == 0U ||
        tolerance > 100U || on_span * off_span >= 0 || abs(on_span) <= (int32_t)(2U * tolerance) ||
        abs(off_span) <= (int32_t)(2U * tolerance)) {
        WheelLegSafety_Stop(3U);
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        g_robot_control.remote_status = 5U;
        return;
    }

    uint32_t valid = SBUS_GetState(&remote);
    uint32_t raw = remote.frame.channel[ROBOT_REMOTE_CHANNEL_INDEX];
    g_robot_control.remote_ch5_raw = raw;
    if (!valid || raw > 2047U) {
        WheelLegSafety_Stop(0U);
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        g_robot_control.remote_status = 1U;
        return;
    }

    g_robot_control.remote_link_ok = 1U;
    int32_t delta = (int32_t)raw - (int32_t)center;
    float percent = (delta * on_span >= 0) ? (100.0f * (float)delta / (float)on_span)
                                           : (-100.0f * (float)delta / (float)off_span);
    g_robot_control.remote_ch5_percent = clamp_symmetric(percent, 100.0f);

    uint32_t upper = abs((int32_t)raw - (int32_t)on) <= (int32_t)tolerance;
    uint32_t off_detent =
        abs(delta) <= (int32_t)tolerance || abs((int32_t)raw - (int32_t)off) <= (int32_t)tolerance;
    if (!upper) {
        uint32_t off_ready = g_wheel_leg_rt.remote_off_seen || off_detent;
        WheelLegSafety_Stop(0U);
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        g_wheel_leg_rt.remote_off_seen = off_ready;
        g_robot_control.remote_rearm_ready = off_ready;
        g_robot_control.remote_status = 2U;
        return;
    }

    g_robot_control.remote_switch_on = 1U;
    if (g_wheel_leg_rt.remote_armed && !g_robot_control.enable) {
        WheelLegSafety_Stop(g_robot_control.status);
    }
    if (!g_wheel_leg_rt.remote_armed && g_wheel_leg_rt.remote_off_seen) {
        g_wheel_leg_rt.remote_armed = 1U;
        g_wheel_leg_rt.remote_off_seen = 0U;
        g_robot_control.remote_rearm_ready = 0U;
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        g_robot_control.enable = 1U;
    } else if (!g_wheel_leg_rt.remote_armed) {
        WheelLegSafety_Stop(g_robot_control.status);
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
        g_robot_control.remote_status = 3U;
        return;
    }
    g_robot_control.remote_status = 4U;
}

uint32_t WheelLegSafety_Prepare(const WheelLegDebug *state) {
    uint32_t enable = g_robot_control.enable;
    if (g_wheel_test.enable || g_wheel_test.zero_request) {
        if (enable || g_wheel_leg_rt.control_active) {
            WheelLegSafety_Stop(6U);
        }
        return 0U;
    }
    if (enable > 1U) {
        WheelLegSafety_Stop(3U);
        return 0U;
    }
    if (!enable) {
        if (g_wheel_leg_rt.control_active) {
            WheelLegSafety_Stop(0U);
        }
        return 0U;
    }
    if (g_wheel_leg_rt.control_active && (!g_dual_hold.enable || !g_balance.enable)) {
        WheelLegSafety_Stop(0U);
        return 0U;
    }

    g_dual_hold.enable = 1U;
    g_balance.enable = 1U;
    if (!g_wheel_leg_rt.control_active) {
        g_lmpc_motion_arm = (LmpcMotionArmDebug){0};
    }
    WheelLegStandup_UpdatePhase(state);
    g_wheel_leg_rt.control_active = 1U;
    return 1U;
}

void WheelLegSafety_RecordFault(const WheelLegDebug *state, uint32_t status) {
    RobotControlFaultReason reason = ROBOT_FAULT_STATE;
    if (status == 3U) {
        reason = ROBOT_FAULT_PARAMETERS;
    } else if (status == 4U) {
        reason = ROBOT_FAULT_TX;
    } else if (status == 5U) {
        reason = ROBOT_FAULT_TX_DISABLED;
    } else if (state->status == WHEEL_LEG_BAD_TIMING) {
        reason = ROBOT_FAULT_TIMING;
    } else if (state->leg_valid[0] && state->leg_valid[1] &&
               (state->leg[0].length < LQR_LEG_MIN_M || state->leg[0].length > LQR_LEG_MAX_M ||
                state->leg[1].length < LQR_LEG_MIN_M || state->leg[1].length > LQR_LEG_MAX_M)) {
        reason = ROBOT_FAULT_LENGTH_RANGE;
    } else if (state->feedback_detail != WHEEL_LEG_FEEDBACK_OK) {
        reason = ROBOT_FAULT_FEEDBACK;
    } else if (!state->leg_valid[0] || !state->leg_valid[1]) {
        reason = ROBOT_FAULT_GEOMETRY;
    } else if (g_balance.status == 4U) {
        reason = ROBOT_FAULT_MODEL_REGION;
    } else if (g_lmpc.status >= 2U) {
        reason = ROBOT_FAULT_LMPC;
    }

    ++g_robot_control.last_fault.count;
    g_robot_control.last_fault.tick_ms = state->tick_ms;
    g_robot_control.last_fault.reason = reason;
    g_robot_control.last_fault.dual_status = g_dual_hold.status;
    g_robot_control.last_fault.balance_status = g_balance.status;
    g_robot_control.last_fault.feedback_detail = state->feedback_detail;
    g_robot_control.last_fault.motor_id = state->feedback_motor_id;
    g_robot_control.last_fault.feedback_ms = state->feedback_ms;
    g_robot_control.last_fault.period_ms = state->period_ms;
    for (unsigned side = 0U; side < 2U; ++side) {
        g_robot_control.last_fault.leg_length_m[side] = state->leg[side].length;
        g_robot_control.last_fault.leg_valid[side] = state->leg_valid[side];
    }
}

void WheelLegSafety_Finish(uint32_t requested, const WheelLegDebug *state) {
    if (!requested) {
        return;
    }
    if (g_dual_hold.enable && g_balance.enable && g_dual_hold.status == 1U &&
        g_balance.status == 1U) {
        g_robot_control.status = 1U;
    } else {
        uint32_t status = g_dual_hold.status;
        WheelLegSafety_RecordFault(state, status);
        WheelLegSafety_Stop((status >= 2U && status <= 5U) ? status : 2U);
    }
}
