/* Top-level FreeRTOS vehicle control task orchestrating observer, safety, standup, LMPC, and VMC.
 */
#include "wheel_leg_internal.h"
#include "lmpc.h"
#include "lmpc_control.h"
#include "lmpc_shadow.h"
#include "robot_telemetry_service.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

volatile WheelLegDebug g_wheel_leg;
volatile float g_wheel_leg_reference[2][6];
WheelLegRuntime g_wheel_leg_rt;

#if LMPC_FAST_CONTROL && !defined(LMPC_HOST_TEST)
volatile uint32_t g_lmpc_fast_max_cycle_us;
volatile uint32_t g_lmpc_fast_overruns;
static TaskHandle_t wheel_leg_task_handle;
#endif

void WheelLeg_Update(void) {
#if LMPC_FAST_CONTROL && !defined(LMPC_HOST_TEST)
    g_wheel_leg_rt.fast_cycle_start = lmpc_cycle_clock();
#endif
#if LMPC_SHADOW_BUILD && !defined(LMPC_HOST_TEST)
    uint32_t shadow_cycle_start = lmpc_cycle_clock();
#endif

    WheelLegSafety_HandlePendingTransportFault();
    MotorCommand_BeginCycle();

    WheelLegDebug out = {0};
    WheelLegObserver_Acquire(&out);

    if (WheelLegSafety_ThermalStop(&out)) {
        g_wheel_leg = out;
        RobotTelemetry_Capture(&out);
        return;
    }

    WheelLegObserver_Preview(&out);

#if LMPC_SHADOW_BUILD
    WheelLegSafety_Stop(0U);
    g_robot_control.feedback_only = 1U;
    g_wheel_test.enable = 0U;
    g_wheel_test.zero_request = 0U;
    g_balance.enable = 0U;
    g_balance.status = 0U;
    g_balance.torque_nm[0] = 0.0f;
    g_balance.torque_nm[1] = 0.0f;
    g_dual_hold.enable = 0U;
    g_dual_hold.status = 0U;
    for (unsigned i = 0U; i < 8U; ++i) {
        g_dual_hold.voltage_mv[i] = 0;
    }
    WheelLegBalance_ClearWheelOutput();
    WheelLegVmc_ClearJointOutput();
    WheelLegTrace_RunShadow(&out);
    g_wheel_leg = out;
    RobotTelemetry_Capture(&out);
#ifndef LMPC_HOST_TEST
    uint32_t us = SystemCoreClock ? (uint32_t)((uint64_t)(lmpc_cycle_clock() - shadow_cycle_start) *
                                               1000000U / SystemCoreClock)
                                  : 0U;
    g_lmpc_shadow.cycle_us = us;
    if (us > g_lmpc_shadow.max_cycle_us) {
        g_lmpc_shadow.max_cycle_us = us;
    }
    if (us > 5000U) {
        ++g_lmpc_shadow.overruns;
    }
#endif
    return;
#endif

#if ROBOT_LEG_PD_TEST_SIDE >= 0
    g_robot_control.remote_enable = 1U;
#endif
    WheelLegSafety_UpdateRemote();
    if (g_robot_control.feedback_only) {
        WheelLegSafety_Stop(0U);
        g_wheel_test.enable = 0U;
        g_wheel_test.zero_request = 0U;
    }

#if ROBOT_LEG_PD_TEST_SIDE >= 0
    WheelLegVmc_RunLegPdTest(&out);
    g_wheel_leg = out;
    RobotTelemetry_Capture(&out);
    return;
#endif

    uint32_t robot_requested = WheelLegSafety_Prepare(&out);
    const unsigned motion_was_armed = g_lmpc_motion.armed;
    WheelLegStandup_UpdateMotion(&out);

    if (WheelLegBalance_RunWheelTest(&out)) {
        WheelLegBalance_Update(&out, 0U);
    } else {
        WheelLegBalance_Update(&out, g_dual_hold.enable);
        (void)WheelLegVmc_Update(&out, 0U);
    }

    uint32_t trace_phase = g_robot_control.startup_phase;
    WheelLegSafety_Finish(robot_requested, &out);

    if (g_robot_control.status == 1U && g_lmpc_motion.armed && !motion_was_armed) {
        g_lmpc_motion_arm.tick_ms = out.tick_ms;
        g_lmpc_motion_arm.quiet_ms = g_lmpc_motion.neutral_ms;
        g_lmpc_motion_arm.wheel_rim_m_s[0] =
            (float)WHEEL_LEFT_DIRECTION * out.wheel_speed_rad_s[0] * WHEEL_RADIUS_M;
        g_lmpc_motion_arm.wheel_rim_m_s[1] =
            (float)WHEEL_RIGHT_DIRECTION * out.wheel_speed_rad_s[1] * WHEEL_RADIUS_M;
        g_lmpc_motion_arm.valid = 1U;
    }

    if (g_robot_control.status == 1U && g_balance.status == 1U) {
        float actual[2] = {g_wheel_output.applied_torque_nm, g_balance.torque_nm[1]};
        g_wheel_leg_rt.startup_applied_nm[0] = actual[0];
        g_wheel_leg_rt.startup_applied_nm[1] = actual[1];
        if (!robot_standup_active()) {
            LmpcControl_Applied(actual);
        }
        if (robot_standup_active() || g_wheel_output.saturated || g_joint_output.saturated) {
            Lmpc_Reset();
        }
    } else {
        Lmpc_Reset();
    }

    WheelLegTrace_CaptureStartup(&out, robot_requested, trace_phase);
    WheelLegTrace_CaptureBalance(&out);
    g_wheel_leg = out;
    RobotTelemetry_Capture(&out);
}

void WheelLeg_NotifyGroupCycle(void) {
#if LMPC_FAST_CONTROL && !defined(LMPC_HOST_TEST)
    if (wheel_leg_task_handle != NULL) {
        xTaskNotifyGive(wheel_leg_task_handle);
    }
#endif
}

static void WheelLeg_Task(void *argument) {
#if LMPC_FAST_CONTROL && !defined(LMPC_HOST_TEST)
    wheel_leg_task_handle = xTaskGetCurrentTaskHandle();
    MotorFoc_EnableControlPhaseSync();
#else
    TickType_t last = xTaskGetTickCount();
#endif
    (void)argument;

    for (;;) {
#if LMPC_FAST_CONTROL && !defined(LMPC_HOST_TEST)
        const TickType_t cycle_start = xTaskGetTickCount();
#endif
        WheelLeg_Update();
        MotorCommand_EndCycle();
        g_wheel_leg.stack_free_min_bytes =
            (uint32_t)uxTaskGetStackHighWaterMark(NULL) * (uint32_t)sizeof(StackType_t);

#if LMPC_FAST_CONTROL && !defined(LMPC_HOST_TEST)
        const uint32_t cycles = lmpc_cycle_clock() - g_wheel_leg_rt.fast_cycle_start;
        const uint32_t us = (uint32_t)((uint64_t)cycles * 1000000U / SystemCoreClock);
        if (us > g_lmpc_fast_max_cycle_us) {
            g_lmpc_fast_max_cycle_us = us;
        }
        if (us >= CONTROL_PERIOD_MS * 1000U) {
            ++g_lmpc_fast_overruns;
        }

        const TickType_t limit = pdMS_TO_TICKS(CONTROL_PERIOD_MS + 1U);
        for (;;) {
            const TickType_t elapsed = xTaskGetTickCount() - cycle_start;
            (void)ulTaskNotifyTake(pdTRUE, elapsed < limit ? (limit - elapsed) : 0U);
            if (HAL_GetTick() != g_wheel_leg.tick_ms || elapsed >= limit) {
                break;
            }
        }
#else
        TickType_t now = xTaskGetTickCount();
        if ((TickType_t)(now - last) > pdMS_TO_TICKS(CONTROL_PERIOD_MS)) {
            last = now;
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
#endif
    }
}

void WheelLeg_Task_Create(void) {
    const uint16_t stack_words = LMPC_FAST_CONTROL ? 1536U : 1024U;
    if (xTaskCreate(WheelLeg_Task, "wheel_leg", stack_words, NULL, 4U, NULL) != pdPASS) {
        Error_Handler();
    }
}
