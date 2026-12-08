#include "lmpc_control.h"
#include "lmpc.h"
#include "lqr_k.h"
#include <math.h>

#define PROBE_PERIOD_MS 20U
#define RECOVERY_SUCCESSES 10U
#define RETURN_BLEND_S .100f

volatile LmpcControlDebug g_lmpc_control;
/* Watch/debug mirrors are observational; only this private state selects
   the output owner and remembered accepted command. */
static unsigned mode, good, probe_elapsed;
static float blend, previous[2];
static float parking_damping;
int LmpcControl_SetParkingDamping(float torque_nm) {
    if (!isfinite(torque_nm) || fabsf(torque_nm) > .00150001f) {
        parking_damping = 0;
        return 0;
    }
    parking_damping = torque_nm;
    return 1;
}
static float bounded(float value, float low, float high) {
    return fminf(high, fmaxf(low, value));
}
static void publish_mode(void) {
    g_lmpc_control.mode = mode;
    g_lmpc_control.consecutive_good = good;
    g_lmpc_control.blend = blend;
}
void LmpcControl_Reset(void) {
    mode = LMPC_CONTROL_OFF;
    good = probe_elapsed = 0;
    blend = 0;
    previous[0] = previous[1] = 0;
    parking_damping = 0;
    g_lmpc_control.previous_nm[0] = g_lmpc_control.previous_nm[1] = 0;
    g_lmpc_control.selected_nm[0] = g_lmpc_control.selected_nm[1] = 0;
    publish_mode();
}
void LmpcControl_Applied(const float requested[2]) {
    if (!requested || !isfinite(requested[0]) || !isfinite(requested[1]))
        return;
    if (mode == LMPC_CONTROL_OFF)
        return;
    for (unsigned i = 0; i < 2; ++i) {
        previous[i] = bounded(requested[i], -lmpc_limit[i], lmpc_limit[i]);
        g_lmpc_control.previous_nm[i] = previous[i];
    }
    Lmpc_Applied(previous);
}
static void enter_backup(void) {
    if (mode != LMPC_CONTROL_LQR)
        ++g_lmpc_control.fallback_events;
    mode = LMPC_CONTROL_LQR;
    good = probe_elapsed = 0;
    blend = 0;
}
static int invalid(float output[2]) {
    output[0] = output[1] = 0;
    g_lmpc.status = 2;
    g_lmpc_control.last_solver_status = 2;
    LmpcControl_Reset();
    return 0;
}
int LmpcControl_UpdateWithWheelWindow(float length, const float state[6], const float reference[6],
                                      const float limits[2], float startup_blend,
                                      uint32_t period_ms, float wheel_bias_nm,
                                      const float wheel_window_nm[2], float output[2],
                                      uint32_t (*clock)(void), uint32_t budget) {
    if (!output)
        return 0;
    output[0] = output[1] = 0;
    if (!state || !reference || !limits || !isfinite(length) || length < LQR_LEG_MIN_M ||
        length > LQR_LEG_MAX_M || !isfinite(startup_blend) || startup_blend < 0 ||
        startup_blend > 1 || !isfinite(wheel_bias_nm) ||
        fabsf(wheel_bias_nm) > LMPC_WHEEL_BIAS_MAX_NM + 1e-7f || !period_ms || period_ms > 10U ||
        (clock && !budget))
        return invalid(output);
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(state[i]) || !isfinite(reference[i]))
            return invalid(output);
    for (unsigned i = 0; i < 2; ++i)
        if (!isfinite(limits[i]) || limits[i] < 0 || limits[i] > lmpc_limit[i] + 1e-7f)
            return invalid(output);
    if (wheel_window_nm && (!isfinite(wheel_window_nm[0]) || !isfinite(wheel_window_nm[1]) ||
                            wheel_window_nm[0] < -limits[0] || wheel_window_nm[0] > 0.0f ||
                            wheel_window_nm[1] < 0.0f || wheel_window_nm[1] > limits[0]))
        return invalid(output);
    const float wheel_low = wheel_window_nm ? wheel_window_nm[0] : -limits[0];
    const float wheel_high = wheel_window_nm ? wheel_window_nm[1] : limits[0];
    if (mode == LMPC_CONTROL_OFF) {
        Lmpc_Reset();
        mode = LMPC_CONTROL_MPC;
        blend = 1;
    }
    float primary[2] = {0}, backup[2] = {0}, candidate[2] = {0};
    unsigned attempted = 1;
    if (mode == LMPC_CONTROL_LQR) {
        probe_elapsed += period_ms;
        if (probe_elapsed < PROBE_PERIOD_MS) {
            attempted = 0;
            ++g_lmpc_control.skipped_probes;
        } else {
            probe_elapsed = 0;
            ++g_lmpc_control.probe_attempts;
            /* More than one prediction sample passed under LQR; do not
               shift an old MPC plan by just one sample for this probe. */
            Lmpc_Reset();
        }
    }
    if (attempted) {
        Lmpc_Applied(previous);
        int solved = Lmpc_SolveWithWheelWindow(length, state, reference, limits, wheel_bias_nm,
                                               wheel_window_nm, primary, clock, budget);
        g_lmpc_control.last_solver_status = g_lmpc.status;
        if (!solved) {
            ++g_lmpc_control.solver_rejections;
            /* Only numerical nonconvergence/time limit may use the backup.
               Invalid state/model/arithmetic still cannot request torque. */
            if (g_lmpc.status != 3U && g_lmpc.status != 4U)
                return invalid(output);
            enter_backup();
        } else {
            if (!isfinite(primary[0]) || !isfinite(primary[1]))
                return invalid(output);
            if (mode == LMPC_CONTROL_LQR) {
                ++good;
                if (good >= RECOVERY_SUCCESSES) {
                    mode = LMPC_CONTROL_BLEND;
                    blend = 0;
                }
            } else if (mode == LMPC_CONTROL_BLEND) {
                blend = fminf(1.0f, blend + period_ms * .001f / RETURN_BLEND_S);
                if (blend >= 1.0f) {
                    mode = LMPC_CONTROL_MPC;
                    ++g_lmpc_control.recoveries;
                }
            }
        }
    }
    if (mode != LMPC_CONTROL_MPC) {
        const float *gain = lmpc_reference_gain[LmpcTable_Nearest(length)];
        for (unsigned i = 0; i < 6; ++i) {
            const float error = state[i] - reference[i];
            backup[0] -= gain[2 * i] * error;
            backup[1] -= gain[2 * i + 1] * error;
        }
        /* Match the optimizer's wheel target before output cap and slew. */
        backup[0] += wheel_bias_nm;
        if (!isfinite(backup[0]) || !isfinite(backup[1]))
            return invalid(output);
    }
    for (unsigned i = 0; i < 2; ++i) {
        if (mode == LMPC_CONTROL_MPC)
            candidate[i] = primary[i];
        else if (mode == LMPC_CONTROL_BLEND)
            candidate[i] = (1 - blend) * backup[i] + blend * primary[i];
        else
            candidate[i] = backup[i];
        if (i == 0U)
            candidate[i] += parking_damping;
        if (!isfinite(candidate[i]))
            return invalid(output);
        /* New hard limits win over an old command. All controller changes
           otherwise obey the existing 0.003/0.002 Nm-per-sample slew. */
        const float min_input = i == 0U ? wheel_low : -limits[i];
        const float max_input = i == 0U ? wheel_high : limits[i];
        float anchor = bounded(previous[i], min_input, max_input);
        float low = fmaxf(min_input, anchor - lmpc_step[i]);
        float high = fminf(max_input, anchor + lmpc_step[i]);
        output[i] = bounded(candidate[i], low, high);
        g_lmpc_control.selected_nm[i] = output[i];
    }
    publish_mode();
    return 1;
}
int LmpcControl_UpdateWithWheelBias(float length, const float state[6], const float reference[6],
                                    const float limits[2], float startup_blend, uint32_t period_ms,
                                    float wheel_bias_nm, float output[2], uint32_t (*clock)(void),
                                    uint32_t budget) {
    return LmpcControl_UpdateWithWheelWindow(length, state, reference, limits, startup_blend,
                                             period_ms, wheel_bias_nm, 0, output, clock, budget);
}
int LmpcControl_Update(float length, const float state[6], const float reference[6],
                       const float limits[2], float startup_blend, uint32_t period_ms,
                       float output[2], uint32_t (*clock)(void), uint32_t budget) {
    return LmpcControl_UpdateWithWheelBias(length, state, reference, limits, startup_blend,
                                           period_ms, 0.0f, output, clock, budget);
}
