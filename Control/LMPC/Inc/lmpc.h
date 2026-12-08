#ifndef LMPC_H
#define LMPC_H
#include <stdint.h>
#include "lmpc_tables.h"
#define LMPC_WHEEL_BIAS_MAX_NM 0.032f
/* One shared sagittal controller. Static workspace: not reentrant. */
typedef struct {
    uint32_t status, iterations, table_index, cycles, max_cycles, solves, failures;
    float primal_residual, dual_residual, output_nm[2];
    uint32_t rho_mode, budget_cycles, polished;
    float rho_used, input_length_m, input_state[6], input_reference[6], input_limits_nm[2];
    uint32_t polish_reject_reason, polish_refinements;
    float input_wheel_bias_nm, input_wheel_window_nm[2];
} LmpcDebug;
/* status: 0 reset, 1 converged, 2 invalid, 3 iteration limit, 4 time limit. */
extern volatile LmpcDebug g_lmpc;
void Lmpc_Reset(void);
void Lmpc_Applied(const float actual_nm[2]);
int Lmpc_Solve(float length, const float state[6], const float reference[6],
               const float limits_nm[2], float output[2], uint32_t (*cycle_clock)(void),
               uint32_t cycle_budget);
/* Shift the optimizer's wheel target across the horizon, under the same
 * per-input bounds and slew constraints. Zero uses the standard target. */
int Lmpc_SolveWithWheelBias(float length, const float state[6], const float reference[6],
                            const float limits_nm[2], float wheel_bias_nm, float output[2],
                            uint32_t (*cycle_clock)(void), uint32_t cycle_budget);
/* Signed [low, high] wheel bounds must contain zero and stay within limits_nm[0].
 * A null window retains the symmetric wheel limits. */
int Lmpc_SolveWithWheelWindow(float length, const float state[6], const float reference[6],
                              const float limits_nm[2], float wheel_bias_nm,
                              const float wheel_window_nm[2], float output[2],
                              uint32_t (*cycle_clock)(void), uint32_t cycle_budget);
#ifdef LMPC_HOST_TEST
/* Independent host verification of the complete QP plan and KKT duals. */
void Lmpc_Host_GetPlan(float plan[LMPC_VARS], float multipliers[LMPC_CONSTRAINTS]);
#endif
#endif
