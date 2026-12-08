#ifndef LMPC_SHADOW_H
#define LMPC_SHADOW_H
#include <stdint.h>
#ifndef LMPC_SHADOW_BUILD
#define LMPC_SHADOW_BUILD 0
#endif
typedef struct {
    uint32_t input_mode, cold_start; /* 0 live, 1 small fixed test, 2 saturated test. */
    uint32_t input_valid, solve_status, attempts, skipped, iterations;
    uint32_t solve_us, max_solve_us, mean_solve_us, cycle_us, max_cycle_us, overruns;
    uint32_t period_ms, zero_frames, zero_failures;
    float length_m, state[6], reference[6], candidate_nm[2];
} LmpcShadowDebug;
extern volatile LmpcShadowDebug g_lmpc_shadow;
#endif
