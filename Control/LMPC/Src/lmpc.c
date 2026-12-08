#include "lmpc.h"
#include "lmpc_tables.h"
#include <math.h>
#include <string.h>

/* The four-way matrix product requires complete groups of four variables. */
#if LMPC_VARS < 4 || (LMPC_VARS % 4) != 0 || LMPC_CONSTRAINTS != 2 * LMPC_VARS
#error Unsupported condensed QP dimensions
#endif

#if defined(LMPC_HOST_TEST) && defined(LMPC_HOST_ITERATION_LIMIT)
#define ITERATIONS LMPC_HOST_ITERATION_LIMIT
#else
#define ITERATIONS 160U
#endif
#define PRIMAL_TOL .001f
#define DUAL_TOL .04f
volatile LmpcDebug g_lmpc;
static float v[LMPC_VARS], z[LMPC_CONSTRAINTS], y[LMPC_CONSTRAINTS], rhs[LMPC_VARS],
    work[LMPC_VARS], grad[LMPC_VARS];
static float lo[LMPC_CONSTRAINTS], hi[LMPC_CONSTRAINTS], cv[LMPC_CONSTRAINTS],
    change[LMPC_CONSTRAINTS], previous[2];
static unsigned ready, last_table, last_rho_mode;
/* One factor in DTCM: avoid repeated flash reads in the O(n^2) loop. */
static float hot_factor[LMPC_VARS][LMPC_VARS];
/* Refinement repeatedly reads H; cache it in DTCM with the inverse. */
static float hot_h[LMPC_VARS][LMPC_VARS];
/* Active amplitude/difference constraints form chains, so eliminate them
   directly. At most LMPC_VARS remaining free chain coordinates are polished with
   an SPD Cholesky solve. Accept only after full primal/KKT checks. */
static float polish_h[LMPC_VARS][LMPC_VARS], polish_rhs[LMPC_VARS], polish_q[LMPC_VARS];
static float polish_v[LMPC_VARS], polish_lambda[LMPC_CONSTRAINTS], chain_offset[LMPC_VARS],
    chain_anchor[LMPC_VARS];
static float dual_low[LMPC_VARS], dual_high[LMPC_VARS];
static float polish_weight[LMPC_CONSTRAINTS];
static unsigned chain_id[LMPC_VARS], anchored[LMPC_VARS], free_id[LMPC_VARS];
static unsigned anchor_constraint[LMPC_VARS];
static int amp_kind[LMPC_VARS], delta_kind[LMPC_VARS]; /* -1 lower, +1 upper, 2 equality. */
static unsigned polish_reason, polish_refinements;
static int polish_rejected(unsigned reason) {
    polish_reason = reason;
    return 0;
}
static float bounded(float x, float low, float high) {
    return fminf(high, fmaxf(low, x));
}
void Lmpc_Reset(void) {
    memset(v, 0, sizeof(v));
    memset(z, 0, sizeof(z));
    memset(y, 0, sizeof(y));
    previous[0] = previous[1] = 0;
    ready = 0;
    if (g_lmpc.status == 1U)
        g_lmpc.status = 0;
    g_lmpc.output_nm[0] = g_lmpc.output_nm[1] = 0;
}
void Lmpc_Applied(const float actual[2]) {
    for (unsigned i = 0; i < 2; ++i)
        previous[i] = bounded(actual[i] / lmpc_limit[i], -1, 1);
}
static void constraint_product(void) {
    for (unsigned i = 0; i < LMPC_VARS; ++i) {
        cv[i] = v[i];
        cv[LMPC_VARS + i] = v[i] - (i >= 2 ? v[i - 2] : 0);
    }
}
static float rho_factor(unsigned mode) {
    return mode == 2U ? 256.0f : mode == 1U ? 16.0f : 1.0f;
}
static int active_kind(unsigned i) {
    if (lo[i] == hi[i])
        return 2;
    if (z[i] == lo[i] && y[i] < 0)
        return -1;
    if (z[i] == hi[i] && y[i] > 0)
        return 1;
    return 0;
}
static int set_anchor(unsigned group, float value, unsigned constraint, int protected_index,
                      unsigned *remove) {
    if (anchored[group] && fabsf(chain_anchor[group] - value) > 1e-6f) {
        unsigned old = anchor_constraint[group];
        *remove = (int)constraint == protected_index                             ? old
                  : (int)old == protected_index                                  ? constraint
                  : fabsf(polish_weight[old]) < fabsf(polish_weight[constraint]) ? old
                                                                                 : constraint;
        return 0;
    }
    anchored[group] = 1;
    chain_anchor[group] = value;
    anchor_constraint[group] = constraint;
    return 1;
}
static void remove_constraint(unsigned constraint) {
    if (constraint < LMPC_VARS)
        amp_kind[constraint] = 0;
    else
        delta_kind[constraint - LMPC_VARS] = 0;
}
static unsigned bad_chain_multiplier(unsigned group) {
    /* One chosen anchor is enough to recover a stationary dual for this
       chain. A negative inequality multiplier identifies the constraint to
       release; releasing the most recently added blocker can otherwise
       cycle without changing the working set. Acceptance still uses the
       complete feasible-interval certificate below. */
    float sum = 0, next = 0, worst = .25f * DUAL_TOL;
    unsigned bad = UINT32_MAX, anchor = anchored[group] ? anchor_constraint[group] : UINT32_MAX;
    for (unsigned i = 0; i < LMPC_VARS; ++i)
        if (chain_id[i] == group)
            sum += work[i];
    if (!isfinite(sum))
        return UINT32_MAX;
    if (anchor < LMPC_VARS) {
        float lambda = -sum;
        float violation = amp_kind[anchor] == 1 ? -lambda : amp_kind[anchor] == -1 ? lambda : 0;
        if (violation > worst) {
            worst = violation;
            bad = anchor;
        }
    }
    for (int i = (LMPC_VARS - 1); i >= 0; --i)
        if (chain_id[i] == group) {
            float amplitude = (unsigned)i == anchor ? -sum : 0;
            float delta = next - work[i] - amplitude;
            if (!isfinite(delta))
                return UINT32_MAX;
            float violation = delta_kind[i] == 1 ? -delta : delta_kind[i] == -1 ? delta : 0;
            if (violation > worst) {
                worst = violation;
                bad = LMPC_VARS + (unsigned)i;
            }
            next = delta;
        }
    return bad;
}
static int polish(float rho, uint32_t (*clock)(void), uint32_t start, uint32_t budget,
                  float *primal, float *dual) {
    int last_added = -1;
    polish_reason = polish_refinements = 0;
    memcpy(polish_weight, y, sizeof(polish_weight));
    for (unsigned i = 0; i < LMPC_VARS; ++i) {
        amp_kind[i] = active_kind(i);
        delta_kind[i] = active_kind(LMPC_VARS + i);
    }
    /* Bounded active-set refinement corrects an ADMM working set that still
       contains a wrong boundary or misses a blocking constraint. Every
       accepted candidate is independently checked; deadline stays active. */
    for (unsigned refinement = 0; refinement < 16; ++refinement) {
        polish_refinements = refinement + 1;
        if (clock && (uint32_t)(clock() - start) >= budget)
            return polish_rejected(1);
        /* At the first sample the amplitude and slew rows can be identical
           (notably Tp=0.002 Nm). Canonicalize the duplicated working-set anchor
           so adding/removing equivalent constraints cannot cycle. */
        for (unsigned i = 0; i < 2; ++i) {
            if ((delta_kind[i] == -1 && fabsf(lo[LMPC_VARS + i] - lo[i]) < 1e-7f) ||
                (delta_kind[i] == 1 && fabsf(hi[LMPC_VARS + i] - hi[i]) < 1e-7f)) {
                amp_kind[i] = delta_kind[i];
                delta_kind[i] = 0;
                polish_weight[i] += polish_weight[LMPC_VARS + i];
                polish_weight[LMPC_VARS + i] = 0;
                if (last_added == (int)(LMPC_VARS + i))
                    last_added = (int)i;
            }
        }
        unsigned groups = 0, free_count = 0;
        memset(anchored, 0, sizeof(anchored));
        for (unsigned axis = 0; axis < 2; ++axis)
            for (unsigned i = axis; i < LMPC_VARS; i += 2) {
                float edge = delta_kind[i] == -1 ? lo[LMPC_VARS + i] : hi[LMPC_VARS + i];
                if (i >= 2 && delta_kind[i]) {
                    chain_id[i] = chain_id[i - 2];
                    chain_offset[i] = chain_offset[i - 2] + edge;
                } else {
                    chain_id[i] = groups++;
                    chain_offset[i] = 0;
                }
                unsigned remove;
                if (i < 2 && delta_kind[i] &&
                    !set_anchor(chain_id[i], edge, LMPC_VARS + i, last_added, &remove)) {
                    remove_constraint(remove);
                    goto refine_again;
                }
                if (amp_kind[i]) {
                    float amplitude = amp_kind[i] == -1 ? lo[i] : hi[i];
                    if (!set_anchor(chain_id[i], amplitude - chain_offset[i], i, last_added,
                                    &remove)) {
                        remove_constraint(remove);
                        goto refine_again;
                    }
                }
            }
        for (unsigned g = 0; g < groups; ++g) {
            free_id[g] = anchored[g] ? UINT32_MAX : free_count++;
        }
        if (free_count > LMPC_VARS)
            return polish_rejected(2);
        memset(polish_h, 0, sizeof(polish_h));
        memset(polish_rhs, 0, sizeof(polish_rhs));
        for (unsigned i = 0; i < LMPC_VARS; ++i)
            polish_v[i] = chain_offset[i] + (anchored[chain_id[i]] ? chain_anchor[chain_id[i]] : 0);
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            unsigned row = free_id[chain_id[i]];
            float gradient = grad[i];
            for (unsigned j = 0; j < LMPC_VARS; ++j) {
                gradient += hot_h[i][j] * polish_v[j];
                unsigned col = free_id[chain_id[j]];
                if (row != UINT32_MAX && col != UINT32_MAX)
                    polish_h[row][col] += hot_h[i][j];
            }
            if (row != UINT32_MAX)
                polish_rhs[row] -= gradient;
        }
        /* Symmetrize accumulated roundoff before factoring. */
        for (unsigned i = 0; i < free_count; ++i)
            for (unsigned j = 0; j < i; ++j) {
                float value = .5f * (polish_h[i][j] + polish_h[j][i]);
                polish_h[i][j] = polish_h[j][i] = value;
            }
        for (unsigned i = 0; i < free_count; ++i) {
            if (clock && (uint32_t)(clock() - start) >= budget)
                return polish_rejected(1);
            for (unsigned j = 0; j <= i; ++j) {
                float value = polish_h[i][j];
                for (unsigned k = 0; k < j; ++k)
                    value -= polish_h[i][k] * polish_h[j][k];
                if (i == j) {
                    if (!isfinite(value) || value <= 1e-8f)
                        return polish_rejected(3);
                    polish_h[i][j] = sqrtf(value);
                } else
                    polish_h[i][j] = value / polish_h[j][j];
            }
        }
        for (unsigned i = 0; i < free_count; ++i) {
            float value = polish_rhs[i];
            for (unsigned j = 0; j < i; ++j)
                value -= polish_h[i][j] * polish_q[j];
            polish_q[i] = value / polish_h[i][i];
        }
        for (int i = (int)free_count - 1; i >= 0; --i) {
            float value = polish_q[i];
            for (unsigned j = (unsigned)i + 1; j < free_count; ++j)
                value -= polish_h[j][i] * polish_q[j];
            polish_q[i] = value / polish_h[i][i];
        }
        *primal = 0;
        *dual = 0;
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            unsigned coord = free_id[chain_id[i]];
            if (coord != UINT32_MAX)
                polish_v[i] += polish_q[coord];
            if (!isfinite(polish_v[i]))
                return polish_rejected(4);
        }
        unsigned violated = UINT32_MAX;
        int violation_kind = 0;
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            float value = polish_v[i], delta = value - (i >= 2 ? polish_v[i - 2] : 0);
            if (lo[i] - value > *primal) {
                *primal = lo[i] - value;
                violated = i;
                violation_kind = -1;
            }
            if (value - hi[i] > *primal) {
                *primal = value - hi[i];
                violated = i;
                violation_kind = 1;
            }
            if (lo[LMPC_VARS + i] - delta > *primal) {
                *primal = lo[LMPC_VARS + i] - delta;
                violated = LMPC_VARS + i;
                violation_kind = -1;
            }
            if (delta - hi[LMPC_VARS + i] > *primal) {
                *primal = delta - hi[LMPC_VARS + i];
                violated = LMPC_VARS + i;
                violation_kind = 1;
            }
            float gradient = grad[i];
            for (unsigned j = 0; j < LMPC_VARS; ++j)
                gradient += hot_h[i][j] * polish_v[j];
            if (!isfinite(gradient))
                return polish_rejected(4);
            work[i] = gradient;
        }
        memset(polish_lambda, 0, sizeof(polish_lambda));
        for (unsigned axis = 0; axis < 2; ++axis) {
            /* Backward feasible intervals avoid choosing an arbitrary multiplier
               when several active anchors make the dual representation redundant. */
            for (int i = (LMPC_VARS - 2) + (int)axis; i >= 0; i -= 2) {
                float low = (i + 2 < LMPC_VARS ? dual_low[i + 2] : 0) - work[i] - .25f * DUAL_TOL;
                float high = (i + 2 < LMPC_VARS ? dual_high[i + 2] : 0) - work[i] + .25f * DUAL_TOL;
                if (amp_kind[i] == 1 || amp_kind[i] == 2)
                    low = -INFINITY;
                if (amp_kind[i] == -1 || amp_kind[i] == 2)
                    high = INFINITY;
                if (delta_kind[i] == 1)
                    low = fmaxf(low, 0);
                else if (delta_kind[i] == -1)
                    high = fminf(high, 0);
                else if (delta_kind[i] == 0) {
                    low = fmaxf(low, 0);
                    high = fminf(high, 0);
                }
                if (low > high) {
                    unsigned bad = bad_chain_multiplier(chain_id[i]);
                    if (bad == UINT32_MAX)
                        return polish_rejected(5);
                    remove_constraint(bad);
                    goto refine_again;
                }
                dual_low[i] = low;
                dual_high[i] = high;
            }
        }
        if (*primal >= PRIMAL_TOL) {
            if (violated < LMPC_VARS)
                amp_kind[violated] = violation_kind;
            else
                delta_kind[violated - LMPC_VARS] = violation_kind;
            last_added = (int)violated;
            goto refine_again;
        }
        for (unsigned axis = 0; axis < 2; ++axis) {
            float delta = bounded(0, dual_low[axis], dual_high[axis]);
            if (!isfinite(delta))
                return polish_rejected(4);
            for (unsigned i = axis; i < LMPC_VARS; i += 2) {
                float next = i + 2 < LMPC_VARS
                                 ? bounded(delta + work[i], dual_low[i + 2], dual_high[i + 2])
                                 : 0;
                float amplitude = next - work[i] - delta;
                if (!isfinite(next) || !isfinite(amplitude))
                    return polish_rejected(4);
                if (amp_kind[i] == 1)
                    amplitude = fmaxf(amplitude, 0);
                else if (amp_kind[i] == -1)
                    amplitude = fminf(amplitude, 0);
                else if (amp_kind[i] == 0)
                    amplitude = 0;
                polish_lambda[i] = amplitude;
                polish_lambda[LMPC_VARS + i] = delta;
                float residual = work[i] + amplitude + delta - next;
                if (!isfinite(residual))
                    return polish_rejected(4);
                *dual = fmaxf(*dual, fabsf(residual));
                delta = next;
            }
        }
        if (*dual >= DUAL_TOL)
            return polish_rejected(6);
        /* Primal feasibility and complementary multiplier signs/stationarity
           certify this convex QP. Preserve the certified plan and scaled duals
           for the next warm solve; never publish an unchecked candidate. */
        memcpy(v, polish_v, sizeof(v));
        constraint_product();
        for (unsigned i = 0; i < LMPC_CONSTRAINTS; ++i) {
            z[i] = bounded(cv[i], lo[i], hi[i]);
            y[i] = polish_lambda[i] / rho;
        }
        return 1;
    refine_again:
        continue;
    }
    return polish_rejected(7);
}
int Lmpc_SolveWithWheelWindow(float length, const float state[6], const float reference[6],
                              const float limits[2], float wheel_bias_nm,
                              const float wheel_window_nm[2], float output[2],
                              uint32_t (*clock)(void), uint32_t budget) {
    if (!output)
        return 0;
    output[0] = output[1] = 0;
    LmpcDebug debug = g_lmpc;
    ++debug.solves;
    debug.status = 2;
    debug.iterations = debug.cycles = debug.polished = 0;
    debug.polish_reject_reason = debug.polish_refinements = 0;
    debug.input_wheel_bias_nm = 0.0f;
    debug.input_wheel_window_nm[0] = debug.input_wheel_window_nm[1] = 0.0f;
    uint32_t start = clock ? clock() : 0;
    if (!state || !reference || !limits || !isfinite(length) || length < .04f || length > .14f ||
        !isfinite(wheel_bias_nm) || fabsf(wheel_bias_nm) > LMPC_WHEEL_BIAS_MAX_NM + 1e-7f)
        goto fail;
    for (unsigned i = 0; i < 6; ++i) {
        /* Reject corrupt but finite inputs before scaling the gradient.
         * This very loose numerical bound is separate from the task's
         * existing physical pose guard and permits absolute odometry offsets. */
        if (!isfinite(state[i]) || !isfinite(reference[i]) || !isfinite(state[i] - reference[i]) ||
            fabsf(state[i] - reference[i]) > 1e6f)
            goto fail;
    }
    for (unsigned i = 0; i < 2; ++i)
        if (!isfinite(limits[i]) || limits[i] < 0 || limits[i] > lmpc_limit[i] + 1e-7f)
            goto fail;
    if (wheel_window_nm && (!isfinite(wheel_window_nm[0]) || !isfinite(wheel_window_nm[1]) ||
                            wheel_window_nm[0] < -limits[0] || wheel_window_nm[0] > 0.0f ||
                            wheel_window_nm[1] < 0.0f || wheel_window_nm[1] > limits[0]))
        goto fail;
    if (clock && (uint32_t)(clock() - start) >= budget) {
        debug.status = 4;
        goto fail;
    }
    const unsigned table = LmpcTable_Nearest(length);
    const LmpcTable *t = &lmpc_tables[table];
    debug.table_index = table;
    const float *wheel_bias_gradient = lmpc_wheel_bias_gradient[table];
    debug.input_length_m = length;
    debug.budget_cycles = budget;
    debug.input_wheel_bias_nm = wheel_bias_nm;
    const float wheel_low = wheel_window_nm ? wheel_window_nm[0] : -limits[0];
    const float wheel_high = wheel_window_nm ? wheel_window_nm[1] : limits[0];
    debug.input_wheel_window_nm[0] = wheel_low;
    debug.input_wheel_window_nm[1] = wheel_high;
    for (unsigned i = 0; i < 6; ++i) {
        debug.input_state[i] = state[i];
        debug.input_reference[i] = reference[i];
    }
    for (unsigned i = 0; i < 2; ++i)
        debug.input_limits_nm[i] = limits[i];
    unsigned cold = !ready || table != last_table;
    if (!cold) {
        /* Shift the receding horizon. Delta constraint zero uses the newly
         * acknowledged actual input, rather than a planned future input. */
        for (unsigned i = 0; i < (LMPC_VARS - 2); ++i)
            v[i] = v[i + 2];
        v[(LMPC_VARS - 2)] = v[(LMPC_VARS - 4)];
        v[(LMPC_VARS - 1)] = v[(LMPC_VARS - 3)];
        for (unsigned block = 0; block < 2; ++block) {
            unsigned at = LMPC_VARS * block;
            for (unsigned i = 0; i < (LMPC_VARS - 2); ++i)
                y[at + i] = y[at + i + 2];
            y[at + (LMPC_VARS - 2)] = y[at + (LMPC_VARS - 1)] = 0;
        }
    } else {
        memset(v, 0, sizeof(v));
        memset(y, 0, sizeof(y));
    }
    last_table = table;
    ready = 1;
    const float input_low[2] = {wheel_low / lmpc_limit[0], -limits[1] / lmpc_limit[1]};
    const float input_high[2] = {wheel_high / lmpc_limit[0], limits[1] / lmpc_limit[1]};
    /* A tightened hard bound wins over an older acknowledged input. */
    for (unsigned axis = 0; axis < 2; ++axis)
        previous[axis] = bounded(previous[axis], input_low[axis], input_high[axis]);
    float gradient_max = 0, old_gradient_max = 0, gradient_change = 0;
    for (unsigned i = 0; i < LMPC_VARS; ++i) {
        unsigned axis = i & 1;
        lo[i] = input_low[axis];
        hi[i] = input_high[axis];
        float step = lmpc_step[axis] / lmpc_limit[axis];
        lo[LMPC_VARS + i] = -step + (i < 2 ? previous[axis] : 0);
        hi[LMPC_VARS + i] = step + (i < 2 ? previous[axis] : 0);
        float old_gradient = grad[i];
        old_gradient_max = fmaxf(old_gradient_max, fabsf(old_gradient));
        grad[i] = t->G[i][0] * previous[0] + t->G[i][1] * previous[1];
        for (unsigned j = 0; j < 6; ++j)
            grad[i] += t->F[i][j] * (state[j] - reference[j]);
        grad[i] -= wheel_bias_gradient[i] * wheel_bias_nm;
        if (!isfinite(grad[i]))
            goto fail;
        gradient_max = fmaxf(gradient_max, fabsf(grad[i]));
        gradient_change = fmaxf(gradient_change, fabsf(grad[i] - old_gradient));
    }
    /* An abrupt release/reversal of a large correction can leave the old
       active-set duals far from this QP. Restart numerical state while
       preserving the actual acknowledged input and its slew bounds. */
    if (!cold && gradient_change > t->rho &&
        gradient_change > .5f * fmaxf(gradient_max, old_gradient_max)) {
        cold = 1;
        memset(v, 0, sizeof(v));
        memset(y, 0, sizeof(y));
    }
    /* Strongly constrained starts need a larger numerical penalty. This
       does not change H/F/G, objective, hard bounds, tolerances or iteration
       limit. All three inverses are generated offline. Scale the warm dual state
       to preserve the unscaled multiplier when the penalty changes. */
    unsigned rho_mode = gradient_max > 200.0f * t->rho  ? 2U
                        : gradient_max > 20.0f * t->rho ? 1U
                                                        : 0U;
    /* A large acknowledged command must unwind over several slew-limited
       samples even when state error has just reached zero. A tiny gradient
       alone would choose a weak penalty for this strongly constrained QP. */
    if (rho_mode == 0U && (fabsf(previous[0]) > 2.0f * lmpc_step[0] / lmpc_limit[0] ||
                           fabsf(previous[1]) > 2.0f * lmpc_step[1] / lmpc_limit[1]))
        rho_mode = 1U;
    float rho = t->rho * rho_factor(rho_mode);
    debug.rho_mode = rho_mode;
    debug.rho_used = rho;
    if (!cold && rho_mode != last_rho_mode) {
        float scale = rho_factor(last_rho_mode) / rho_factor(rho_mode);
        for (unsigned i = 0; i < LMPC_CONSTRAINTS; ++i)
            y[i] *= scale;
    }
    if (cold) {
        /* Start from the unconstrained optimum. In the local linear region
         * this avoids ADMM's slow settling on weakly weighted parking modes. */
        memcpy(hot_h, t->H, sizeof(hot_h));
        memcpy(hot_factor, t->J, sizeof(hot_factor));
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            float sum = -grad[i];
            for (unsigned j = 0; j < i; ++j)
                sum -= hot_factor[i][j] * work[j];
            work[i] = sum / hot_factor[i][i];
        }
        for (int i = (LMPC_VARS - 1); i >= 0; --i) {
            float sum = work[i];
            for (unsigned j = (unsigned)i + 1; j < LMPC_VARS; ++j)
                sum -= hot_factor[j][i] * v[j];
            v[i] = sum / hot_factor[i][i];
        }
    }
    constraint_product();
    for (unsigned i = 0; i < LMPC_CONSTRAINTS; ++i)
        z[i] = bounded(cv[i], lo[i], hi[i]);
    if (cold || rho_mode != last_rho_mode)
        memcpy(hot_factor,
               rho_mode == 2U   ? t->WH
               : rho_mode == 1U ? t->WM
                                : t->W,
               sizeof(hot_factor));
    last_rho_mode = rho_mode;
    debug.status = 3;
    for (unsigned iteration = 0; iteration < ITERATIONS; ++iteration) {
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            float transpose = z[i] - y[i] + z[LMPC_VARS + i] - y[LMPC_VARS + i];
            if (i + 2 < LMPC_VARS)
                transpose -= z[LMPC_VARS + 2 + i] - y[LMPC_VARS + 2 + i];
            rhs[i] = -grad[i] + rho * transpose;
        }
        /* Precomputed inverse of H+rho*C^T*C. Four independent sums avoid
         * one long floating-point dependency chain on the Cortex-M7. No
         * online inversion, changed objective, tolerance or iteration cap. */
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            const float *row = hot_factor[i];
            float a = 0, b = 0, c = 0, d = 0;
            for (unsigned j = 0; j < LMPC_VARS; j += 4) {
                a += row[j] * rhs[j];
                b += row[j + 1] * rhs[j + 1];
                c += row[j + 2] * rhs[j + 2];
                d += row[j + 3] * rhs[j + 3];
            }
            v[i] = (a + b) + (c + d);
            if (!isfinite(v[i])) {
                debug.status = 2;
                goto fail;
            }
        }
        constraint_product();
        float primal = 0, dual = 0;
        for (unsigned i = 0; i < LMPC_CONSTRAINTS; ++i) {
            float next = bounded(cv[i] + y[i], lo[i], hi[i]);
            change[i] = next - z[i];
            z[i] = next;
            y[i] += cv[i] - next;
            primal = fmaxf(primal, fabsf(cv[i] - next));
        }
        for (unsigned i = 0; i < LMPC_VARS; ++i) {
            float trans = change[i] + change[LMPC_VARS + i] -
                          (i + 2 < LMPC_VARS ? change[LMPC_VARS + 2 + i] : 0);
            dual = fmaxf(dual, fabsf(rho * trans));
        }
        debug.iterations = iteration + 1;
        debug.primal_residual = primal;
        debug.dual_residual = dual;
        if (clock && (uint32_t)(clock() - start) >= budget) {
            debug.status = 4;
            goto fail;
        }
        unsigned converged = primal < PRIMAL_TOL && dual < DUAL_TOL;
        if (!converged && (iteration + 1U) % 16U == 0U) {
            float certified_primal, certified_dual;
            if (polish(rho, clock, start, budget, &certified_primal, &certified_dual)) {
                debug.primal_residual = certified_primal;
                debug.dual_residual = certified_dual;
                debug.polished = 1U;
                converged = 1U;
            }
            debug.polish_reject_reason = polish_reason;
            debug.polish_refinements = polish_refinements;
            if (clock && (uint32_t)(clock() - start) >= budget) {
                debug.status = 4;
                goto fail;
            }
        }
        if (converged) {
            for (unsigned i = 0; i < 2; ++i) {
                /* Final exact intersection removes ADMM tolerance leakage. */
                float low = fmaxf(lo[i], lo[LMPC_VARS + i]), high = fminf(hi[i], hi[LMPC_VARS + i]);
                output[i] = bounded(v[i], low, high) * lmpc_limit[i];
                debug.output_nm[i] = output[i];
            }
            debug.status = 1;
            goto done;
        }
    }
fail:
    ++debug.failures;
    ready = 0;
    previous[0] = previous[1] = 0;
    debug.output_nm[0] = debug.output_nm[1] = 0;
done:
    debug.cycles = clock ? (uint32_t)(clock() - start) : 0;
    if (debug.cycles > debug.max_cycles)
        debug.max_cycles = debug.cycles;
    g_lmpc = debug;
    return debug.status == 1;
}
int Lmpc_SolveWithWheelBias(float length, const float state[6], const float reference[6],
                            const float limits[2], float wheel_bias_nm, float output[2],
                            uint32_t (*clock)(void), uint32_t budget) {
    return Lmpc_SolveWithWheelWindow(length, state, reference, limits, wheel_bias_nm, 0, output,
                                     clock, budget);
}
int Lmpc_Solve(float length, const float state[6], const float reference[6], const float limits[2],
               float output[2], uint32_t (*clock)(void), uint32_t budget) {
    return Lmpc_SolveWithWheelBias(length, state, reference, limits, 0.0f, output, clock, budget);
}
#ifdef LMPC_HOST_TEST
void Lmpc_Host_GetPlan(float plan[LMPC_VARS], float multipliers[LMPC_CONSTRAINTS]) {
    if (plan)
        memcpy(plan, v, sizeof(v));
    if (multipliers)
        for (unsigned i = 0; i < LMPC_CONSTRAINTS; ++i)
            multipliers[i] = y[i] * lmpc_tables[last_table].rho * rho_factor(last_rho_mode);
}
#endif
