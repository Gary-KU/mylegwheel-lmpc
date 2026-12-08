#ifndef LMPC_CONTROL_H
#define LMPC_CONTROL_H
#include <stdint.h>
typedef enum {
    LMPC_CONTROL_OFF = 0,
    LMPC_CONTROL_MPC = 1,
    LMPC_CONTROL_LQR = 2,
    LMPC_CONTROL_BLEND = 3
} LmpcControlMode;
typedef struct {
    uint32_t mode, fallback_events, solver_rejections, probe_attempts;
    uint32_t consecutive_good, skipped_probes, recoveries, last_solver_status;
    float blend, selected_nm[2], previous_nm[2];
} LmpcControlDebug;
extern volatile LmpcControlDebug g_lmpc_control;
/* Reset the control selector, not the independent shadow solver workspace. */
void LmpcControl_Reset(void);
/* Last accepted requested inputs; voltage-mode drivers have no torque sensor. */
void LmpcControl_Applied(const float requested_nm[2]);
/* Capped physical wheel damping, supplied by the parking supervisor.
 * The selector applies amplitude/slew limits AFTER this common correction. */
int LmpcControl_SetParkingDamping(float torque_nm);
int LmpcControl_Update(float length, const float state[6], const float reference[6],
                       const float limits_nm[2], float startup_blend, uint32_t period_ms,
                       float output[2], uint32_t (*clock)(void), uint32_t budget);
/* Use the same bounded wheel target bias in MPC and in its numerical fallback. */
int LmpcControl_UpdateWithWheelBias(float length, const float state[6], const float reference[6],
                                    const float limits_nm[2], float startup_blend,
                                    uint32_t period_ms, float wheel_bias_nm, float output[2],
                                    uint32_t (*clock)(void), uint32_t budget);
/* Apply the same directional wheel window to MPC, fallback and blending. */
int LmpcControl_UpdateWithWheelWindow(float length, const float state[6], const float reference[6],
                                      const float limits_nm[2], float startup_blend,
                                      uint32_t period_ms, float wheel_bias_nm,
                                      const float wheel_window_nm[2], float output[2],
                                      uint32_t (*clock)(void), uint32_t budget);
#endif
