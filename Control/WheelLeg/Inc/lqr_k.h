#ifndef LQR_K_H
#define LQR_K_H

#ifdef __cplusplus
extern "C" {
#endif

#define LQR_LEG_MIN_M 0.04f
#define LQR_LEG_MAX_M 0.14f
#define LQR_SAMPLE_TIME_S 0.005f

/*
 * Nominal DLQR polynomial gain schedule for the 1.600 kg, 26 mm wheel model.
 * Layout: K[row + 2 * col], state = [theta, dtheta, x, dx, phi, dphi],
 * output = [T_wheel, Tp_leg] in N*m. Valid domain: L0 in [0.04, 0.14] m.
 */
void lqr_k(float L0, float K[12]);

/* Evaluate u = -K(L0) * (state - reference); returns 1 on success, 0 on invalid input. */
int lqr_control(float L0, const float state[6], const float reference[6], float u[2]);

#ifdef __cplusplus
}
#endif

#endif /* LQR_K_H */
