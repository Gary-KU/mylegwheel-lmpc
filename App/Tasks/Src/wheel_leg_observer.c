/* Sensor acquisition, A1 joint pair synchronization, leg kinematics, and state estimation. */
#include "wheel_leg_internal.h"
#include "can_task.h"
#include "imu_task.h"
#include "joint_calibration.h"
#include "lqr_k.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

static uint8_t observer_initialized;
static uint32_t last_update_ms;
volatile float g_balance_roll_rad;
volatile float g_balance_roll_rate_rad_s;
static float wheel_position_m[2];
static float previous_wheel_speed_m_s[2];
static uint8_t previous_state_valid[2];
static float previous_leg_length_m[2];
static uint8_t previous_leg_length_valid[2];

static void feedback_error(WheelLegDebug *out, uint32_t detail, uint32_t id, uint32_t ms) {
    if (out->feedback_detail == WHEEL_LEG_FEEDBACK_OK) {
        out->feedback_detail = detail;
        out->feedback_motor_id = id;
        out->feedback_ms = ms;
    }
}

static int motor_valid(const MotorFeedback *f, uint32_t id, int is_joint, WheelLegDebug *out) {
    uint32_t detail = WHEEL_LEG_FEEDBACK_OK;
    if (!f->online) {
        detail = WHEEL_LEG_FEEDBACK_MOTOR;
    } else if (f->age_ms > FEEDBACK_MAX_AGE_MS) {
        detail = WHEEL_LEG_FEEDBACK_STALE;
    } else if (is_joint && !f->joint_calibrated) {
        detail = WHEEL_LEG_FEEDBACK_CALIBRATION;
    } else if ((is_joint && (!isfinite(f->joint_angle_rad) || !isfinite(f->joint_speed_rad_s))) ||
               (!is_joint && !isfinite(f->speed_rad_s))) {
        detail = WHEEL_LEG_FEEDBACK_NONFINITE;
    }

    if (detail == WHEEL_LEG_FEEDBACK_OK) {
        return 1;
    }
    feedback_error(out, detail, id, f->age_ms);
    return 0;
}

static void read_motor_feedback(MotorFeedback joint[4], MotorFeedback wheel[2]) {
    const uint8_t wheel_id[2] = {WHEEL_LEFT_CAN_ID, WHEEL_RIGHT_CAN_ID};
    taskENTER_CRITICAL();
    for (unsigned i = 0U; i < 4U; ++i) {
        joint[i].online = MotorCAN_GetFeedback((uint8_t)g_joint_calibration[i].motor_id, &joint[i]);
    }
    for (unsigned i = 0U; i < 2U; ++i) {
        wheel[i].online = MotorCAN_GetFeedback(wheel_id[i], &wheel[i]);
    }
    taskEXIT_CRITICAL();
}

/* Select received FAST frames from the current epoch with minimal cross-joint skew. */
static int pair_a1_joints(MotorFeedback *front, MotorFeedback *rear, uint32_t now) {
    if (front->feedback_epoch != rear->feedback_epoch ||
        front->fast_history_count > MOTOR_FAST_HISTORY_SAMPLES ||
        rear->fast_history_count > MOTOR_FAST_HISTORY_SAMPLES) {
        return 0;
    }

    unsigned chosen[2] = {0U, 0U};
    uint32_t best_age = UINT32_MAX;
    uint32_t best_sum = UINT32_MAX;
    const MotorFeedback *latest[2] = {front, rear};

    for (unsigned a = 0U; a <= front->fast_history_count; ++a) {
        for (unsigned b = 0U; b <= rear->fast_history_count; ++b) {
            const unsigned index[2] = {a, b};
            uint32_t age[2];
            for (unsigned side = 0U; side < 2U; ++side) {
                const MotorFeedback *motor = latest[side];
                const uint32_t stamp = index[side]
                                           ? motor->fast_history[index[side] - 1U].last_rx_ms
                                           : motor->last_rx_ms;
                age[side] = now - stamp;
            }
            if (age[0] > MOTOR_FOC_FAST_TIMEOUT_MS || age[1] > MOTOR_FOC_FAST_TIMEOUT_MS) {
                continue;
            }
            const uint32_t oldest = age[0] > age[1] ? age[0] : age[1];
            const uint32_t sum = age[0] + age[1];
            if (2U * oldest - sum > FEEDBACK_MAX_SKEW_MS + 1U) {
                continue;
            }
            if (oldest < best_age || (oldest == best_age && sum < best_sum)) {
                best_age = oldest;
                best_sum = sum;
                chosen[0] = a;
                chosen[1] = b;
            }
        }
    }

    if (best_age == UINT32_MAX) {
        return 0;
    }

    MotorFeedback *pair[2] = {front, rear};
    for (unsigned side = 0U; side < 2U; ++side) {
        MotorFeedback *motor = pair[side];
        if (chosen[side] != 0U) {
            const MotorFastSample *sample = &motor->fast_history[chosen[side] - 1U];
            motor->last_rx_ms = sample->last_rx_ms;
            motor->rx_count = sample->rx_count;
            motor->angle_rad = sample->angle_rad;
            motor->speed_rad_s = sample->speed_rad_s;
            JointCalibration_Apply(motor);
        }
        motor->age_ms = now - motor->last_rx_ms;
        motor->angle_age_ms = motor->age_ms;
    }
    return 1;
}

void WheelLegObserver_Acquire(WheelLegDebug *out) {
    MotorFeedback joint[4];
    MotorFeedback wheel[2];
    uint8_t joint_valid[4];
    ImuSample imu;

    out->updates = g_wheel_leg.updates + 1U;
    out->stack_free_min_bytes = g_wheel_leg.stack_free_min_bytes;
    out->tick_ms = HAL_GetTick();
    out->period_ms = observer_initialized ? (out->tick_ms - last_update_ms) : CONTROL_PERIOD_MS;
    observer_initialized = 1U;
    last_update_ms = out->tick_ms;
    out->status = WHEEL_LEG_WAIT_FEEDBACK;

    if (out->period_ms == 0U || out->period_ms > 2U * CONTROL_PERIOD_MS) {
        out->status = WHEEL_LEG_BAD_TIMING;
    } else {
        if (IMU_GetSample(&imu) && isfinite(imu.attitude_deg[BODY_PITCH_AXIS]) &&
            isfinite(imu.attitude_deg[BODY_ROLL_AXIS]) &&
            isfinite(imu.gyro_rad_s[0]) && isfinite(imu.gyro_rad_s[1]) &&
            isfinite(imu.gyro_rad_s[2])) {
            out->imu_valid = 1U;
            out->body_pitch_rad =
                BODY_PITCH_DIRECTION * imu.attitude_deg[BODY_PITCH_AXIS] * DEG_TO_RAD;
            g_balance_roll_rad =
                BODY_ROLL_DIRECTION * imu.attitude_deg[BODY_ROLL_AXIS] * DEG_TO_RAD;
            g_balance_roll_rate_rad_s = BODY_ROLL_DIRECTION * imu.gyro_rad_s[BODY_ROLL_AXIS];
            for (unsigned axis = 0U; axis < 3U; ++axis) {
                out->gyro_rad_s[axis] = imu.gyro_rad_s[axis];
            }
        } else {
            g_balance_roll_rad = 0.0f;
            g_balance_roll_rate_rad_s = 0.0f;
            feedback_error(out, WHEEL_LEG_FEEDBACK_IMU, 0U, 0U);
        }

        read_motor_feedback(joint, wheel);
        const uint32_t feedback_now = HAL_GetTick();
        for (unsigned i = 0U; i < 4U; ++i) {
            joint_valid[i] =
                (uint8_t)motor_valid(&joint[i], g_joint_calibration[i].motor_id, 1, out);
        }

        for (unsigned side = 0U; side < 2U; ++side) {
            MotorFeedback *front = &joint[side * 2U];
            MotorFeedback *rear = front + 1;
            uint32_t wheel_id = (side == 0U) ? WHEEL_LEFT_CAN_ID : WHEEL_RIGHT_CAN_ID;

            out->wheel_valid[side] = (uint32_t)motor_valid(&wheel[side], wheel_id, 0, out);
            if (out->wheel_valid[side]) {
                out->wheel_speed_rad_s[side] = wheel[side].speed_rad_s;
            }
            if (!joint_valid[side * 2U] || !joint_valid[side * 2U + 1U]) {
                continue;
            }

            uint32_t skew = (front->age_ms > rear->age_ms) ? (front->age_ms - rear->age_ms)
                                                           : (rear->age_ms - front->age_ms);
            int skew_failed = (front->protocol_a1 && rear->protocol_a1)
                                  ? !pair_a1_joints(front, rear, feedback_now)
                                  : (skew > FEEDBACK_MAX_SKEW_MS);
            if (skew_failed) {
                feedback_error(out, WHEEL_LEG_FEEDBACK_SKEW, 0U, skew);
                continue;
            }

            LegBranch branch = (side == 0U) ? LEFT_LEG_BRANCH : RIGHT_LEG_BRANCH;
            LegModel leg;
            if (!leg_model(rear->joint_angle_rad, front->joint_angle_rad, branch, &leg)) {
                out->status = WHEEL_LEG_BAD_GEOMETRY;
                continue;
            }

            float length_speed = leg.jacobian[0] * rear->joint_speed_rad_s +
                                 leg.jacobian[1] * front->joint_speed_rad_s;
            float angle_speed = leg.jacobian[2] * rear->joint_speed_rad_s +
                                leg.jacobian[3] * front->joint_speed_rad_s;
            if (!isfinite(length_speed) || !isfinite(angle_speed)) {
                out->status = WHEEL_LEG_BAD_GEOMETRY;
                continue;
            }

            out->leg[side] = leg;
            out->length_speed_m_s[side] = length_speed;
            out->angle_speed_rad_s[side] = angle_speed;
            out->leg_valid[side] = 1U;
            out->joint_speed_rad_s[side][0] = rear->joint_speed_rad_s;
            out->joint_speed_rad_s[side][1] = front->joint_speed_rad_s;
        }

        if (out->status != WHEEL_LEG_BAD_GEOMETRY) {
            uint32_t valid = out->imu_valid + out->leg_valid[0] + out->leg_valid[1] +
                             out->wheel_valid[0] + out->wheel_valid[1];
            out->status = (valid == 5U)
                              ? WHEEL_LEG_OBSERVE
                              : (valid != 0U ? WHEEL_LEG_OBSERVE_PARTIAL : WHEEL_LEG_WAIT_FEEDBACK);
        }
    }

    for (unsigned side = 0U; side < 2U; ++side) {
        if (out->leg_valid[side] && previous_leg_length_valid[side] && out->period_ms > 0U) {
            float speed = (out->leg[side].length - previous_leg_length_m[side]) /
                          ((float)out->period_ms * 0.001f);
            if (isfinite(speed)) {
                out->length_speed_from_position_m_s[side] = speed;
                out->length_speed_position_valid[side] = 1U;
            }
        }
        previous_leg_length_valid[side] = (uint8_t)out->leg_valid[side];
        previous_leg_length_m[side] = out->leg[side].length;
    }
}

void WheelLegObserver_Preview(WheelLegDebug *out) {
    const float direction[2] = {WHEEL_LEFT_DIRECTION, WHEEL_RIGHT_DIRECTION};
    out->body_pitch_rate_rad_s = BODY_PITCH_DIRECTION * out->gyro_rad_s[BODY_PITCH_AXIS];

    for (unsigned side = 0U; side < 2U; ++side) {
        for (unsigned i = 0U; i < 6U; ++i) {
            out->reference[side][i] = g_wheel_leg_reference[side][i];
        }
        if (!out->imu_valid || !out->leg_valid[side] || !out->wheel_valid[side]) {
            previous_state_valid[side] = 0U;
            continue;
        }

        float *state = out->state[side];
        state[0] = out->leg[side].angle - HALF_PI_RAD + out->body_pitch_rad;
        state[1] = out->angle_speed_rad_s[side] + out->body_pitch_rate_rad_s;
        state[3] = WHEEL_RADIUS_M * direction[side] * out->wheel_speed_rad_s[side];
        if (previous_state_valid[side]) {
            wheel_position_m[side] +=
                0.0005f * (float)out->period_ms * (previous_wheel_speed_m_s[side] + state[3]);
        } else {
            wheel_position_m[side] = 0.0f;
        }
        state[2] = wheel_position_m[side];
        state[4] = -out->body_pitch_rad;
        state[5] = -out->body_pitch_rate_rad_s;

        unsigned all_finite = 1U;
        for (unsigned i = 0U; i < 6U; ++i) {
            all_finite &= (unsigned)(isfinite(state[i]) != 0);
        }
        if (!all_finite) {
            previous_state_valid[side] = 0U;
            for (unsigned i = 0U; i < 6U; ++i) {
                state[i] = 0.0f;
            }
            continue;
        }

        previous_wheel_speed_m_s[side] = state[3];
        previous_state_valid[side] = 1U;
        out->state_valid[side] = 1U;
        out->lqr_valid[side] = (uint32_t)lqr_control(
            out->leg[side].length, state, out->reference[side], out->lqr_torque_nm[side]);
    }
}
