#ifndef JOINT_CALIBRATION_CONFIG_H
#define JOINT_CALIBRATION_CONFIG_H

#if defined(__has_include)
#if __has_include("robot_local_config.h")
#include "robot_local_config.h"
#endif
#endif

/*
 * Mechanical joint calibration configuration.
 * - Encoder reference: raw angle_rad measured with the active link vertical (90 deg).
 * - Direction: +1 or -1; ratio: encoder shaft angle / joint angle (> 0).
 * - Trim: added to the model angle in degrees (default 0).
 * - Coordinate convention: X forward, Y down; vertical model reference is 90 degrees.
 *
 * Override per-robot values in `App/Services/Inc/robot_local_config.h` (git-ignored).
 */
#define JOINT_REFERENCE_DEG 90.0f

/* Left front: Watch motor[0], model phi4 */
#ifndef JOINT_LF_CAN_ID
#define JOINT_LF_CAN_ID 1U
#endif
#ifndef JOINT_LF_ENCODER_REFERENCE_RAD
#define JOINT_LF_ENCODER_REFERENCE_RAD 0.828204f
#endif
#ifndef JOINT_LF_DIRECTION
#define JOINT_LF_DIRECTION (-1)
#endif
#ifndef JOINT_LF_RATIO
#define JOINT_LF_RATIO 1.0f
#endif
#ifndef JOINT_LF_TRIM_DEG
#define JOINT_LF_TRIM_DEG 0.0f
#endif

/* Left rear: Watch motor[1], model phi1 */
#ifndef JOINT_LR_CAN_ID
#define JOINT_LR_CAN_ID 2U
#endif
#ifndef JOINT_LR_ENCODER_REFERENCE_RAD
#define JOINT_LR_ENCODER_REFERENCE_RAD 4.039796f
#endif
#ifndef JOINT_LR_DIRECTION
#define JOINT_LR_DIRECTION (-1)
#endif
#ifndef JOINT_LR_RATIO
#define JOINT_LR_RATIO 1.0f
#endif
#ifndef JOINT_LR_TRIM_DEG
#define JOINT_LR_TRIM_DEG 0.0f
#endif

/* Right front: Watch motor[4], model phi4 */
#ifndef JOINT_RF_CAN_ID
#define JOINT_RF_CAN_ID 5U
#endif
#ifndef JOINT_RF_ENCODER_REFERENCE_RAD
#define JOINT_RF_ENCODER_REFERENCE_RAD 4.256796f
#endif
#ifndef JOINT_RF_DIRECTION
#define JOINT_RF_DIRECTION 1
#endif
#ifndef JOINT_RF_RATIO
#define JOINT_RF_RATIO 1.0f
#endif
#ifndef JOINT_RF_TRIM_DEG
#define JOINT_RF_TRIM_DEG 0.0f
#endif

/* Right rear: Watch motor[5], model phi1 */
#ifndef JOINT_RR_CAN_ID
#define JOINT_RR_CAN_ID 6U
#endif
#ifndef JOINT_RR_ENCODER_REFERENCE_RAD
#define JOINT_RR_ENCODER_REFERENCE_RAD 4.285204f
#endif
#ifndef JOINT_RR_DIRECTION
#define JOINT_RR_DIRECTION 1
#endif
#ifndef JOINT_RR_RATIO
#define JOINT_RR_RATIO 1.0f
#endif
#ifndef JOINT_RR_TRIM_DEG
#define JOINT_RR_TRIM_DEG 0.0f
#endif

#if (JOINT_LF_DIRECTION != 1 && JOINT_LF_DIRECTION != -1) ||                                       \
    (JOINT_LR_DIRECTION != 1 && JOINT_LR_DIRECTION != -1) ||                                       \
    (JOINT_RF_DIRECTION != 1 && JOINT_RF_DIRECTION != -1) ||                                       \
    (JOINT_RR_DIRECTION != 1 && JOINT_RR_DIRECTION != -1)
#error "Joint direction must be +1 or -1"
#endif

#if JOINT_LF_CAN_ID < 1 || JOINT_LF_CAN_ID > 8 || JOINT_LR_CAN_ID < 1 || JOINT_LR_CAN_ID > 8 ||    \
    JOINT_RF_CAN_ID < 1 || JOINT_RF_CAN_ID > 8 || JOINT_RR_CAN_ID < 1 || JOINT_RR_CAN_ID > 8
#error "Joint CAN ID must be in range 1..8"
#endif

#if JOINT_LF_CAN_ID == JOINT_LR_CAN_ID || JOINT_LF_CAN_ID == JOINT_RF_CAN_ID ||                    \
    JOINT_LF_CAN_ID == JOINT_RR_CAN_ID || JOINT_LR_CAN_ID == JOINT_RF_CAN_ID ||                    \
    JOINT_LR_CAN_ID == JOINT_RR_CAN_ID || JOINT_RF_CAN_ID == JOINT_RR_CAN_ID
#error "Joint CAN IDs must be distinct"
#endif

#endif /* JOINT_CALIBRATION_CONFIG_H */
