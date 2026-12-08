#ifndef ROBOT_LOCAL_CONFIG_H
#define ROBOT_LOCAL_CONFIG_H

/*
 * Copy this file to `App/Services/Inc/robot_local_config.h` (git-ignored)
 * AFTER verifying encoder directions, joint mechanical zero anchors, and
 * current-loop polarity on a raised test stand with the `read-only` profile.
 *
 * Option A: Enable the reference 4015/2808 prototype preset directly:
 *   #define ROBOT_COMMISSIONED_PRESET 1
 *
 * Option B: Commission your own robot hardware step-by-step:
 */

#define ROBOT_COMMISSIONED_PRESET 0

/* 1. Mechanical zero encoder readings (radians when active link is vertical, 90 deg): */
/* #define JOINT_LF_ENCODER_REFERENCE_RAD       0.828204f */
/* #define JOINT_LR_ENCODER_REFERENCE_RAD       4.039796f */
/* #define JOINT_RF_ENCODER_REFERENCE_RAD       4.256796f */
/* #define JOINT_RR_ENCODER_REFERENCE_RAD       4.285204f */

/* 2. Approval bitmasks (bit = CAN_ID - 1; joints 1,2,5,6 => 0x33U; all 6 motors => 0x77U): */
/* #define MOTOR_FOC_JOINT_ANCHOR_CONFIRMED_MASK  0x33U */
/* #define MOTOR_FOC_JOINT_TIMING_CONFIRMED_MASK  0x33U */
/* #define MOTOR_FOC_COMMISSIONED_RESPONSE_MASK   0x77U */

#endif /* ROBOT_LOCAL_CONFIG_H */
