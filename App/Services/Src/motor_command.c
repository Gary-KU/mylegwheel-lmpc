#include "motor_command.h"
#include "motor_foc.h"
#include "wheel_leg_task.h"
#include <stddef.h>

static uint32_t output_called;
static volatile uint32_t last_active_mask;

void MotorCommand_BeginCycle(void) {
    output_called = 0U;
}

void MotorCommand_EndCycle(void) {
#if MOTOR_COMMAND_TX_ENABLED
    /* Advance STOP/handshake state machines even on cycles where no controller sent torque. */
    if (!output_called) {
        last_active_mask = 0U;
        (void)MotorFoc_Service(NULL, 0U);
    }
#endif
}

void MotorCommand_OnTransportFault(void) {
    last_active_mask = 0U;
    MotorFoc_OnTransportDown();
    WheelLeg_NotifyCanTransportFault();
}

uint32_t MotorCommand_CommunicationStopped(void) {
    return last_active_mask == 0U && WheelLeg_CanCommunicationStopped() &&
           MotorFoc_TransportMotionStopped();
}

uint32_t MotorCommand_UsesCurrent(uint8_t id) {
    return id >= 1U && id <= 8U && ((MOTOR_FOC_NODE_MASK & (1U << (id - 1U))) != 0U);
}

float MotorCommand_CurrentTorqueLimitNm(uint8_t id) {
    return MotorFoc_TorqueLimitNm(id);
}

float MotorCommand_CurrentForTorque(uint8_t id, float shaft_torque_nm) {
    return MotorFoc_CurrentForTorque(id, shaft_torque_nm);
}

uint32_t MotorCommand_MeasuredTorqueNm(uint8_t id, float *shaft_torque_nm) {
    return MotorFoc_MeasuredTorqueNm(id, shaft_torque_nm);
}

uint32_t MotorCommand_SendOutputs(const float shaft_torque_nm[8], uint32_t active_mask) {
#if MOTOR_COMMAND_TX_ENABLED
    output_called = 1U;
    uint32_t good = MotorFoc_Service(shaft_torque_nm, active_mask);
    last_active_mask = good ? active_mask : 0U;
    return good ? 1U : 0U;
#else
    (void)shaft_torque_nm;
    (void)active_mask;
    return 0U;
#endif
}
