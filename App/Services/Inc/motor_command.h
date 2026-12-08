#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H

#include <stdint.h>
#include "motor_foc_config.h"

#ifndef MOTOR_COMMAND_TX_ENABLED
#define MOTOR_COMMAND_TX_ENABLED 1
#endif

/* Query per-node FOC torque capability and shaft-torque <-> Iq conversions. */
uint32_t MotorCommand_UsesCurrent(uint8_t id);
float MotorCommand_CurrentTorqueLimitNm(uint8_t id);
float MotorCommand_CurrentForTorque(uint8_t id, float shaft_torque_nm);
uint32_t MotorCommand_MeasuredTorqueNm(uint8_t id, float *shaft_torque_nm);

/*
 * Dispatch shaft torque requests (N*m, indexed 0..7 for CAN IDs 1..8) to A1 FOC nodes.
 * Inactive nodes execute the STOP/parameter verification handshake and never replay old targets.
 * Returns 1U on success, 0U when TX is disabled or any active session fails.
 */
uint32_t MotorCommand_SendOutputs(const float shaft_torque_nm[8], uint32_t active_mask);

void MotorCommand_BeginCycle(void);
void MotorCommand_EndCycle(void);
void MotorCommand_OnTransportFault(void);
uint32_t MotorCommand_CommunicationStopped(void);

#endif /* MOTOR_COMMAND_H */
