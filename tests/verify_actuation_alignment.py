"""Real task checks for LQR-calibrated actuation and retained learner gates."""
from pathlib import Path
import ast
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[1]
tree=ast.parse((ROOT/'tests/verify_integration.py').read_text())
sources=ast.literal_eval(next(n.value for n in tree.body if isinstance(n,ast.Assign) and
 any(isinstance(t,ast.Name) and t.id=='sources' for t in n.targets)))
checks=r'''
#include "lmpc_control.h"
static void rearm(void) {remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;step();}
static void pose(unsigned side,float angle) {
 float q[2];assert(leg_inverse(.03f+.07f*cosf(angle),.07f*sinf(angle),1.57f,1.57f,q));
 motors[g_joint_calibration[2*side].motor_id-1].joint_angle_rad=q[1];
 motors[g_joint_calibration[2*side+1].motor_id-1].joint_angle_rad=q[0];
}
static void speed(float value) {
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-value/WHEEL_RADIUS_M;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=value/WHEEL_RADIUS_M;
}
static void active(void) {step();assert(g_robot_control.status==1 && g_robot_control.enable);}
int main(void) {
 /* This fixture exercises the optional learner, disabled by default. */
 g_balance.parking_lean_enable=1;
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);remote_ok=remote_fresh=1;remote_sample.frame.channel[4]=1000;step();rearm();
 for(unsigned k=0;k<240;++k)active();
 assert(fabsf(g_balance.back_emf_ratio-.3f)<1e-7f);
 assert(fabsf(g_dual_hold.sync_ratio-.65f)<1e-7f && fabsf(g_dual_hold.sync_limit_nm-.3f)<1e-7f);
 assert(fabsf(g_dual_hold.sync_speed_kp-.06f)<1e-7f && fabsf(g_dual_hold.sync_rate_nm_s-.4f)<1e-7f);
 for(unsigned j=0;j<4;++j)assert(fabsf(g_dual_hold.torque_ratio_nm_per_v[j]-.04f)<1e-7f);
 /* Primary-input limits are observed but not extra learning gates. */
 unsigned limited=g_parking_learning_debug.input_limited_samples;
 g_balance.saturated=1;g_balance.torque_nm[0]=.03f;active();
 assert(g_parking_learning_debug.gate_mask==0);
 assert(g_parking_learning_debug.input_limited_samples==limited+1);
 /* Every actual LQR health gate is retained and independently counted. */
 speed(.3f);active();assert(g_parking_learning_debug.gate_mask&1U);speed(0);active();
 imu.attitude_deg[BODY_PITCH_AXIS]=-9;active();assert(g_parking_learning_debug.gate_mask&2U);
 imu.attitude_deg[BODY_PITCH_AXIS]=0;active();
 imu.gyro_rad_s[BODY_PITCH_AXIS]=.7f;active();assert(g_parking_learning_debug.gate_mask&4U);
 imu.gyro_rad_s[BODY_PITCH_AXIS]=0;active();
 pose(0,1.49f);pose(1,1.65f);active();assert(g_parking_learning_debug.gate_mask&8U);
 axial_feedback(.07f,0);active();
 g_wheel_output.saturated=1;active();assert(g_parking_learning_debug.gate_mask&16U);
 g_wheel_output.torque_saturated=1;active();assert(g_parking_learning_debug.gate_mask&32U);
 g_joint_output.saturated=1;active();assert(g_parking_learning_debug.gate_mask&64U);
 g_dual_hold.angle_reference_mode=LEG_ANGLE_CAPTURE;active();assert(g_parking_learning_debug.gate_mask==128U);
 g_dual_hold.angle_reference_mode=LEG_ANGLE_NEUTRAL;active();
 for(unsigned i=0;i<8;++i)assert(g_parking_learning_debug.gate_count[i]>0);
 /* Verify final electrical commands, including signed wheel compensation,
    against independent arithmetic using the proven LQR conversion. */
 speed(.1f);active();
 float shaft=.1f/WHEEL_RADIUS_M;
 float emf=.3f*1000*(.000004f*shaft*shaft*shaft-.0003f*shaft*shaft+.0266f*shaft);
 for(unsigned side=0;side<2;++side) {
  float ratio=side?.0101f:.0096f;
  float expected=1000*g_wheel_output.applied_torque_nm/ratio*.7f+emf;
  assert(fabsf(g_wheel_output.back_emf_mv[side]-emf)<.01f);
  assert(fabsf(g_wheel_output.requested_mv[side]-expected)<.02f);
 }
 for(unsigned j=0;j<4;++j)assert(fabsf(g_joint_output.torque_voltage_mv[j]-
  g_dual_hold.joint_torque_nm[j]/.04f*.7f*1000)<.02f);
 speed(0);remote_sample.frame.channel[4]=1000;step();
 unsigned retained=g_parking_learning_debug.samples;
 assert(retained>0);for(unsigned k=0;k<10;++k)step();assert(g_parking_learning_debug.samples==retained);
 /* Same-sided common recovery cannot be reversed by stronger sync. */
 pose(0,1.67f);pose(1,1.74f);rearm();
 for(unsigned k=0;k<250;++k)active();
 assert(g_dual_hold.sync_priority_active && g_dual_hold.sync_raw_torque_nm[0]>0);
 for(unsigned side=0;side<2;++side) {
  float common=g_dual_hold.angle_hold_torque_nm[side]+g_dual_hold.lqr_pitch_torque_nm[side];
  assert(common<0);
  assert(g_dual_hold.pitch_torque_nm[side]<=-.5f*fabsf(common)+1e-6f);
  assert(fabsf(g_dual_hold.sync_torque_nm[side])<=.195001f);
 }
 /* Opposite-sided errors preserve the established differential sync. */
 remote_sample.frame.channel[4]=1000;step();pose(0,1.49f);pose(1,1.65f);rearm();
 for(unsigned k=0;k<160;++k)active();
 assert(!g_dual_hold.sync_priority_active);
 assert(fabsf(g_dual_hold.sync_torque_nm[0]-g_dual_hold.sync_raw_torque_nm[0])<1e-7f);
 assert(g_dual_hold.sync_torque_nm[0]>0 && g_dual_hold.sync_torque_nm[1]<0);
 g_dual_hold.sync_ratio=1;g_dual_hold.sync_limit_nm=.3f;step();
 assert(!g_robot_control.enable);for(unsigned i=0;i<8;++i)assert(g_dual_hold.voltage_mv[i]==0);
 puts("PASS: LQR sync/voltage/EMF defaults and actual arithmetic; common-recovery reserve, split sync; eight retained learning gates; input limits do not add gates; invalid combined sync cap stops.");
}
'''
with tempfile.TemporaryDirectory(prefix='lmpc_actuation_') as directory:
 tmp=Path(directory);(tmp/'runtime.h').write_text((ROOT/'tests/runtime.h.in').read_text())
 for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):(tmp/name).write_text('#include "runtime.h"\n')
 (tmp/'test.c').write_text((ROOT/'tests/integration_fixture.c.in').read_text()+checks)
 flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function','-DLMPC_HOST_TEST','-DMOTOR_COMMAND_TX_ENABLED=1']
 for path in (tmp,ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',ROOT/'App/Protocol/Inc',
              ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',ROOT/'tests/support/wheel_leg/Inc'):
  flags+=['-I',str(path)]
 exe=tmp/'test.exe';subprocess.run(flags+[str(tmp/'test.c'),*[str(ROOT/s) for s in sources],'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
