"""Exercise the real task, motor owner, startup trace and linear-region stop."""
from pathlib import Path
import ast
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[1]
tree=ast.parse((ROOT/'tests/verify_integration.py').read_text())
sources=ast.literal_eval(next(n.value for n in tree.body if isinstance(n,ast.Assign) and
 any(isinstance(t,ast.Name) and t.id=='sources' for t in n.targets)))
checks=r'''
#include "lmpc.h"
static void stopped(void) {
 assert(!g_robot_control.enable && !g_balance.enable && !g_dual_hold.enable);
 for(unsigned i=0;i<8;++i)assert(g_dual_hold.voltage_mv[i]==0);
 for(unsigned i=0;i<16;++i)assert(((uint8_t*)data)[i]==0);
}
static void rearm(void) {remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;step();}
static void pose(float angle) {
 float q[2];assert(leg_inverse(.03f+.105f*cosf(angle),.105f*sinf(angle),1.57f,1.57f,q));
 for(unsigned side=0;side<2;++side) {
  motors[g_joint_calibration[2*side].motor_id-1].joint_angle_rad=q[1];
  motors[g_joint_calibration[2*side+1].motor_id-1].joint_angle_rad=q[0];
 }
}
int main(void) {
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);remote_ok=remote_fresh=1;imu=(ImuSample){0};
 remote_sample.frame.channel[4]=306;step();stopped();
 assert(g_lmpc_startup_trace.count==0);
 imu.attitude_deg[BODY_PITCH_AXIS]=-4;
 rearm();assert(g_robot_control.status==1);
 const float first_swing_limit=ROBOT_HANDOVER_SWING_LIMIT_NM*(TEST_CONTROL_MS*.001f/ROBOT_STARTUP_RAMP_S);
 assert(g_balance.leg_scale==1.0f && fabsf(g_lmpc.input_limits_nm[1]-first_swing_limit)<1e-6f);
 assert(fabsf(g_balance.torque_nm[1])<=first_swing_limit+1e-6f);
 assert(g_lmpc_startup_trace.count==1 && g_lmpc_startup_trace.rows[0].active);
 assert(g_lmpc_startup_trace.rows[0].phase==ROBOT_STARTUP_RAMP);
 for(unsigned side=0;side<2;++side) {
  assert(fabsf(g_lmpc_startup_trace.rows[0].local_tp_nm[side])<1e-6f);
  assert(fabsf(g_lmpc_startup_trace.rows[0].leg_angle_rad[side]-g_lmpc_startup_trace.rows[0].angle_reference_rad[side])<1e-6f);
 }
 unsigned full_tp=0;
 for(unsigned k=0;k<160;++k) {
  step();assert(g_robot_control.status==1 && g_lmpc.status==1);
  assert(fabsf(g_balance.torque_nm[0])<=WHEEL_TORQUE_LIMIT_NM+1e-6f &&
         fabsf(g_balance.torque_nm[1])<=ROBOT_HANDOVER_SWING_LIMIT_NM+1e-6f);
  for(unsigned j=0;j<4;++j)assert(fabsf(g_dual_hold.joint_torque_nm[j])<=.680001f);
  if(fabsf(g_balance.torque_nm[1])>.0041f)full_tp=1;
 }
 assert(full_tp && g_lmpc_startup_trace.count==LMPC_STARTUP_TRACE_ROWS);
 assert(fabsf(g_lmpc.input_limits_nm[1]-ROBOT_HANDOVER_SWING_LIMIT_NM)<1e-6f);
 uint32_t first_tick=g_lmpc_startup_trace.rows[0].tick_ms;
 for(unsigned k=0;k<30;++k)step();
 assert(g_lmpc_startup_trace.rows[0].tick_ms==first_tick);
 /* Either leg can invalidate the region even if the mean is still small.
    Includes the actual mean rearward leg pose (~156 degrees) from 10706. */
 imu.attitude_deg[BODY_PITCH_AXIS]=0;pose(2.72f);step();stopped();
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_MODEL_REGION);
 assert(g_lmpc_startup_trace.fault_valid && !g_lmpc_startup_trace.fault_row.active);
 assert(g_lmpc_startup_trace.fault_row.fault==ROBOT_FAULT_MODEL_REGION);
 assert(g_lmpc_startup_trace.fault_row.phase==ROBOT_STARTUP_BALANCE);
 assert(fabsf(g_lmpc_startup_trace.fault_row.leg_angle_rad[0]-2.72f)<.0001f);
 assert(g_lmpc_startup_trace.rows[0].tick_ms==first_tick);
 axial_feedback(.07f,0);step();stopped(); /* Upper cannot auto-rearm. */
 rearm();assert(g_robot_control.status==1 && g_lmpc_startup_trace.count==1);
 assert(!g_lmpc_startup_trace.fault_valid);
 uint32_t episode=g_lmpc_startup_trace.episode;
 /* Body-angle guard runs before output; both positive and negative limits. */
 for(int sign=-1;sign<=1;sign+=2) {
  imu.attitude_deg[BODY_PITCH_AXIS]=sign*16;step();stopped();
  assert(g_robot_control.last_fault.reason==ROBOT_FAULT_MODEL_REGION);
  imu.attitude_deg[BODY_PITCH_AXIS]=0;step();stopped();rearm();assert(g_robot_control.status==1);
 }
 assert(g_lmpc_startup_trace.episode==episode+2);
 /* A 16-degree relative leg is allowed on a level body. With another
    10 degrees of body pitch, that leg alone exceeds 25 degrees in world
    coordinates while the mean and the other two guards remain in range. */
 for(int sign=-1;sign<=1;sign+=2) {
  float angle=1.57079632679f+sign*16.0f*.01745329252f,q[2];
  assert(leg_inverse(.03f+.07f*cosf(angle),.07f*sinf(angle),1.57f,1.57f,q));
  motors[g_joint_calibration[0].motor_id-1].joint_angle_rad=q[1];
  motors[g_joint_calibration[1].motor_id-1].joint_angle_rad=q[0];
  step();assert(g_robot_control.status==1);
  imu.attitude_deg[BODY_PITCH_AXIS]=BODY_PITCH_DIRECTION*sign*10;
  step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_MODEL_REGION);
  assert(fabsf(g_lmpc_startup_trace.fault_row.state[0])<LMPC_MAX_THETA_RAD);
  imu.attitude_deg[BODY_PITCH_AXIS]=0;
  axial_feedback(.07f,0);step();stopped();rearm();assert(g_robot_control.status==1);
 }
 remote_sample.frame.channel[4]=1000;step();stopped();
 uint32_t count=g_lmpc_startup_trace.count;
 for(unsigned k=0;k<10;++k)step();assert(g_lmpc_startup_trace.count==count);
 puts("PASS: restored Tp budget with startup ramp; genuine task/CAN output caps; first-frame pose hold; prefix/fault capture; body/individual-leg both-sign region stops and physical off/rearm.");
}
'''
with tempfile.TemporaryDirectory(prefix='lmpc_leg_recovery_') as directory:
 tmp=Path(directory)
 (tmp/'runtime.h').write_text((ROOT/'tests/runtime.h.in').read_text())
 for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):(tmp/name).write_text('#include "runtime.h"\n')
 (tmp/'test.c').write_text((ROOT/'tests/integration_fixture.c.in').read_text()+checks)
 flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function','-DLMPC_HOST_TEST','-DMOTOR_COMMAND_TX_ENABLED=1']
 for path in (tmp,ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',ROOT/'App/Protocol/Inc',ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',ROOT/'tests/support/wheel_leg/Inc'):
  flags+=['-I',str(path)]
 exe=tmp/'test.exe';subprocess.run(flags+[str(tmp/'test.c'),*[str(ROOT/p) for p in sources],'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
