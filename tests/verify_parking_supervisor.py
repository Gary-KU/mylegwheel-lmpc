"""Exercise parking adaptation and damping through the actual task/CAN owner."""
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
#include "lmpc_control.h"
static void rearm(void) {remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;step();}
static void speed(float value) {
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-value/WHEEL_RADIUS_M;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=value/WHEEL_RADIUS_M;
}
static void pose(float angle) {
 float q[2];assert(leg_inverse(.03f+.07f*cosf(angle),.07f*sinf(angle),1.57f,1.57f,q));
 for(unsigned side=0;side<2;++side) {
  motors[g_joint_calibration[2*side].motor_id-1].joint_angle_rad=q[1];
  motors[g_joint_calibration[2*side+1].motor_id-1].joint_angle_rad=q[0];
 }
}
static void stopped(void) {
 assert(!g_robot_control.enable && !g_balance.enable);
 assert(g_balance.parking_lean_rad==0 && !g_balance.parking_lean_learning);
 assert(g_balance.parking_damping_torque_nm==0 && !g_balance.parking_damping_active);
 assert(g_lmpc_control.mode==0);
 for(unsigned i=0;i<8;++i)assert(g_dual_hold.voltage_mv[i]==0);
}
int main(void) {
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 assert(!g_balance.parking_lean_enable && g_balance.parking_damping_gain_nm_per_m_s==0);
 /* Optional legacy paths remain selectable for diagnostics. */
 g_balance.parking_lean_enable=1;
 g_balance.parking_damping_gain_nm_per_m_s=.010f;
 axial_feedback(.07f,0);remote_ok=remote_fresh=1;
 remote_sample.frame.channel[4]=1000;step();rearm();
 for(unsigned i=0;i<140;++i)step();
 assert(g_robot_control.status==1 && g_balance.position_locked);
 const float goal=g_balance.parking_target_m;
 speed(.04f);float previous[2]={g_balance.torque_nm[0],g_balance.torque_nm[1]};
 for(unsigned i=0;i<700;++i) {
  step();assert(g_robot_control.status==1);
  assert(g_balance.parking_target_m==goal);
  assert(fabsf(g_balance.state[2]-g_balance.reference[2])<=.100001f);
  assert(fabsf(g_balance.parking_damping_torque_nm+.0004f)<1e-7f);
  assert(fabsf(g_balance.reference[0]-g_balance.parking_lean_rad)<1e-7f);
  for(unsigned s=0;s<2;++s)
   assert(fabsf(g_dual_hold.angle_reference_rad[s]-LEG_DEFAULT_ANGLE_TARGET_RAD-
       g_balance.parking_lean_rad)<.00001f);
  for(unsigned j=0;j<2;++j) {
   assert(fabsf(g_balance.torque_nm[j])<=(j?.02f:.03f)+1e-6f);
   assert(fabsf(g_balance.torque_nm[j]-previous[j])<=(j?.002f:.003f)+1e-6f);
   previous[j]=g_balance.torque_nm[j];
  }
 }
 assert(g_balance.parking_lean_learning && g_balance.parking_lean_rad<-.002f);
 /* Numerical mode changes preserve both the learned pose and real goal.
    Common damping still passes through the selector's final slew bounds. */
 float lean=g_balance.parking_lean_rad;LMPC_TestBudget=50;
 for(unsigned i=0;i<25;++i) {
  step();assert(g_robot_control.status==1 && g_lmpc_control.mode==LMPC_CONTROL_LQR);
  assert(g_balance.parking_target_m==goal && g_balance.parking_lean_rad<=lean);
  for(unsigned j=0;j<2;++j) {
   assert(fabsf(g_balance.torque_nm[j]-previous[j])<=(j?.002f:.003f)+1e-6f);
   previous[j]=g_balance.torque_nm[j];
  }
 }
 /* Learning gates pause the integrator without moving the goal or zeroing
    an already learned correction. Higher speed does not stop balance. */
 speed(.26f);lean=g_balance.parking_lean_rad;
 for(unsigned i=0;i<20;++i) {step();assert(g_robot_control.status==1);
  assert(!g_balance.parking_lean_learning && g_balance.parking_lean_rad==lean);
  assert(fabsf(g_balance.parking_damping_torque_nm+.0015f)<1e-7f);}
 speed(-.26f);step();assert(fabsf(g_balance.parking_damping_torque_nm-.0015f)<1e-7f);
 /* Servo-followed pose exercises the integrator cap in the real task.
    Keep odometry speed low enough for healthy feedback and no cap freeze. */
 speed(.08f);LMPC_TestBudget=0;
 for(unsigned i=0;i<4000;++i) {
  pose(LEG_DEFAULT_ANGLE_TARGET_RAD+g_balance.parking_lean_rad);
  float before=g_balance.parking_lean_rad;
  step();assert(g_robot_control.status==1);
  assert(fabsf(g_balance.parking_lean_rad)<=BALANCE_PARKING_LEAN_LIMIT_RAD+1e-7f);
  assert(fabsf(g_balance.parking_lean_rad-before)<=BALANCE_PARKING_LEAN_RATE_RAD_S*.005f+1e-7f);
 }
 assert(fabsf(g_balance.parking_lean_rad+BALANCE_PARKING_LEAN_LIMIT_RAD)<1e-5f);
 remote_sample.frame.channel[4]=1000;step();stopped();
 axial_feedback(.07f,0);speed(0);rearm();assert(g_balance.parking_lean_rad==0);
 g_balance.parking_lean_gain_rad_per_m=.051f;step();stopped();
 g_balance.parking_lean_gain_rad_per_m=.05f;rearm();assert(g_robot_control.status==1);
 g_balance.parking_damping_gain_nm_per_m_s=NAN;step();stopped();
 puts("PASS: actual parking goal/error bound, signed/capped damping and selector slew, shared LMPC/local-PD lean, learning gates/rate/cap, preserved numerical fallback, stop reset/invalid parameter zero CAN.");
}
'''
with tempfile.TemporaryDirectory(prefix='lmpc_parking_') as directory:
    tmp=Path(directory);(tmp/'runtime.h').write_text((ROOT/'tests/runtime.h.in').read_text())
    for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):
        (tmp/name).write_text('#include "runtime.h"\n')
    (tmp/'test.c').write_text((ROOT/'tests/integration_fixture.c.in').read_text()+checks)
    flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',
           '-DLMPC_HOST_TEST','-DMOTOR_COMMAND_TX_ENABLED=1']
    for path in (tmp,ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',ROOT/'App/Protocol/Inc',
                 ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',ROOT/'tests/support/wheel_leg/Inc'):
        flags+=['-I',str(path)]
    exe=tmp/'test.exe'
    subprocess.run(flags+[str(tmp/'test.c'),*[str(ROOT/p) for p in sources],'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
