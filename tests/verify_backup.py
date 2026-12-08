"""Real solver/task/CAN tests for timeout fallback, sustained recovery and safety stops."""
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
static void stopped(void) {
 assert(!g_robot_control.enable && !g_balance.enable && !g_dual_hold.enable);
 assert(g_lmpc_control.mode==LMPC_CONTROL_OFF);
 for(unsigned i=0;i<8;++i)assert(g_dual_hold.voltage_mv[i]==0);
 for(unsigned i=0;i<16;++i)assert(((uint8_t*)data)[i]==0);
}
static void rearm(void) {remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;step();}
static void active_step(float previous[2],float goal) {
 step();
 assert(g_robot_control.enable && g_robot_control.status==1);
 assert(g_balance.position_locked && g_balance.parking_target_m==goal);
 for(unsigned i=0;i<2;++i) {
  float limit=i?.02f:.03f,rate=i?.002f:.003f;
  assert(isfinite(g_balance.torque_nm[i]));
  assert(fabsf(g_balance.torque_nm[i])<=limit+1e-6f);
  assert(fabsf(g_balance.torque_nm[i]-previous[i])<=rate+1e-6f);
  previous[i]=g_balance.torque_nm[i];
 }
 for(unsigned j=0;j<4;++j)assert(fabsf(g_dual_hold.joint_torque_nm[j])<=.680001f);
 assert(abs(g_wheel_output.voltage_mv[0])<=6000 && abs(g_wheel_output.voltage_mv[1])<=6000);
}
int main(void) {
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);remote_ok=remote_fresh=1;imu=(ImuSample){0};
 remote_sample.frame.channel[4]=306;step();stopped();rearm();
 for(unsigned k=0;k<140;++k)step();
 assert(g_lmpc_control.mode==LMPC_CONTROL_MPC && g_robot_control.status==1);
 const float goal=g_balance.parking_target_m;unsigned old_faults=g_robot_control.last_fault.count;
 imu.attitude_deg[BODY_PITCH_AXIS]=-4;
 for(unsigned k=0;k<10;++k)step();
 float previous[2]={g_balance.torque_nm[0],g_balance.torque_nm[1]};
 LMPC_TestBudget=50;active_step(previous,goal);
 assert(g_lmpc.status==4 && g_lmpc_control.mode==LMPC_CONTROL_LQR);
 assert(g_lmpc_control.fallback_events==1 && g_robot_control.last_fault.count==old_faults);
 uint32_t before=g_lmpc.solves,trace_before=g_balance_trace.sequence;
 /* Persistent timeout does not silently switch the whole machine off.
    Re-probe at 20 ms rather than spending 4 ms in every 5 ms cycle. */
 for(unsigned k=0;k<200;++k)active_step(previous,goal);
 assert(g_lmpc.solves-before==50);
 assert(g_lmpc_control.fallback_events==1 && g_lmpc_control.skipped_probes>=150);
 assert(g_balance_trace.sequence>trace_before && g_robot_control.last_fault.count==old_faults);
 assert(fabsf(g_wheel_output.applied_torque_nm)>.001f);
 /* The backup recomputes from feedback: change pitch to the opposite side
    and verify the selected wheel command follows rather than staying old. */
 float old_wheel=g_balance.torque_nm[0];imu.attitude_deg[BODY_PITCH_AXIS]=4;
 for(unsigned k=0;k<20;++k)active_step(previous,goal);
 assert(old_wheel*g_balance.torque_nm[0]<0);
 /* Three good probes are insufficient; a new failure resets the streak. */
 LMPC_TestBudget=0;
 for(unsigned k=0;k<12;++k)active_step(previous,goal);
 assert(g_lmpc_control.mode==LMPC_CONTROL_LQR && g_lmpc_control.consecutive_good==3);
 LMPC_TestBudget=50;
 for(unsigned k=0;k<4;++k)active_step(previous,goal);
 assert(g_lmpc_control.mode==LMPC_CONTROL_LQR && !g_lmpc_control.consecutive_good);
 /* Ten good probes -> blend; later failure returns to fresh LQR with
    both torque slew constraints retained. */
 LMPC_TestBudget=0;unsigned saw_blend=0;
 for(unsigned k=0;k<40;++k) {
  active_step(previous,goal);
  if(g_lmpc_control.mode==LMPC_CONTROL_BLEND)saw_blend=1;
 }
 assert(saw_blend && g_lmpc_control.mode==LMPC_CONTROL_BLEND);
 assert(g_lmpc_control.blend==0);
 for(unsigned k=0;k<3;++k)active_step(previous,goal);
 LMPC_TestBudget=50;active_step(previous,goal);
 assert(g_lmpc_control.mode==LMPC_CONTROL_LQR && g_lmpc_control.fallback_events==2);
 LMPC_TestBudget=0;saw_blend=0;
 for(unsigned k=0;k<80;++k) {
  active_step(previous,goal);
  if(g_lmpc_control.mode==LMPC_CONTROL_BLEND)saw_blend=1;
 }
 assert(saw_blend && g_lmpc_control.mode==LMPC_CONTROL_MPC && g_lmpc_control.recoveries==1);
 /* Hard limit reduction overrides the old command and never gets hidden
    by the selector's remembered input. */
 LMPC_TestBudget=50;active_step(previous,goal);
 g_balance.wheel_scale=.1f;g_balance.leg_scale=.1f;step();
 assert(g_robot_control.status==1 && fabsf(g_balance.torque_nm[0])<=.003001f && fabsf(g_balance.torque_nm[1])<=.002001f);
 /* Safety stops have higher priority than backup mode. Debug mirror edits
    cannot re-enable a controller or bypass these checks. */
 g_lmpc_control.mode=LMPC_CONTROL_MPC;
 remote_ok=0;step();stopped();remote_ok=1;LMPC_TestBudget=0;
 g_balance.wheel_scale=g_balance.leg_scale=1;imu.attitude_deg[BODY_PITCH_AXIS]=0;
 step();stopped();rearm();assert(g_robot_control.status==1);
 LMPC_TestBudget=50;step();assert(g_lmpc_control.mode==LMPC_CONTROL_LQR);
 motors[JOINT_LF_CAN_ID-1].online=0;step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_FEEDBACK);
 motors[JOINT_LF_CAN_ID-1].online=1;LMPC_TestBudget=0;rearm();assert(g_robot_control.status==1);
 LMPC_TestBudget=50;step();assert(g_lmpc_control.mode==LMPC_CONTROL_LQR);
 fail_at=calls+1;step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_TX);
 fail_at=0;LMPC_TestBudget=0;rearm();assert(g_robot_control.status==1);
 LMPC_TestBudget=50;step();g_robot_control.feedback_only=1;step();stopped();
 g_robot_control.feedback_only=0;LMPC_TestBudget=0;step();stopped();rearm();assert(g_robot_control.status==1);
 LMPC_TestBudget=50;step();assert(g_lmpc_control.mode==LMPC_CONTROL_LQR);
 imu.attitude_deg[BODY_PITCH_AXIS]=16;step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_MODEL_REGION);
 imu.attitude_deg[BODY_PITCH_AXIS]=0;LMPC_TestBudget=0;rearm();assert(g_robot_control.status==1);
 LMPC_TestBudget=50;step();temperature_auto=0;CpuTemperature_Record(now,1,80,3300);step();stopped();
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_CPU_OVERTEMP);
 puts("PASS: real deadline rejection -> fresh bounded LQR; 1 s persistent failure; 20 ms probing; recovery hysteresis/blend/refailure; fixed parking; limits; radio/feedback/CAN/read-only/region/thermal stops retain priority.");
}
'''
with tempfile.TemporaryDirectory(prefix='lmpc_backup_') as directory:
 tmp=Path(directory);(tmp/'runtime.h').write_text((ROOT/'tests/runtime.h.in').read_text())
 for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):(tmp/name).write_text('#include "runtime.h"\n')
 (tmp/'test.c').write_text((ROOT/'tests/integration_fixture.c.in').read_text()+checks)
 flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function','-DLMPC_HOST_TEST','-DMOTOR_COMMAND_TX_ENABLED=1']
 for path in (tmp,ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',ROOT/'App/Protocol/Inc',ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',ROOT/'tests/support/wheel_leg/Inc'):
  flags+=['-I',str(path)]
 exe=tmp/'test.exe';subprocess.run(flags+[str(tmp/'test.c'),*[str(ROOT/p) for p in sources],'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
