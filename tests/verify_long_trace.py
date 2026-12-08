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
static void speed(float value) {
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-value/WHEEL_RADIUS_M;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=value/WHEEL_RADIUS_M;
}
int main(void) {
 /* This fixture exercises the optional learner, disabled by default. */
 g_balance.parking_lean_enable=1;
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);remote_ok=remote_fresh=1;
 remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;
 unsigned captured=0,learning=0,blocked=0,phase_mask=0;
 for(unsigned i=0;i<12000;++i) {
  speed(i<1000?.3f:i<6000?.04f:0);
  unsigned old=g_balance_trace.sequence;step();assert(g_robot_control.enable);
  if(g_balance_trace.sequence!=old) {
   ++captured;unsigned index=(g_balance_trace.next+WHEEL_BALANCE_TRACE_ROWS-1)%WHEEL_BALANCE_TRACE_ROWS;
   WheelBalanceTraceRow r=g_balance_trace.rows[index];
   assert(r.tick_ms==now && r.parking_lean_rad==g_balance.parking_lean_rad);
   assert(r.parking_filtered_speed_m_s==g_balance.parking_lean_filtered_speed_m_s);
   assert(((r.flags>>16)&1)==g_balance.parking_lean_learning);
   assert((r.flags>>24)==g_parking_learning_debug.gate_mask);
   learning+=(r.flags>>16)&1;blocked+=(r.flags>>24)!=0;phase_mask|=1U<<((r.flags>>8)&255);
  }
 }
 assert(captured==600 && learning>0 && blocked>0 && (phase_mask&(1U<<3)));
 assert(g_balance_trace.count==512);
 unsigned first=g_balance_trace.next;
 for(unsigned i=1;i<512;++i) {
  unsigned prev=(first+i-1)%512,index=(first+i)%512;
  assert(g_balance_trace.rows[index].tick_ms-g_balance_trace.rows[prev].tick_ms==100);
 }
 WheelBalanceTraceDebug saved=g_balance_trace;
 remote_sample.frame.channel[4]=1000;for(unsigned i=0;i<40;++i)step();
 assert(!g_robot_control.enable && !memcmp((const void*)&g_balance_trace,&saved,sizeof saved));
 remote_sample.frame.channel[4]=306;step();
 assert(g_balance_trace.count==1 && g_balance_trace.next==1 && g_balance_trace.rows[0].tick_ms==now);
 puts("PASS: 60 s task run; 100 ms samples, 51.2 s ring wrap, exact lean/gate fields, disarm freezes and rearm resets.");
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
