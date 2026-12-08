"""Execute the actual read-only and shadow tasks with the group CAN transport disabled for TX."""
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[1]
checks=r'''
#include "lmpc_shadow.h"
#include "lmpc.h"
static void stationary_feedback(void) {
 float q[2];
 assert(leg_inverse(.03f,.07f,1.57f,1.57f,q));
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 for(unsigned side=0;side<2;++side) {
  motors[g_joint_calibration[2*side].motor_id-1].joint_angle_rad=q[1];
  motors[g_joint_calibration[2*side+1].motor_id-1].joint_angle_rad=q[0];
 }
}
static void quiet_transport(void) {
 assert(g_wheel_leg.period_ms==5 && !calls && !current_mask);
}
static void probe_direct_outputs(void) {
 const int16_t voltage[8]={32767,-32768,15000,-15000,6000,-6000,333,444};
 const float torque[8]={1,-1,2,-2,3,-3,4,-4};
 assert(MotorCommand_SendVoltages(voltage)==0);
 assert(MotorCommand_SendOutputs(voltage,torque,MOTOR_FOC_NODE_MASK)==0);
 quiet_transport();
}
#if LMPC_SHADOW_BUILD
static void zero(void) {
 quiet_transport();
 assert(!g_robot_control.enable && !g_balance.enable && !g_dual_hold.enable && !g_wheel_test.enable);
 assert(g_robot_control.feedback_only==1);
 for(unsigned i=0;i<8;++i) {
  assert(g_dual_hold.voltage_mv[i]==0);
  assert(data[i/4][2*(i%4)]==0 && data[i/4][2*(i%4)+1]==0);
 }
}
int main(void) {
 assert(g_lmpc_shadow.input_mode==1);
 g_lmpc_shadow.input_mode=2;g_lmpc_shadow.cold_start=1;
 step();zero();assert(g_lmpc_shadow.input_mode==2 && g_lmpc_shadow.cold_start==1);
 g_lmpc_shadow.input_mode=1;g_lmpc_shadow.cold_start=0;g_lmpc_shadow.attempts=0;
 for(unsigned i=0;i<20;++i) {step();zero();assert(g_lmpc_shadow.attempts==i+1);assert(g_lmpc_shadow.solve_status==1);}
 assert(g_lmpc.solves>=20 && g_lmpc_shadow.iterations>0);
 assert(g_lmpc_shadow.candidate_nm[0]!=0 || g_lmpc_shadow.candidate_nm[1]!=0);
 /* Pretend Watch/CH5 are trying to arm every owner. Still run the solver. */
 remote_ok=remote_fresh=1;remote_sample.frame.channel[4]=306;
 for(unsigned i=0;i<6;++i) {
  g_robot_control.feedback_only=0;g_robot_control.enable=1;
  g_balance.enable=g_dual_hold.enable=g_wheel_test.enable=1;
  g_wheel_test.zero_request=1;step();zero();assert(g_lmpc_shadow.solve_status==1);
 }
 probe_direct_outputs();
 g_lmpc_shadow.input_mode=2;
 for(unsigned i=0;i<3;++i) {
  step();zero();assert(g_lmpc_shadow.solve_status==1 || g_lmpc_shadow.solve_status==3);
  assert(g_lmpc_shadow.iterations<=160);
  assert(fabsf(g_lmpc_shadow.candidate_nm[0])<=.003001f && fabsf(g_lmpc_shadow.candidate_nm[1])<=.002001f);
  if(g_lmpc_shadow.solve_status==3)assert(g_lmpc_shadow.iterations==160 && !g_lmpc_shadow.candidate_nm[0] && !g_lmpc_shadow.candidate_nm[1]);
 }
 g_lmpc_shadow.input_mode=0;uint32_t attempts=g_lmpc_shadow.attempts;
 step();zero();assert(!g_lmpc_shadow.input_valid && g_lmpc_shadow.attempts==attempts && g_lmpc_shadow.skipped);
 stationary_feedback();imu=(ImuSample){0};
 for(unsigned i=0;i<8;++i){step();zero();assert(g_lmpc_shadow.input_valid && g_lmpc_shadow.solve_status==1);}
 assert(g_lmpc_shadow.state[0]!=.004f); /* Actual geometry, not synthetic fallback. */
 motors[JOINT_LF_CAN_ID-1].online=0;step();zero();assert(!g_lmpc_shadow.input_valid);
 g_lmpc_shadow.input_mode=1;g_lmpc_shadow.cold_start=1;
 step();unsigned iterations=g_lmpc_shadow.iterations;
 for(unsigned i=0;i<6;++i){step();zero();assert(g_lmpc_shadow.iterations==iterations);}
 assert(!g_lmpc_shadow.zero_frames && !g_lmpc_shadow.zero_failures);
 temperature_auto=0;CpuTemperature_Record(now,1,80,3300);
 attempts=g_lmpc_shadow.attempts;
 step();zero();assert(g_lmpc_shadow.attempts==attempts && !g_lmpc_shadow.solve_us);
 for(unsigned i=0;i<420;++i) {CpuTemperature_Record(now,1,60,3300);step();zero();}
 assert(g_lmpc_shadow.attempts==attempts && g_cpu_temperature.cool_ready);
 g_cpu_temperature.clear_request=1;step();zero();assert(g_lmpc_shadow.attempts==attempts+1);
 puts("PASS: group CAN shadow solves at 5 ms, including real/stress/cold inputs; CH5, forged controls and direct output calls generate no CAN frames.");
}
#else
int main(void) {
 assert(g_robot_control.feedback_only==1U);
 stationary_feedback();remote_ok=remote_fresh=1;
 remote_sample.frame.channel[4]=1000;step();quiet_transport();
 remote_sample.frame.channel[4]=306;step();quiet_transport();
 assert(!g_robot_control.enable);
 g_robot_control.feedback_only=0;g_robot_control.enable=1;
 g_balance.enable=g_dual_hold.enable=g_wheel_test.enable=1;
 g_wheel_test.zero_request=1;step();quiet_transport();
 probe_direct_outputs();
 puts("PASS: group CAN read-only preserves 5 ms feedback; hostile controls and direct output calls generate no CAN frames.");
}
#endif
'''
sources=['App/Services/Src/cpu_temperature.c','App/Tasks/Src/wheel_leg_task.c','App/Services/Src/motor_command.c',
 'Control/WheelLeg/Src/lqr_k.c','Control/WheelLeg/Src/leg_pos.c',
         'Control/LMPC/Src/lmpc.c','Control/LMPC/Src/lmpc_tables.c','Control/LMPC/Src/lmpc_control.c','App/Protocol/Src/robot_motion_command.c',
 'tests/support/wheel_leg/Src/wheel_leg_control.c','tests/support/wheel_leg/Src/leg_trajectory.c']
with tempfile.TemporaryDirectory(prefix='lmpc_shadow_') as directory:
    tmp=Path(directory)
    runtime=(ROOT/'tests/runtime.h.in').read_text()
    (tmp/'runtime.h').write_text(runtime.replace("#define HAL_OK 0", "typedef int HAL_StatusTypeDef;\n#define HAL_OK 0"))
    for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):
        (tmp/name).write_text('#include "runtime.h"\n')
    (tmp/'test.c').write_text((ROOT/'tests/integration_fixture.c.in').read_text()+checks)
    flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',
           '-DLMPC_HOST_TEST','-DMYLEGWHEEL_A1_CURRENT=1','-DMOTOR_FOC_GROUP_CURRENT=1',
           '-DROBOT_DEFAULT_FEEDBACK_ONLY=1','-DMOTOR_COMMAND_TX_ENABLED=0']
    for path in (tmp,ROOT/'BSP/Peripherals/Inc',ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',
                 ROOT/'App/Protocol/Inc',ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',
                 ROOT/'tests/support/wheel_leg/Inc'):
        flags+=['-I',str(path)]
    for name,profile in [('read-only','-DROBOT_TELEMETRY_READ_ONLY_BUILD=1'),('shadow','-DLMPC_SHADOW_BUILD=1')]:
        exe=tmp/(name+'.exe')
        subprocess.run(flags+[profile,str(tmp/'test.c'),*[str(ROOT/p) for p in sources],'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
