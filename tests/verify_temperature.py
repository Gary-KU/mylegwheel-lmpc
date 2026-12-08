"""Factory-calibration conversion, thermal latch and actual actuator/CAN isolation."""
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[1]
policy=r'''
#include "runtime.h"
#include "cpu_temperature.h"
#include <stdio.h>
#include <math.h>
unsigned critical;
static uint32_t now;
uint32_t HAL_GetTick(void) {return now;}
static void sample(uint32_t tick,float temperature) {now=tick;CpuTemperature_Record(now,1,temperature,3300);}
static void cool(uint32_t start) {for(unsigned i=0;i<=20;++i) sample(start+100*i,65);}
int main(void) {
 float temperature=0,vdda=0;
 /* H723: 12-bit factory values and 12-bit ADC3, at 3.3 V calibration. */
 assert(CpuTemperature_Convert(1000,1500,1000,2000,1500,&temperature,&vdda));
 assert(fabsf(temperature-30)<.001f && fabsf(vdda-3300)<.01f);
 assert(CpuTemperature_Convert(1600,1800,1000,2000,1500,&temperature,&vdda));
 assert(fabsf(temperature-63.333333f)<.001f && fabsf(vdda-2750)<.01f);
 assert(CpuTemperature_Convert(2000,1500,1000,2000,1500,&temperature,&vdda)==0); /* 130 C exceeds validity envelope */
 assert(!CpuTemperature_Convert(0,1500,1000,2000,1500,&temperature,&vdda));
 assert(!CpuTemperature_Convert(1200,0,1000,2000,1500,&temperature,&vdda));
 assert(!CpuTemperature_Convert(1200,1500,1000,65535,1500,&temperature,&vdda));
 assert(!CpuTemperature_Convert(1200,1500,1000,750,1500,&temperature,&vdda));
 assert(!CpuTemperature_Convert(NAN,1500,1000,2000,1500,&temperature,&vdda));
 assert(!CpuTemperature_Convert(1200,1500,16000,32000,24000,&temperature,&vdda));
 /* Regression: live board values read without halt/write/reset on 2026-10-07. */
 assert(CpuTemperature_Convert(778,1481,769,1015,1513,&temperature,&vdda));
 assert(fabsf(temperature-40.491976966f)<.001f && fabsf(vdda-3371.303174f)<.01f);
 assert(CpuTemperature_Convert(769,1513,769,1015,1513,&temperature,&vdda));
 assert(fabsf(temperature-30)<.001f && fabsf(vdda-3300)<.01f);
 /* Factory-temperature endpoints independent of temperature validity ceiling. */
 assert(CpuTemperature_Convert(978.1f,1513,769,1015,1513,&temperature,&vdda));
 assert(fabsf(temperature-115)<.001f);
 assert(!CpuTemperature_OutputAllowed());
 sample(100,69.99f);assert(g_cpu_temperature.status==1 && CpuTemperature_OutputAllowed());
 sample(200,70);assert(g_cpu_temperature.status==2 && CpuTemperature_OutputAllowed());
 sample(300,80);assert(g_cpu_temperature.status==3 && !CpuTemperature_OutputAllowed());
 g_cpu_temperature.status=1;g_cpu_temperature.valid=1;g_cpu_temperature.latched=0;
 assert(!CpuTemperature_OutputAllowed()); /* Watch mirror cannot bypass private latch. */
 g_cpu_temperature.clear_request=1;CpuTemperature_Tick(now,0);
 assert(!CpuTemperature_OutputAllowed() && !g_cpu_temperature.clear_request);
 cool(400);assert(g_cpu_temperature.cool_ready && !CpuTemperature_OutputAllowed());
 CpuTemperature_Tick(now,0);assert(!CpuTemperature_OutputAllowed());
 CpuTemperature_Tick(now,1);assert(CpuTemperature_OutputAllowed());
 now+=500;assert(!CpuTemperature_OutputAllowed());
 CpuTemperature_Tick(now,1);assert(g_cpu_temperature.status==4 && !CpuTemperature_OutputAllowed());
 cool(now+100);assert(g_cpu_temperature.cool_ready);
 g_cpu_temperature.clear_request=1;CpuTemperature_Tick(now,0);assert(CpuTemperature_OutputAllowed());
 sample(now+100,80);cool(now+100);
 sample(now+100,66);assert(!g_cpu_temperature.cool_ready);
 sample(now+100,65);now+=501;sample(now,65);
 assert(!g_cpu_temperature.cool_ready && !CpuTemperature_OutputAllowed()); /* Missing sample breaks cooling. */
 cool(now+100);CpuTemperature_Tick(now,1);assert(CpuTemperature_OutputAllowed());
 CpuTemperature_Record(now,0,40,3300);assert(!CpuTemperature_OutputAllowed() && g_cpu_temperature.status==4);
 /* Timestamp wrapping cannot make old data fresh. */
 cool(0xfffff800U);CpuTemperature_Tick(now,1);assert(CpuTemperature_OutputAllowed());
 now+=500;assert(!CpuTemperature_OutputAllowed());
 puts("PASS: VDDA-compensated H723 calibration; 70/80/65 boundaries; stale/invalid fail closed; cooling dwell/manual acknowledgement; Watch bypass and tick wrap.");
}
'''
integration=r'''
#include "lmpc.h"
static void zero(void) {
 assert(!g_robot_control.enable && !g_balance.enable && !g_dual_hold.enable && !g_wheel_test.enable);
 assert(!current_mask);
 for(unsigned i=0;i<16;++i)assert(((uint8_t*)data)[i]==0);
}
int main(void) {
 for(unsigned i=0;i<8;++i)motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);remote_ok=remote_fresh=1;
 remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;step();
 assert(g_robot_control.enable && current_mask==MOTOR_FOC_NODE_MASK);
 temperature_auto=0;CpuTemperature_Record(now,1,80,3300);step();zero();
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_CPU_OVERTEMP);
 unsigned faults=g_robot_control.last_fault.count;
 g_robot_control.enable=g_balance.enable=g_dual_hold.enable=g_wheel_test.enable=1;step();zero();
 assert(g_robot_control.last_fault.count==faults);
 int16_t forged[8]={6000,-6000,3000,1000,2000,-1000,1,-1};
 const unsigned calls_before=calls;
 assert(MotorCommand_SendVoltages(forged)==0 && calls==calls_before);
 for(unsigned i=0;i<16;++i)assert(((uint8_t*)data)[i]==0);
 /* Cool while upper remains on: no restart, even when recovery dwell finishes. */
 for(unsigned i=0;i<420;++i){CpuTemperature_Record(now,1,60,3300);step();zero();}
 assert(g_cpu_temperature.cool_ready && g_cpu_temperature.latched);
 remote_sample.frame.channel[4]=1000;step();zero();assert(!g_cpu_temperature.latched);
 step();zero();remote_sample.frame.channel[4]=306;step();assert(g_robot_control.enable && current_mask==MOTOR_FOC_NODE_MASK);
 now+=CPU_TEMP_STALE_MS;step();zero();assert(g_cpu_temperature.status==4);
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_CPU_TEMP_SENSOR);
 puts("PASS: active A1 group task clears all six torque commands on thermal trip; legacy voltage calls queue no frames; hostile enables cannot bypass; physical CH5 rearm and stale feedback stop.");
}
'''
sources=['App/Services/Src/cpu_temperature.c','App/Tasks/Src/wheel_leg_task.c',
 'App/Services/Src/motor_command.c','Control/WheelLeg/Src/lqr_k.c','Control/WheelLeg/Src/leg_pos.c',
 'Control/LMPC/Src/lmpc.c','Control/LMPC/Src/lmpc_tables.c','Control/LMPC/Src/lmpc_control.c','App/Protocol/Src/robot_motion_command.c',
 'tests/support/wheel_leg/Src/wheel_leg_control.c','tests/support/wheel_leg/Src/leg_trajectory.c']
with tempfile.TemporaryDirectory(prefix='lmpc_temperature_') as directory:
    tmp=Path(directory)
    runtime=(ROOT/'tests/runtime.h.in').read_text()
    (tmp/'runtime.h').write_text(runtime.replace("#define HAL_OK 0", "typedef int HAL_StatusTypeDef;\n#define HAL_OK 0"))
    for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):
        (tmp/name).write_text('#include "runtime.h"\n')
    flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',
           '-DLMPC_HOST_TEST','-DMYLEGWHEEL_A1_CURRENT=1','-DMOTOR_FOC_GROUP_CURRENT=1',
           '-DMOTOR_COMMAND_TX_ENABLED=1']
    for path in (tmp,ROOT/'BSP/Peripherals/Inc',ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',ROOT/'App/Protocol/Inc',
                 ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',ROOT/'tests/support/wheel_leg/Inc'):
        flags+=['-I',str(path)]
    for name,text,units in [('policy',policy,[sources[0]]),
                          ('integration',(ROOT/'tests/integration_fixture.c.in').read_text()+integration,sources)]:
        source=tmp/(name+'.c');source.write_text(text)
        exe=tmp/(name+'.exe')
        subprocess.run(flags+[str(source),*[str(ROOT/p) for p in units],'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
