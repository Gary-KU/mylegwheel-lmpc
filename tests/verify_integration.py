from pathlib import Path
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[1]
checks=r'''
#include "lmpc.h"
#include "lmpc_control.h"
static void stopped(void) {
 assert(!g_robot_control.enable && !g_dual_hold.enable && !g_balance.enable);
 for(unsigned i=0;i<8;++i) {if(g_dual_hold.voltage_mv[i]) fprintf(stderr,"stop tick=%u fault=%u status=%u slot=%u voltage=%d\n",now,g_robot_control.last_fault.reason,g_robot_control.status,i,g_dual_hold.voltage_mv[i]); assert(g_dual_hold.voltage_mv[i]==0); }
 assert(g_wheel_output.voltage_mv[0]==0 && g_wheel_output.voltage_mv[1]==0);
#if MYLEGWHEEL_A1_CURRENT
 assert(current_mask==0);
#endif
}
static void rearm(void) {remote_sample.frame.channel[4]=1000;step();remote_sample.frame.channel[4]=306;step();}
static void complete_standup(void) {
#if MYLEGWHEEL_A1_CURRENT
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE ||
        g_robot_control.startup_phase==ROBOT_STARTUP_RAMP);
 const uint32_t solves=g_lmpc.solves, failures=g_lmpc.failures;
 for(unsigned i=0;i<160 && g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE;++i) {
  assert(current_mask==0x77U && g_lmpc.solves==solves && g_lmpc.failures==failures);
  step();
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && current_mask==0x77U);
 for(unsigned i=0;i<150 && g_lmpc.solves==solves;++i) {
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && current_mask==0x77U);
  assert(!g_lmpc_motion.armed);
  step();
 }
 assert(g_lmpc.solves==solves+1U && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP);
#endif
}

int main(void) {
 for(unsigned i=0;i<8;++i) motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);imu=(ImuSample){0};remote_ok=remote_fresh=1;
 remote_sample.frame.channel[4]=306;step();stopped();
 assert(g_robot_control.remote_status==3);
 rearm();
 assert(g_robot_control.enable && g_robot_control.status==1);
#if MYLEGWHEEL_A1_CURRENT
 imu.attitude_deg[BODY_PITCH_AXIS]=10.5f;
 const MotorFeedback neutral_left_front=motors[JOINT_LF_CAN_ID-1];
 const MotorFeedback neutral_left_rear=motors[JOINT_LR_CAN_ID-1];
 axial_feedback(.064f,0);
 motors[JOINT_LF_CAN_ID-1]=neutral_left_front;
 motors[JOINT_LR_CAN_ID-1]=neutral_left_rear;
 float previous_wheel=shaft_nm[WHEEL_LEFT_CAN_ID-1];
 for(unsigned i=0;i<110;++i) {
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && current_mask==0x77U);
  assert(g_dual_hold.angle_hold_torque_nm[0]==0.0f && g_dual_hold.angle_hold_torque_nm[1]==0.0f);
  assert(fabsf(shaft_nm[WHEEL_LEFT_CAN_ID-1]-previous_wheel)<=.003001f);
  previous_wheel=shaft_nm[WHEEL_LEFT_CAN_ID-1];
  if(i==60) assert(fabsf(g_dual_hold.force_n[1]-g_dual_hold.force_n[0]-.75f)<.02f);
 }
 assert(g_dual_hold.force_n[1]-g_dual_hold.force_n[0]>.95f);
 assert(g_dual_hold.force_n[1]-g_dual_hold.force_n[0]<1.30f);
 axial_feedback(.07f,0);
 assert(fabsf(previous_wheel)>.01f && fabsf(previous_wheel)<=ROBOT_STANDUP_WHEEL_LIMIT_NM+1e-6f);
 assert(g_dual_hold.feedforward_n>8.9f);
 assert(g_robot_control.startup_settle_s==0.0f);
 const float startup_wheel_speeds[]={1.0f,20.0f,-20.0f,0.0f};
 for(unsigned i=0;i<4;++i) {
  motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=startup_wheel_speeds[i];
  motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-startup_wheel_speeds[i];
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && current_mask==0x77U);
  assert(g_balance.startup_wheel_damping_torque_nm==0.0f);
  assert(fabsf(g_balance.reference[4]-BALANCE_COM_DEFAULT_OFFSET_M/BALANCE_COM_HEIGHT_M)<1e-6f);
  assert(fabsf(shaft_nm[WHEEL_LEFT_CAN_ID-1]-previous_wheel)<=.003001f);
  previous_wheel=shaft_nm[WHEEL_LEFT_CAN_ID-1];
 }
 imu.attitude_deg[BODY_PITCH_AXIS]=0.0f;
 for(unsigned i=0;i<10;++i) { step();assert(current_mask==0x77U); }
 imu.attitude_deg[BODY_PITCH_AXIS]=10.5f;step();
 assert(g_robot_control.startup_settle_s==0.0f && current_mask==0x77U);
 imu.attitude_deg[BODY_PITCH_AXIS]=0.0f;
#endif
 complete_standup();
 for(unsigned i=0;i<320;++i) {
  step();assert(g_robot_control.enable && g_robot_control.status==1 && g_lmpc.status==1);
  const int handover=g_robot_control.startup_phase==ROBOT_STARTUP_RAMP;
  const float wheel_limit=handover ? ROBOT_STANDUP_WHEEL_LIMIT_NM :
      (MYLEGWHEEL_A1_CURRENT ? lmpc_limit[0] : WHEEL_TORQUE_LIMIT_NM);
  const float swing_limit=handover ? ROBOT_STANDUP_SWING_LIMIT_NM :
      (MYLEGWHEEL_A1_CURRENT ? lmpc_limit[1] : ROBOT_HANDOVER_SWING_LIMIT_NM);
  assert(fabsf(g_balance.torque_nm[0])<=wheel_limit+1e-6f);
  assert(fabsf(g_balance.torque_nm[1])<=swing_limit+1e-6f);
  for(unsigned j=0;j<4;++j) assert(fabsf(g_dual_hold.joint_torque_nm[j])<=.680001f);
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_balance.position_locked);
#if MYLEGWHEEL_A1_CURRENT
 MotorFeedback *front=&motors[JOINT_LF_CAN_ID-1], *rear=&motors[JOINT_LR_CAN_ID-1];
 MotorFeedback saved_front=*front, saved_rear=*rear;
 front->motor_id=JOINT_LF_CAN_ID;rear->motor_id=JOINT_LR_CAN_ID;
 front->protocol_a1=rear->protocol_a1=1;
 front->last_rx_ms=now+5;rear->last_rx_ms=now-1;
 front->age_ms=0;rear->age_ms=6;
 step();assert(g_robot_control.status==1 && g_wheel_leg.leg_valid[0]);
 front->last_rx_ms=now+5;rear->last_rx_ms=now-2;
 front->age_ms=0;rear->age_ms=7;
 front->fast_history_count=1;
 front->fast_history[0]=(MotorFastSample){.last_rx_ms=now,.angle_rad=front->joint_angle_rad};
 step();assert(g_robot_control.status==1 && g_wheel_leg.leg_valid[0]);
 *front=saved_front;*rear=saved_rear;
#endif
 assert(g_balance.wheel_scale==1.0f);
 /* Exercise the signed command through the real CAN owner while the
    active output path enforces its own wheel torque ceiling. */
 imu.attitude_deg[BODY_PITCH_AXIS]=MYLEGWHEEL_A1_CURRENT ? -8.0f : -4.0f;
 unsigned reached_full=0;
 for(unsigned k=0;k<20;++k) {
  step();assert(g_robot_control.status==1 && g_lmpc.status==1);
  assert(fabsf(g_wheel_output.applied_torque_nm)<=
         (MYLEGWHEEL_A1_CURRENT ? lmpc_limit[0] : WHEEL_TORQUE_LIMIT_NM)+1e-6f);
  assert(fabsf(g_balance.torque_nm[1])<=
      (MYLEGWHEEL_A1_CURRENT ? lmpc_limit[1] : ROBOT_HANDOVER_SWING_LIMIT_NM)+1e-6f);
  for(unsigned j=0;j<4;++j) assert(fabsf(g_dual_hold.joint_torque_nm[j])<=.680001f);
  const float exercised_budget=MYLEGWHEEL_A1_CURRENT ? ROBOT_HANDOVER_WHEEL_LIMIT_NM : .0211f;
  if(fabsf(g_wheel_output.applied_torque_nm)>exercised_budget)reached_full=1;
#if MYLEGWHEEL_A1_CURRENT
  assert(current_mask==0x77U);
  assert(shaft_nm[WHEEL_LEFT_CAN_ID-1]==g_wheel_output.applied_torque_nm);
  assert(shaft_nm[WHEEL_RIGHT_CAN_ID-1]==g_wheel_output.applied_torque_nm);
  for(unsigned j=0;j<4;++j) {
   assert(shaft_nm[g_joint_calibration[j].motor_id-1]==
          g_dual_hold.joint_torque_nm[j]/g_joint_calibration[j].ratio);
  }
#else
  for(unsigned side=0;side<2;++side) {
   float expected=1000*g_wheel_output.applied_torque_nm/g_wheel_output.torque_ratio_nm_per_v[side]*.7f;
   assert(fabsf(g_wheel_output.torque_voltage_mv[side]-expected)<.01f);
  }
#endif
 }
 assert(reached_full);imu.attitude_deg[BODY_PITCH_AXIS]=0;step();
 const float goal=g_balance.parking_target_m;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-.02f;motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=.02f;
 for(unsigned i=0;i<50;++i) {
  step();
  if(g_robot_control.status!=1) {
   fprintf(stderr,"recovery failure step=%u fault=%u solver=%u iter=%u reject=%u rho=%u length=%g\n",i,g_robot_control.last_fault.reason,g_lmpc.status,g_lmpc.iterations,g_lmpc.polish_reject_reason,g_lmpc.rho_mode,g_lmpc.input_length_m);
   for(unsigned j=0;j<6;++j)fprintf(stderr,"x%u=%g r=%g\n",j,g_lmpc.input_state[j],g_lmpc.input_reference[j]);
  }
  assert(g_robot_control.status==1);assert(g_balance.parking_target_m==goal);
 }
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 remote_sample.frame.channel[4]=1000;step();stopped();
 uint32_t sequence=g_balance_trace.sequence;for(unsigned i=0;i<8;++i)step();assert(g_balance_trace.sequence==sequence);
 rearm();assert(g_robot_control.status==1);
 motors[JOINT_LF_CAN_ID-1].online=0;step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_FEEDBACK);
 motors[JOINT_LF_CAN_ID-1].online=1;step();stopped();rearm();assert(g_robot_control.status==1);
 remote_ok=0;step();stopped();remote_ok=1;rearm();assert(g_robot_control.status==1);
 fail_at=calls+1;step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_TX);
 fail_at=0;rearm();complete_standup();assert(g_robot_control.status==1);
 /* A real solver deadline rejection must keep fresh bounded LQR running. */
 LMPC_TestBudget=50;
 step();assert(g_robot_control.enable && g_robot_control.status==1);
 assert(g_lmpc_control.mode==LMPC_CONTROL_LQR);
 assert(g_lmpc.status==4);
 LMPC_TestBudget=0;rearm();assert(g_robot_control.status==1);
#if MYLEGWHEEL_A1_CURRENT
 const float right_pose=1.36f;
 float right_q[2];
 assert(leg_inverse(.03f+.07f*cosf(right_pose),.07f*sinf(right_pose),1.57f,1.57f,right_q));
 motors[JOINT_RF_CAN_ID-1].joint_angle_rad=right_q[1];
 motors[JOINT_RR_CAN_ID-1].joint_angle_rad=right_q[0];
 /* A split beyond the handover gap must stay in LQR recovery. In A1,
  * the H7 request uses the current filtered differential rather than
  * carrying the old sign through a second torque slew. */
 for(unsigned i=0;i<70;++i) step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && current_mask==0x77U);
 assert(!(g_robot_control.startup_ready_mask&ROBOT_READY_GAP));
 assert(g_dual_hold.sync_torque_nm[1]>.08f && g_dual_hold.sync_torque_nm[0]<-.08f);
 const float opposite_pose=3.14159265359f-right_pose;
 assert(leg_inverse(.03f+.07f*cosf(opposite_pose),.07f*sinf(opposite_pose),1.57f,1.57f,right_q));
 motors[JOINT_RF_CAN_ID-1].joint_angle_rad=right_q[1];
 motors[JOINT_RR_CAN_ID-1].joint_angle_rad=right_q[0];
 for(unsigned i=0;i<2;++i) step();
 assert(g_dual_hold.sync_torque_nm[1]<-.04f && g_dual_hold.sync_torque_nm[0]>.04f);
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && current_mask==0x77U);
 remote_sample.frame.channel[4]=1000;step();stopped();
 assert(g_dual_hold.sync_torque_nm[0]==0 && g_dual_hold.sync_torque_nm[1]==0);
 axial_feedback(.07f,0);
 const float entry_pose=1.54f; /* Within the three-millimetre handover gap. */
 assert(leg_inverse(.03f+.07f*cosf(entry_pose),.07f*sinf(entry_pose),1.57f,1.57f,right_q));
 motors[JOINT_RF_CAN_ID-1].joint_angle_rad=right_q[1];
 motors[JOINT_RR_CAN_ID-1].joint_angle_rad=right_q[0];
 imu.attitude_deg[BODY_PITCH_AXIS]=2.5f; /* Inside the tighter handover attitude gate. */
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-1.0f;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=1.0f;
 rearm();
 assert(fabsf(g_balance.reference[0]-g_balance.state[0])<1e-6f);
 const float initial_goal=g_balance.parking_target_m;
 complete_standup();
 assert((g_robot_control.startup_ready_mask&ROBOT_READY_ALL)==ROBOT_READY_ALL);
 assert(fabsf(g_robot_control.wheel_forward_gap_m)<.003f);
 assert(g_robot_control.startup_elapsed_s>=.75f && g_robot_control.startup_elapsed_s<1.20f);
 const float handover_goal=g_balance.parking_target_m;
 assert(handover_goal==initial_goal);
 assert(fabsf(handover_goal-g_balance.state[2])>.01f);
 /* Reproduce drift while handover owns the wheel command, in both directions.
  * Keep the parking goal and prevent motion release while the wheels move. */
 for(int direction=-1;direction<=1;direction+=2) {
  const float shaft_speed=direction*.36f/WHEEL_RADIUS_M;
  motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=shaft_speed*WHEEL_LEFT_DIRECTION;
  motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=shaft_speed*WHEEL_RIGHT_DIRECTION;
  const float wheel_before=g_wheel_output.applied_torque_nm;
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && !g_lmpc_motion.armed);
  assert(g_balance.parking_target_m==handover_goal);
  assert(g_balance.startup_wheel_damping_torque_nm==0.0f);
  assert(fabsf(g_wheel_output.applied_torque_nm-wheel_before)<=lmpc_step[0]+1e-6f);
 }
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-1.0f;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=1.0f;
 for(unsigned i=0;i<320 && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP;++i) {
  const float wheel_before=g_wheel_output.applied_torque_nm;
  const float swing_before=g_balance.torque_nm[1];
  step();assert(g_robot_control.status==1 && current_mask==0x77U);
  assert(g_balance.parking_target_m==handover_goal && fabsf(g_balance.reference[2]-handover_goal)<1e-6f);
  assert(fabsf(g_wheel_output.applied_torque_nm-wheel_before)<=lmpc_step[0]+1e-6f);
  assert(fabsf(g_balance.torque_nm[1]-swing_before)<=lmpc_step[1]+1e-6f);
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_lmpc.status==1);
 remote_sample.frame.channel[4]=1000;step();stopped();
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0.0f;
 axial_feedback(.07f,0);
 rearm();assert(g_robot_control.status==1);
 imu.attitude_deg[BODY_PITCH_AXIS]=9.5f;
 const uint32_t fault_count=g_robot_control.last_fault.count;
 const uint32_t solves_before_wait=g_lmpc.solves;
 for(unsigned i=0;i<1100;++i) {
  step();
  assert(g_robot_control.status==1 && current_mask==0x77U);
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE);
  assert(g_robot_control.startup_settle_s==0.0f && g_lmpc.solves==solves_before_wait);
 }
 assert(g_robot_control.startup_elapsed_s>5.4f && g_robot_control.last_fault.count==fault_count);
 assert(g_lmpc_startup_trace.count==LMPC_STARTUP_TRACE_ROWS-2U);
 imu.attitude_deg[BODY_PITCH_AXIS]=2.5f;
 complete_standup();
 for(unsigned i=0;i<320 && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP;++i) {
  step();
  assert(g_robot_control.status==1 && current_mask==0x77U);
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_lmpc.status==1);
 assert(g_lmpc_control.mode==LMPC_CONTROL_MPC);
 assert(g_robot_control.last_fault.count==fault_count && !g_lmpc_startup_trace.fault_valid);
 assert(g_lmpc_startup_trace.count==LMPC_STARTUP_TRACE_ROWS);
 assert(g_lmpc_startup_trace.rows[LMPC_STARTUP_TRACE_ROWS-2U].phase==ROBOT_STARTUP_RAMP);
 assert(g_lmpc_startup_trace.rows[LMPC_STARTUP_TRACE_ROWS-1U].phase==ROBOT_STARTUP_BALANCE);
 remote_sample.frame.channel[4]=1000;step();stopped();

 /* Replay the recorded forward world-leg start: the native reference
  * captures the actual angle before slewing to vertical. */
 imu.attitude_deg[BODY_PITCH_AXIS]=0;
 float forward_q[2];
 const float forward_pose=1.57079632679f+.41382855f;
 assert(leg_inverse(.03f+.07f*cosf(forward_pose),.07f*sinf(forward_pose),1.57f,1.57f,forward_q));
 for(unsigned side=0;side<2;++side) {
  motors[g_joint_calibration[2*side].motor_id-1].joint_angle_rad=forward_q[1];
  motors[g_joint_calibration[2*side+1].motor_id-1].joint_angle_rad=forward_q[0];
 }
 rearm();
 assert(g_robot_control.status==1 && g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE);
 assert(fabsf(g_balance.state[0]-.41382855f)<1e-5f);
 const float initial_theta=g_balance.state[0];
 assert(fabsf(g_balance.reference[0]-initial_theta)<1e-6f);
 assert(g_balance.reference[4]==0.0f);
 assert(fabsf(g_wheel_output.applied_torque_nm)<=.003001f);
 assert(fabsf(g_balance.torque_nm[1])<=.002001f);
 assert(fabsf(g_lmpc_startup_trace.rows[0].reference[0]-initial_theta)<1e-6f);
 step();assert(fabsf(g_balance.reference[0]-initial_theta+.001f)<1e-6f && current_mask==0x77U);
 remote_sample.frame.channel[4]=1000;step();stopped();
 axial_feedback(.07f,0);

 /* Reconstruct a known forward offset from measured A1 shaft torques. */
 imu.attitude_deg[BODY_PITCH_AXIS]=0;
 rearm();complete_standup();
 for(unsigned i=0;i<320;++i) step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE);
 const float com_offset=BALANCE_COM_DEFAULT_OFFSET_M-.0002f;
 const float test_tp=BALANCE_COM_BODY_MASS_PER_SIDE_KG*9.80665f*com_offset;
 for(unsigned side=0;side<2;++side)
  for(unsigned j=0;j<2;++j) {
   const JointCalibration *cal=&g_joint_calibration[2*side+j];
   measured_shaft_nm[cal->motor_id-1]=g_wheel_leg.leg[side].jacobian[3-j]*test_tp/cal->ratio;
  }
 measured_torque_available=1;
 for(unsigned i=0;i<720;++i) step();
 assert(g_balance_com.samples>500 && g_balance_com.learning);
 assert(fabsf(g_balance_com.estimated_offset_m-com_offset)<.00002f);
 const float learned_phi=g_balance_com.applied_phi_rad;
 assert(learned_phi<BALANCE_COM_DEFAULT_PHI_RAD-.003f);
 assert(learned_phi>=BALANCE_COM_DEFAULT_PHI_RAD-BALANCE_COM_ADAPT_LIMIT_RAD);
 assert(fabsf(learned_phi)<=BALANCE_COM_MAX_PHI_RAD);
 assert(fabsf(g_balance.reference[4]-learned_phi)<1e-6f);
 assert(fabsf(g_dual_hold.angle_reference_rad[0]-g_dual_hold.angle_target_rad-learned_phi)<1e-6f);
 const uint32_t com_samples=g_balance_com.samples;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=12.5f;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-12.5f;
 step();
 assert(g_robot_control.status==1 && !g_balance_com.learning);
 assert(g_balance_com.samples==com_samples && g_balance_com.applied_phi_rad==learned_phi);
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 measured_torque_available=0;
 for(unsigned i=0;i<200;++i) step();
 assert(!g_balance_com.learning && g_balance_com.samples==com_samples);
 remote_sample.frame.channel[4]=1000;step();stopped();
 remote_sample.frame.channel[4]=306;step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE);
 assert(g_balance_com.applied_phi_rad==learned_phi);
 assert(fabsf(g_balance.reference[4]-BALANCE_COM_DEFAULT_PHI_RAD)<1e-6f);
 g_balance_com.enable=0;
#endif
#if MYLEGWHEEL_A1_CURRENT
 remote_sample.frame.channel[4]=1000;step();stopped();
 imu=(ImuSample){0};axial_feedback(.07f,0);
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 sticks_for_test=(SbusSticks){.valid=1,.calibrated=1,.forward=1,.yaw=1};
 rearm();complete_standup();
 /* Opposing signed wheel speeds cancel in the sagittal average but cannot
    qualify the real wheels for MPC handover or release driving. */
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=2;
 for(unsigned i=0;i<300;++i) {
  step();assert(g_robot_control.status==1 && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP);
  assert(!(g_robot_control.startup_ready_mask&ROBOT_READY_WHEELS_STOPPED) && !g_lmpc_motion.armed);
 }
 assert(g_robot_control.startup_blend==1 && g_robot_control.startup_wheel_quiet_ms==0);
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<30;++i)step();
 assert(g_robot_control.startup_wheel_quiet_ms==150);
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-2;step();
 assert(g_robot_control.startup_wheel_quiet_ms==0);
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<39;++i) {step();assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP);}
 step();assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE);
 assert(g_robot_control.startup_wheel_quiet_ms==200);
 for(unsigned i=0;i<42;++i) {
  step();assert(!g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==0);
  assert(g_balance.reference[3]==0 && g_lmpc_motion.applied_yaw_torque_nm==0);
 }
 sticks_for_test.forward=sticks_for_test.yaw=0;
 for(unsigned i=0;i<30;++i)step();
 assert(!g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==150);
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=2;step();assert(!g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==0);
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<39;++i) {step(); assert(!g_lmpc_motion.armed);}
 step();assert(g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==200);
 assert(g_lmpc_motion_arm.valid && g_lmpc_motion_arm.tick_ms==now && g_lmpc_motion_arm.quiet_ms==200);
 assert(g_lmpc_motion_arm.wheel_rim_m_s[0]==0 && g_lmpc_motion_arm.wheel_rim_m_s[1]==0);
 sticks_for_test.forward=sticks_for_test.yaw=1;
 for(unsigned i=0;i<20;++i) {
  step();assert(g_robot_control.status==1 && g_balance.reference[3]>0);
  assert(fabsf(g_wheel_output.applied_per_side_nm[0])<=lmpc_limit[0]+1e-6f);
  assert(fabsf(g_wheel_output.applied_per_side_nm[1])<=lmpc_limit[0]+1e-6f);
 }
 assert(g_lmpc_motion.applied_yaw_torque_nm>0);
 assert(g_wheel_output.applied_per_side_nm[0]>g_wheel_output.applied_per_side_nm[1]);
 sticks_for_test.valid=0;step();
 assert(!g_lmpc_motion.armed && g_balance.reference[3]==0 && g_lmpc_motion.applied_yaw_torque_nm==0);
 remote_sample.frame.channel[4]=1000;step();stopped();
 assert(g_lmpc_motion_arm.valid && g_lmpc_motion_arm.quiet_ms==200);
 puts("PASS: 200 ms continuous independent wheel-stop gate and separate fresh neutral drive permission, bounded forward and yaw, invalid stick reset");
 /* Qualification for early parking feedback does not release the MPC/drive gate. */
 axial_feedback(.07f,0);
 imu.attitude_deg[BODY_PITCH_AXIS]=10.5f;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=0;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 rearm();
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=2;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=2;
 for(unsigned i=0;i<30;++i) step(); /* Opposed wheel motion is not rollback. */
 assert(!(g_balance_trace.rows[g_balance_trace.count-1].flags&131072U));
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-2;
 for(unsigned i=0;i<4;++i) step(); /* Twenty milliseconds is not enough. */
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<30;++i) step();
 assert(!(g_balance_trace.rows[g_balance_trace.count-1].flags&131072U));
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-2;
 for(unsigned i=0;i<30;++i) {
  step();
  assert(g_robot_control.status==1 && g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE);
  assert(!g_lmpc_motion.armed && fabsf(g_wheel_output.applied_torque_nm)<=ROBOT_STANDUP_WHEEL_LIMIT_NM+1e-6f);
 }
 assert(g_balance_trace.rows[g_balance_trace.count-1].flags&131072U);
 assert(g_balance.startup_wheel_damping_torque_nm==0.0f);
 imu.attitude_deg[BODY_PITCH_AXIS]=0;
 step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && !g_lmpc_motion.armed);
 assert(g_balance.startup_wheel_damping_torque_nm==0.0f);
 remote_sample.frame.channel[4]=1000;step();stopped();
 puts("PASS: dual-wheel rollback blends paired early parking feedback before handover; opposed motion and short pulses are ignored");
 axial_feedback(.07f,0);imu=(ImuSample){0};
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 sticks_for_test=(SbusSticks){.valid=1,.calibrated=1};
 rearm();
 imu.gyro_rad_s[BODY_PITCH_AXIS]=.15f;
 const uint32_t solves_before_gyro_gate=g_lmpc.solves;
 for(unsigned i=0;i<175;++i) {
  step();
  assert(g_robot_control.startup_phase!=ROBOT_STARTUP_BALANCE &&
         g_lmpc.solves==solves_before_gyro_gate && !g_lmpc_motion.armed);
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP);
 imu.gyro_rad_s[BODY_PITCH_AXIS]=0;
 complete_standup();
 for(unsigned i=0;i<60;++i)step();
 assert(g_robot_control.startup_blend>.2f && g_robot_control.startup_blend<.3f);
 imu.attitude_deg[BODY_PITCH_AXIS]=4.5f;
 imu.gyro_rad_s[BODY_PITCH_AXIS]=.30f; /* Moving outward and projected beyond 6 deg. */
 for(unsigned i=0;i<30 && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP;++i) {
  const float prior=g_robot_control.startup_blend,wheel=g_wheel_output.applied_torque_nm;
  step();
  assert(g_robot_control.status==1 && !g_lmpc_motion.armed);
  assert(g_robot_control.startup_blend<prior);
  assert(fabsf(g_wheel_output.applied_torque_nm-wheel)<=lmpc_step[0]+1e-6f);
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && g_robot_control.startup_blend==0);
 assert(g_robot_control.startup_wheel_quiet_ms==0 && !g_lmpc_motion_arm.valid);
 imu=(ImuSample){0};
 complete_standup();
 for(unsigned i=0;i<320 && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP;++i)step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_robot_control.startup_wheel_quiet_ms>=200);
 assert(!g_lmpc_motion_arm.valid);
 remote_sample.frame.channel[4]=1000;step();stopped();
 puts("PASS: unsettled attitude delays handover; worsening pitch retreats with bounded torque, then requalifies before drive release");
#endif
 g_robot_control.feedback_only=1;step();stopped();
 puts("PASS: actual task/CAN owner with LMPC, CH5 boot/rearm, startup, fixed parking, torque budgets, off/frozen trace, feedback/radio/CAN/QP failures and read-only stop.");
}
'''
fast_checks=r'''
#include "lmpc.h"
#include "lmpc_control.h"
#include "balance_parking_gains.h"
static void check_wheel_gains(const float k[12]) {
 for(unsigned i=0;i<6;++i) {
  const float e=g_balance.state[i]-g_balance.reference[i];
  assert(fabsf(g_balance.wheel_torque_component_nm[i]+k[2*i]*e)<2e-6f);
 }
}
static void check_speed_window(float direction) {
 axial_feedback(.07f,0);
 imu=(ImuSample){0};
 sticks_for_test=(SbusSticks){.valid=1,.calibrated=1};
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0.0f;
 remote_sample.frame.channel[4]=306;step();
 for(unsigned i=0;i<1800U && !g_lmpc_motion.armed;++i)step();
 assert(g_lmpc_motion.armed && g_lmpc_motion_arm.valid && g_lmpc_motion_arm.quiet_ms==200U);
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE);
 assert(fabsf(g_lmpc.input_wheel_window_nm[0]+.100f)<1e-6f);
 assert(fabsf(g_lmpc.input_wheel_window_nm[1]-.100f)<1e-6f);

 /* Produce actual propulsive output above 0.030 before raising the
  * measured speed, so the test exercises bumpless cap tightening. */
 imu.attitude_deg[BODY_PITCH_AXIS]=-8.0f*direction;
 for(unsigned i=0;i<100U;++i)step();
 assert(direction*g_wheel_output.applied_torque_nm>.030f);
 sticks_for_test.forward=direction;
 sticks_for_test.yaw=.75f;
 const float speeds[2]={.34f,.24f},propulsive[2]={.030f,.065f};
 for(unsigned band=0;band<2U;++band) {
  const float wheel_rate=direction*speeds[band]/WHEEL_RADIUS_M;
  motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=wheel_rate*WHEEL_LEFT_DIRECTION;
  motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=wheel_rate*WHEEL_RIGHT_DIRECTION;
  for(unsigned i=0;i<120U;++i) {
   const float before=g_wheel_output.applied_torque_nm;
   step();
   assert(g_robot_control.status==1U && current_mask==0x77U && g_lmpc_motion.armed);
   assert(fabsf(g_wheel_output.applied_torque_nm-before)<=.001201f);
  }
  assert(g_lmpc_motion.command.status==ROBOT_MOTION_TARGET_READY);
  assert(g_lmpc_motion.command.turn_rad_s>0.0f);
  const float low=direction>0.0f ? -.100f : -propulsive[band];
  const float high=direction>0.0f ? propulsive[band] : .100f;
  assert(fabsf(g_lmpc.input_wheel_window_nm[0]-low)<1e-6f);
  assert(fabsf(g_lmpc.input_wheel_window_nm[1]-high)<1e-6f);
  for(unsigned side=0;side<2U;++side) {
   const float wheel=g_wheel_output.applied_per_side_nm[side];
   assert(wheel>=low-1e-6f && wheel<=high+1e-6f);
  }
 }
 remote_sample.frame.channel[4]=1000;step();
 assert(!g_robot_control.enable && current_mask==0U && !g_lmpc_motion.armed);
}
int main(void) {
 for(unsigned i=0;i<8;++i) motors[i]=(MotorFeedback){.online=1,.joint_calibrated=1};
 axial_feedback(.07f,0);imu=(ImuSample){0};remote_ok=remote_fresh=1;
 sticks_for_test=(SbusSticks){.valid=1,.calibrated=1};
 imu.attitude_deg[BODY_PITCH_AXIS]=8.0f;
 remote_sample.frame.channel[4]=1000;step();
 remote_sample.frame.channel[4]=306;step();
 assert(g_robot_control.status==1U && g_wheel_leg.period_ms==2U);
 /* The pose is outside the native readiness window. The base gains
  * remain active and the position goal stays at the first valid sample. */
 step();
 float gain[12], integral_gain[2];
 lqr_k(g_balance.leg_length_m,gain);
 check_wheel_gains(gain);
 const float goal=g_balance.parking_target_m;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-.27f/WHEEL_RADIUS_M*WHEEL_LEFT_DIRECTION;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-.27f/WHEEL_RADIUS_M*WHEEL_RIGHT_DIRECTION;
 for(unsigned i=0;i<12U;++i) {
  step();
  lqr_k(g_balance.leg_length_m,gain);
  check_wheel_gains(gain);
 }
 /* After 25 ms of actual dual-wheel rollback both gain rows blend to
  * the native parking controller with no extra wheel damping term. */
 for(unsigned i=0;i<129U;++i)step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE && g_lmpc.solves==0U);
 assert(g_balance.parking_target_m==goal && g_balance.parking_error_m<-.07f);
 assert(g_balance.startup_wheel_damping_torque_nm==0.0f);
 assert(BalanceParking_Gain(g_balance.leg_length_m,gain,integral_gain));
 check_wheel_gains(gain);
 assert(fabsf(g_wheel_output.applied_torque_nm)<=ROBOT_STANDUP_WHEEL_LIMIT_NM+1e-6f && !g_lmpc_motion.armed);

 remote_sample.frame.channel[4]=1000;step();
 assert(!g_robot_control.enable && current_mask==0);
 imu.attitude_deg[BODY_PITCH_AXIS]=0;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 remote_sample.frame.channel[4]=306;step();
 for(unsigned i=0;i<1000U && g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE;++i)step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && g_lmpc.solves==0U);
 /* Native RAMP precedes the first solve. Counter-rotating wheels have
  * zero average speed but must not qualify the two-wheel stop. */
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=2;
 for(unsigned i=0;i<300U;++i) {
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && g_lmpc.solves==0U && !g_lmpc_motion.armed);
 }
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<75U;++i) {step();assert(g_lmpc.solves==0U);}
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=2;step();
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<99U;++i) {step();assert(g_lmpc.solves==0U && !g_lmpc_motion.armed);}
 for(unsigned i=0;i<5U && g_lmpc.solves==0U;++i)step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && g_lmpc.solves==1U);
 assert(fabsf(g_lmpc.input_limits_nm[0]-ROBOT_HANDOVER_WHEEL_LIMIT_NM)<1e-6f);
 assert(fabsf(g_lmpc.input_limits_nm[1]-ROBOT_HANDOVER_SWING_LIMIT_NM)<1e-6f);
 uint32_t last_solve=now, solves=g_lmpc.solves, evaluated=0;
 for(unsigned i=0;i<150U;++i) {
  const float before=g_wheel_output.applied_torque_nm;
  step();
  assert(g_robot_control.status==1U && current_mask==0x77U);
  assert(fabsf(g_wheel_output.applied_torque_nm-before)<=.001201f);
  if(g_lmpc.solves!=solves) {
   assert(g_lmpc.solves==solves+1U && now-last_solve==(evaluated%2U ? 4U : 6U));
   last_solve=now;solves=g_lmpc.solves;++evaluated;
  }
 }
 assert(evaluated==60U);
 for(unsigned i=0;i<800U && g_robot_control.startup_phase==ROBOT_STARTUP_RAMP;++i)step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE);
 assert(g_robot_control.startup_wheel_quiet_ms==200U);
 for(unsigned i=0;i<75U && g_lmpc_motion.neutral_ms<150U;++i) {step();assert(!g_lmpc_motion.armed);}
 assert(g_lmpc_motion.neutral_ms==150U);
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=2.0f;
 step();
 assert(!g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==0U);
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0;
 for(unsigned i=0;i<99U;++i) {step();assert(!g_lmpc_motion.armed);}
 step();
 assert(g_lmpc_motion.armed && g_lmpc_motion_arm.valid && g_lmpc_motion_arm.quiet_ms==200U);
 assert(fabsf(lmpc_limit[0]-.100f)<1e-6f && fabsf(g_lmpc.input_limits_nm[0]-lmpc_limit[0])<1e-6f);
 assert(fabsf(lmpc_limit[1]-.300f)<1e-6f && fabsf(g_lmpc.input_limits_nm[1]-lmpc_limit[1])<1e-6f);
 /* A stationary tilt can saturate LMPC without justifying a retreat.
  * Once pitch also moves outward, require the whole guard dwell. */
 const float parking_goal=g_balance.parking_target_m;
 const uint32_t parking_faults=g_robot_control.last_fault.count;
 const uint32_t first_arm_tick=g_lmpc_motion_arm.tick_ms;
 const float parked_lean_rad=8.0f*.01745329252f;
 const float parked_leg_angle=LEG_DEFAULT_ANGLE_TARGET_RAD+parked_lean_rad;
 float parked_q[2];
 assert(leg_inverse(.03f+.07f*cosf(parked_leg_angle),.07f*sinf(parked_leg_angle),1.57f,1.57f,parked_q));
 for(unsigned side=0;side<2U;++side) {
  motors[g_joint_calibration[2*side].motor_id-1].joint_angle_rad=parked_q[1];
  motors[g_joint_calibration[2*side+1].motor_id-1].joint_angle_rad=parked_q[0];
 }
 imu.attitude_deg[BODY_PITCH_AXIS]=8.0f;
 for(unsigned i=0;i<100U;++i) {
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_lmpc_motion.armed);
 }
 assert(g_balance.torque_nm[1]<=-ROBOT_HANDOVER_SWING_LIMIT_NM);
 imu.gyro_rad_s[BODY_PITCH_AXIS]=.105f;
 for(unsigned i=0;i<24U;++i) {
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_lmpc_motion.armed);
 }
 for(unsigned i=0;i<2U && g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE;++i)step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_RAMP && !g_lmpc_motion.armed);
 assert(g_lmpc_motion.neutral_ms==0U && g_balance.parking_target_m==parking_goal);
 assert(g_robot_control.status==1U && current_mask==0x77U);

 for(unsigned i=0;i<181U && g_robot_control.startup_blend>0.0f;++i) {
  const float blend_before=g_robot_control.startup_blend;
  const float wheel_before=g_wheel_output.applied_torque_nm;
  const float leg_before=g_balance.torque_nm[1];
  step();
  assert(g_robot_control.status==1U && current_mask==0x77U);
  assert(g_balance.parking_target_m==parking_goal && !g_lmpc_motion.armed);
  assert(g_robot_control.startup_blend<=blend_before);
  assert(fabsf(g_wheel_output.applied_torque_nm-wheel_before)<=.001201f);
  assert(fabsf(g_balance.torque_nm[1]-leg_before)<=.000801f);
  assert(fabsf(g_wheel_output.applied_torque_nm)<=lmpc_limit[0]+1e-6f);
  assert(fabsf(g_balance.torque_nm[1])<=fmaxf(fabsf(leg_before),ROBOT_STANDUP_SWING_LIMIT_NM)+1e-6f);
 }
 assert(g_robot_control.startup_blend==0.0f);
 assert(fabsf(g_balance.torque_nm[1])>ROBOT_HANDOVER_SWING_LIMIT_NM+.001f);
 assert(fabsf(g_balance.torque_nm[1])<=ROBOT_STANDUP_SWING_LIMIT_NM+1e-6f);
 assert(g_robot_control.last_fault.count==parking_faults);

 /* Reacquisition is allowed only after the native controller settles;
  * a second drive release still requires a fresh two-wheel stop dwell. */
 imu=(ImuSample){0};
 axial_feedback(.07f,0);
 for(unsigned i=0;i<1300U && g_robot_control.startup_phase!=ROBOT_STARTUP_BALANCE;++i) {
  step();
  assert(!g_lmpc_motion.armed && g_balance.parking_target_m==parking_goal);
 }
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE &&
        g_robot_control.startup_wheel_quiet_ms==200U);
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=2.0f;
 step();
 assert(!g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==0U);
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=0.0f;
 for(unsigned i=0;i<99U;++i) {step();assert(!g_lmpc_motion.armed);}
 step();
 assert(g_lmpc_motion.armed && g_lmpc_motion.neutral_ms==200U);
 assert(g_lmpc_motion_arm.valid && g_lmpc_motion_arm.quiet_ms==200U &&
        g_lmpc_motion_arm.tick_ms==now && g_lmpc_motion_arm.tick_ms>first_arm_tick);
 assert(g_balance.parking_target_m==parking_goal);
 /* Align to a solve tick, then move pitch on the next non-solve tick. */
 solves=g_lmpc.solves;
 for(unsigned i=0;i<4U && g_lmpc.solves==solves;++i)step();
 assert(g_lmpc.solves==solves+1U);
 solves=g_lmpc.solves;
 const float prior=g_wheel_output.applied_torque_nm;
 imu.attitude_deg[BODY_PITCH_AXIS]=.8f;
 step();
 assert(g_lmpc.solves==solves && g_robot_control.status==1U);
 assert(fabsf(g_wheel_output.applied_torque_nm-prior)>1e-5f);
 assert(fabsf(g_wheel_output.applied_torque_nm-prior)<=.001201f);
 LMPC_TestBudget=50U;
 for(unsigned i=0;i<4U && g_lmpc.solves==solves;++i)step();
 assert(g_lmpc.status==4U && g_lmpc_control.mode==LMPC_CONTROL_LQR && current_mask==0x77U);
 imu.attitude_deg[BODY_PITCH_AXIS]=16.0f;
 step();
 assert(!g_robot_control.enable && current_mask==0U);
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_MODEL_REGION);

 /* A fresh PREPARE with only the left leg outside the 35 degree model
  * envelope must not submit torque, even when the mean pose is modest. */
 LMPC_TestBudget=0U;
 remote_sample.frame.channel[4]=1000;step();
 imu=(ImuSample){0};
 const float left_outside=LEG_DEFAULT_ANGLE_TARGET_RAD+ROBOT_STANDUP_MAX_LEG_ANGLE_RAD+.01f;
 float left_q[2];
 assert(leg_inverse(.03f+.07f*cosf(left_outside),.07f*sinf(left_outside),1.57f,1.57f,left_q));
 motors[JOINT_LF_CAN_ID-1].joint_angle_rad=left_q[1];
 motors[JOINT_LR_CAN_ID-1].joint_angle_rad=left_q[0];
 const uint32_t fault_count=g_robot_control.last_fault.count;
 remote_sample.frame.channel[4]=306;step();
 assert(!g_robot_control.enable && current_mask==0U);
 assert(g_robot_control.last_fault.count==fault_count+1U);
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_MODEL_REGION);
 /* Re-arm on a level pose, then inject real rearward odometry into the
  * complete 500 Hz task while the parking goal remains fixed. */
 remote_sample.frame.channel[4]=1000;step();
 axial_feedback(.07f,0);
 remote_sample.frame.channel[4]=306;step();
 for(unsigned i=0;i<1600U && !g_lmpc_motion.armed;++i)step();
 assert(g_lmpc_motion.armed && g_lmpc_motion_arm.quiet_ms==200U);
 const float drift_goal=g_balance.parking_target_m;
 const float rearward_speed=-.18f/WHEEL_RADIUS_M;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=rearward_speed*WHEEL_LEFT_DIRECTION;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=rearward_speed*WHEEL_RIGHT_DIRECTION;
 for(unsigned i=0;i<650U && g_balance.parking_error_m>-BALANCE_PARKING_ROLL_ENTER_M;++i) {
  step();
  assert(g_lmpc.input_wheel_bias_nm==0.0f);
 }
 assert(g_balance.parking_error_m<=-BALANCE_PARKING_ROLL_ENTER_M);
 for(unsigned elapsed=TEST_CONTROL_MS;elapsed+TEST_CONTROL_MS<BALANCE_PARKING_ROLL_DWELL_MS;
     elapsed+=TEST_CONTROL_MS) {
  step();
  assert(g_lmpc.input_wheel_bias_nm==0.0f);
 }
 const float outward_wheel=g_wheel_output.applied_torque_nm;
 uint32_t bias_solves=g_lmpc.solves, bias_tick=now;
 float prev_bias=g_lmpc.input_wheel_bias_nm;
 for(unsigned i=0;i<180U;++i) {
  step();
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE && g_lmpc_motion.armed);
  assert(g_balance.position_locked && g_balance.parking_target_m==drift_goal);
  assert(fabsf(g_wheel_output.applied_per_side_nm[0])<=lmpc_limit[0]+1e-6f);
  assert(fabsf(g_wheel_output.applied_per_side_nm[1])<=lmpc_limit[0]+1e-6f);
  if(g_lmpc.solves!=bias_solves) {
   const float bias=g_lmpc.input_wheel_bias_nm;
   assert(bias>=0.0f && bias<=LMPC_WHEEL_BIAS_MAX_NM);
   assert(fabsf(bias-prev_bias)<=BALANCE_PARKING_ROLL_BIAS_RATE_NM_S*(now-bias_tick)*.001f+1e-6f);
   assert(g_lmpc.input_reference[3]==0.0f && fabsf(g_lmpc.input_state[3]+.18f)<1e-5f);
   assert(fabsf(g_lmpc.input_state[2]-g_balance.state[2])<1e-6f);
   prev_bias=bias;
   bias_solves=g_lmpc.solves;
   bias_tick=now;
  }
 }
 assert(g_lmpc.input_wheel_bias_nm>.003f);
 assert(g_wheel_output.applied_torque_nm>outward_wheel+.002f);

 /* Moving back toward the goal restores the nominal feedback before
  * reaching the position gate. There is no latched return-speed request. */
 const float inward_speed=.06f/WHEEL_RADIUS_M;
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=inward_speed*WHEEL_LEFT_DIRECTION;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=inward_speed*WHEEL_RIGHT_DIRECTION;
 for(unsigned i=0;i<150U;++i)step();
 assert(g_lmpc.input_wheel_bias_nm==0.0f && g_lmpc.input_reference[3]==0.0f);
 assert(g_balance.parking_error_m<=-BALANCE_PARKING_ROLL_ENTER_M);
 assert(g_balance.position_locked && g_balance.parking_target_m==drift_goal);

 /* A driver turn request clears the neutral-only taper. Check a fresh
  * solver input because the debugger mirror changes on solve ticks. */
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=rearward_speed*WHEEL_LEFT_DIRECTION;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=rearward_speed*WHEEL_RIGHT_DIRECTION;
 for(unsigned i=0;i<180U;++i)step();
 assert(g_lmpc.input_wheel_bias_nm>.003f);
 bias_solves=g_lmpc.solves;
 sticks_for_test.yaw=.25f;
 for(unsigned i=0;i<4U && g_lmpc.solves==bias_solves;++i)step();
 assert(g_lmpc.solves>bias_solves && g_lmpc.input_wheel_bias_nm==0.0f);
 remote_sample.frame.channel[4]=1000;step();
 assert(!g_robot_control.enable && current_mask==0U && !g_lmpc_motion.armed);
 check_speed_window(1.0f);
 check_speed_window(-1.0f);
 puts("PASS: native startup, parking recovery, stop interlocks, 500/200 Hz control, mirrored wheel limits and yaw, parking roll bias and pose protection.");
 return 0;
}
'''
sources=['App/Services/Src/cpu_temperature.c','App/Tasks/Src/wheel_leg_task.c','App/Services/Src/motor_command.c',
         'Control/WheelLeg/Src/lqr_k.c','Control/WheelLeg/Src/leg_pos.c',
         'Control/LMPC/Src/lmpc.c','Control/LMPC/Src/lmpc_tables.c',
         'App/Protocol/Src/robot_motion_command.c','Control/LMPC/Src/lmpc_control.c',
         'tests/support/wheel_leg/Src/wheel_leg_control.c','tests/support/wheel_leg/Src/leg_trajectory.c']
with tempfile.TemporaryDirectory(prefix='lmpc_integration_') as directory:
    tmp=Path(directory)
    runtime = (ROOT/'tests/runtime.h.in').read_text()
    fast = "--500hz" in sys.argv
    a1 = fast or "--a1" in sys.argv
    if a1:
        runtime = runtime.replace("#define HAL_OK 0", "typedef int HAL_StatusTypeDef;\n#define HAL_OK 0")
    (tmp/'runtime.h').write_text(runtime)
    for name in ('main.h','FreeRTOS.h','task.h','bsp_fdcan.h'):(tmp/name).write_text('#include "runtime.h"\n')
    (tmp/'test.c').write_text((ROOT/'tests/integration_fixture.c.in').read_text()+(fast_checks if fast else checks))
    flags=['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function',
           '-DLMPC_HOST_TEST','-DMOTOR_COMMAND_TX_ENABLED=1']
    if a1:
        flags += ["-DMYLEGWHEEL_A1_CURRENT=1", "-Wno-unused-but-set-variable"]
    if fast:
        flags += ["-DMOTOR_FOC_GROUP_CURRENT=1", "-DTEST_FAST_LMPC=1"]
    for path in (tmp,ROOT/'BSP/Peripherals/Inc',ROOT/'App/Tasks/Inc',ROOT/'App/Services/Inc',ROOT/'App/Protocol/Inc',
                 ROOT/'Control/WheelLeg/Inc',ROOT/'Control/LMPC/Inc',ROOT/'tests/support/wheel_leg/Inc'):
        flags+=['-I',str(path)]
    exe=tmp/'test.exe'
    subprocess.run(flags+[str(tmp/'test.c'),*[str(ROOT/p) for p in sources],'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
