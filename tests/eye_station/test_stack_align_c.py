"""Reproduce real S0 runaway: negative image yaw and lost-target return-home."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
d={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)
   and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
code=d['MAIN'].split('int main(void){')[0]+r'''
int main(void){
 reset(5);eye_stack_min_frames=20;eye_home_done=1;Enter(0);home_x=home_y=home_yaw=0;
 arm_yaw_now=arm_work_yaw;arm_ext_now=eye_stack.observe_ext;arm_lift_now=eye_stack.observe_lift;
 ArmMotor_Hold();gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 transit_started=1;transit_step=4;
 transit_stage=transit_goal=Pose(arm_work_yaw,eye_stack.observe_ext,eye_stack.observe_lift);
 /* Camera target is lost after the chassis already moved away from the entry. */
 pos.x=40;pos.y=20;pos.yaw=-10;eye_object.flags=0;vx=vy=wz=123;
 EyeStation_Stack();assert(eye_step==0&&vx==0&&vy==0&&wz>0&&eye_wait==4);
 /* Physical log: image yaw negative while car yaw became increasingly negative.
    Correction must be positive CCW, with no return-to-entry mixed into this cycle. */
 us+=5000;seq++;frame(4,1,lroundf(eye_align_x),lroundf(eye_align_y),eye_target_label,1,5);
 eye_object.yaw=-10;EyeStation_Stack();assert(eye_step==0&&wz>0);
 eye_object.yaw=10;pos.yaw=10;EyeStation_Stack();assert(wz<0);
 pos.yaw=0;eye_object.yaw=-25;EyeStation_Stack();assert(wz==0);
 eye_object.yaw=25;EyeStation_Stack();assert(wz==0);
 /* Same stop rule for clipped observations and expired frames. */
 eye_object.flags=3;EyeStation_Stack();assert(vx==0&&vy==0&&wz==0);
 eye_object.flags=1;us+=(uint32_t)(eye_frame_ms*1000)+1;
 EyeStation_Stack();assert(vx==0&&vy==0&&wz==0);
 /* S0 has its own XY gain and a VECTOR speed cap, independent of placement. */
 pos.yaw=0;eye_stack_align_x=eye_stack_align_y=0;eye_stack_align_dead=3;eye_min_frames=99;eye_stack_min_frames=3;eye_stack_align_min_speed=0;
 eye_stack_base_gain=.6f;eye_stack_base_speed=20;
 eye_stack_align_kp=1;eye_stack_align_kd=0;eye_stack_align_accel=1000;
 eye_align_gain=99;eye_base_hold_speed=99;
 us+=5000;seq++;frame(4,1,10,0,eye_target_label,1,5);
 EyeStation_Stack();assert(fabsf(hypotf(vx,vy)-5)<.001f);us+=5000;EyeStation_Stack();assert(eye_step==0&&fabsf(hypotf(vx,vy)-6)<.001f&&eye_block==50);
 us+=5000;seq++;frame(4,1,100,100,eye_target_label,1,5);
 for(int i=0;i<6;i++){EyeStation_Stack();us+=5000;}assert(fabsf(hypotf(vx,vy)-20)<.001f);
 /* First in-window frame brakes NOW, rather than moving while confirming frames. */
 us+=5000;seq++;frame(4,1,2,0,eye_target_label,1,5);
 EyeStation_Stack();assert(eye_step==0&&eye_stable==1&&vx==0&&vy==0&&eye_block==52);
 for(int i=0;i<8;i++)EyeStation_Stack();
 assert(eye_step==0&&eye_stable==1); /* A cached frame is not eight new frames. */
 us+=5000;seq++;frame(4,1,4,0,eye_target_label,1,5);
 EyeStation_Stack();assert(eye_stable==0&&eye_step==0&&hypotf(vx,vy)>0);
 for(int i=0;i<3;i++){
  us+=5000;seq++;frame(4,1,2,0,eye_target_label,1,5);
  EyeStation_Stack();assert(vx==0&&vy==0);
  assert(eye_step==(i==2?1:0));
 }

 /* S0 completes only when XY is inside its 3mm window AND body yaw is near 0. */
 reset(5);eye_home_done=1;Enter(0);eye_min_frames=99;eye_stack_min_frames=2;
 arm_yaw_now=arm_work_yaw;arm_ext_now=eye_stack.observe_ext;arm_lift_now=eye_stack.observe_lift;
 ArmMotor_Hold();gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 transit_started=1;transit_step=4;transit_stage=transit_goal=Pose(arm_work_yaw,eye_stack.observe_ext,eye_stack.observe_lift);
 pos.yaw=8;pos.t_us=us;stack_yaw_ready=0;
 for(int k=0;k<2;k++){
  us+=5000;seq++;frame(4,1,lroundf(eye_stack_align_x),lroundf(eye_stack_align_y),eye_target_label,1,5);
  eye_object.yaw=k?-25:25;EyeStation_Stack();
  assert(vx==0&&vy==0&&wz<0&&fabsf(wz)<=eye_stack_yaw_max+.0001f);
  assert(eye_step==0);
 }
 pos.yaw=0;stack_yaw_ready=0;
 for(int k=0;k<2;k++){
  us+=5000;seq++;frame(4,1,lroundf(eye_stack_align_x),lroundf(eye_stack_align_y),eye_target_label,1,5);
  eye_object.yaw=k?-25:25;EyeStation_Stack();
  assert(eye_step==(k?1:0));
 }
 /* S1/S2 and S3~S5 all maintain zero heading, without returning to old field XY. */
 pos.x=100;pos.y=-70;pos.yaw=8;stack_yaw_ready=0;
 for(int phase=1;phase<=5;phase++){
  ArmPreset_Cancel();eye_step=phase;eye_substep=0;
  drop_pose=Pose(arm_work_yaw,30,100);arm_lift_now=0;
  vx=vy=wz=999;EyeStation_Stack();
  assert(vx==0&&vy==0&&wz<0&&fabsf(wz)<=eye_stack_yaw_max+.0001f);
 }
 /* The 8mm residual in CSV used to command only ~2.6mm/s. The independent floor must reach6. */
 ArmPreset_Cancel();arm_holding=0;Enter(0);pos.yaw=0;stack_yaw_ready=0;
 eye_stack_align_x=eye_stack_align_y=0;eye_stack_align_dead=4;
 eye_stack_base_gain=.8f;eye_stack_align_kp=.75f;eye_stack_align_kd=.03f;
 eye_stack_align_accel=100;eye_stack_align_min_speed=6;eye_stack_base_speed=50;
 arm_yaw_now=arm_work_yaw;arm_ext_now=eye_stack.observe_ext;arm_lift_now=eye_stack.observe_lift;ArmMotor_Hold();
 gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 transit_started=1;transit_step=4;transit_stage=transit_goal=Pose(arm_work_yaw,eye_stack.observe_ext,eye_stack.observe_lift);
 us+=5000;seq++;frame(4,1,8,0,eye_target_label,1,5);
 for(int k=0;k<20;k++){EyeStation_Stack();us+=5000;}
 assert(eye_step==0&&fabsf(hypotf(vx,vy)-6)<.01f);
 assert(EyeStation_StackDriveActive()&&EyeStation_StackWheelKa(0)==0&&EyeStation_StackWheelKa(1)==0);
 // S0移动段使用抓取同款额度：share=.8、floor=.04、max=.4；按实际平移合速度算，不再用min()归零。
 pos.yaw=10;stack_yaw_ready=0;
 float bounded=StackMoveYaw(0,12);assert(bounded<0&&fabsf(bounded)<=eye_stack_yaw_share*12/235+.00001f);
 assert(fabsf(bounded)>.01f);
 assert(fabsf(StackMoveYaw(12,12))>.01f); // 斜向平移不再把纠航压到0
 float floored=StackMoveYaw(0,1);
 assert(fabsf(floored)>.01f&&fabsf(floored)<=eye_grab_yaw_floor+.00001f);
 pos.yaw=0;
 // Entering the window removes translation immediately, regardless of the previous six-mm/s floor.
 seq++;frame(4,1,2,0,eye_target_label,1,5);EyeStation_Stack();assert(vx==0&&vy==0&&!EyeStation_StackDriveActive()&&EyeStation_StackWheelKa(0)==0);
 for(int heading=90;heading<=180;heading+=90){
  // Replay the 04:59 manual start. The table must not command a turn without a route launch.
  ArmPreset_Cancel();arm_holding=0;test_nav_targets[9].yaw=heading;
  pos.yaw=1.166f;reset(5);
  assert(fabsf(eye_work_yaw-pos.yaw)<.001f && !wz);
  for(int b=1;b<=2;b++){
   eye_cmd=3;EyeStation_Update();eye_station=5;eye_batch=b;eye_cmd=1;EyeStation_Update();
   assert(eye_active && fabsf(eye_work_yaw-pos.yaw)<.001f && !wz);
  }
  eye_cmd=3;EyeStation_Update();eye_station=5;eye_batch=2;eye_setup_ready=0;
  EyeStation_SetRouteYaw(5,2,heading);eye_cmd=1;EyeStation_Update();assert(!eye_active);
  eye_setup_ready=1;eye_cmd=1;EyeStation_Update();assert(eye_active&&fabsf(eye_work_yaw-pos.yaw)<.001f);
  eye_cmd=3;EyeStation_Update();ArmPreset_Cancel();arm_holding=0;
  EyeStation_SetRouteYaw(5,2,heading);eye_cmd=1;EyeStation_Update();
  assert(fabsf(eye_work_yaw-heading)<.001f);
  eye_home_done=1;Enter(0);eye_stack_min_frames=2;
  arm_yaw_now=arm_work_yaw;arm_ext_now=eye_stack.observe_ext;arm_lift_now=eye_stack.observe_lift;
  ArmMotor_Hold();gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
  transit_started=1;transit_step=4;transit_stage=transit_goal=Pose(arm_work_yaw,eye_stack.observe_ext,eye_stack.observe_lift);
  pos.yaw=heading+2;pos.t_us=us;stack_yaw_ready=0;
  us+=30000;seq++;frame(4,1,lroundf(eye_stack_align_x),lroundf(eye_stack_align_y),eye_target_label,1,5);
  EyeStation_Stack();assert(eye_step==0&&eye_block==51&&wz<0);
  pos.yaw=heading;stack_yaw_ready=0;
  for(int k=0;k<2;k++){
   us+=30000;seq++;frame(4,1,lroundf(eye_stack_align_x),lroundf(eye_stack_align_y),eye_target_label,1,5);
   EyeStation_Stack();assert(eye_step==(k?1:0));
  }
 }
 // XY must first enter the real window. At 4..8 mm only a prior stop may prioritize yaw.
 reset(5);eye_home_done=1;Enter(0);eye_work_yaw=90;eye_stack_align_dead=4;
 arm_yaw_now=arm_work_yaw;arm_ext_now=eye_stack.observe_ext;arm_lift_now=eye_stack.observe_lift;
 ArmMotor_Hold();gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 transit_started=1;transit_step=4;transit_stage=transit_goal=Pose(arm_work_yaw,eye_stack.observe_ext,eye_stack.observe_lift);
 pos.yaw=92;stack_yaw_ready=0;
 #define PICTURE(x) do {us+=50000;pos.t_us=us;seq++;frame(4,1,x,0,eye_target_label,1,5);EyeStation_Stack();} while(0)
 PICTURE(6);assert(eye_block==50&&hypotf(vx,vy)>0&&wz<0);
 PICTURE(4);assert(eye_block==51&&!vx&&!vy&&wz<0&&!eye_stable);
 PICTURE(7);assert(eye_block==51&&!vx&&!vy&&wz<0&&!eye_stable);
 PICTURE(9);assert(eye_block==50&&hypotf(vx,vy)>0&&wz<0);
 PICTURE(3);PICTURE(8);assert(eye_block==51&&!vx&&!vy&&wz<0);
 pos.yaw=90;us+=5000;pos.t_us=us;EyeStation_Stack();
 assert(!vx&&!vy&&!wz&&!eye_stable&&eye_step==0);
 PICTURE(7);assert(hypotf(vx,vy)>0&&!wz&&eye_step==0);
 PICTURE(4);assert(!vx&&!vy&&!wz&&eye_stable==1&&eye_step==0);
 EyeStation_Stack();assert(eye_stable==1&&eye_step==0);
 PICTURE(4);assert(eye_step==1);
 #undef PICTURE
 puts("PASS actual stack S0: route headings 0/90/180 held; visual yaw does not turn chassis; loss stops XY while heading holds0, no return to entry; taught poses unaffected");
}
'''
with tempfile.TemporaryDirectory(prefix='stack_align_')as folder:
 p=Path(folder)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(d['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
