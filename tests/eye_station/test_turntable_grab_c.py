"""Grab with live images, relative stability, travel limits and 3-item sequences."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8-sig'))
d={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)
   and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
code=d['MAIN'].split('int main(void){')[0]+r'''
static int wheel_ff_seen;
static void test_grab_output(void){
 if(EyeStation_GrabDriveActive()){
  assert(EyeStation_GrabWheelKa(0)==4 && EyeStation_GrabWheelKa(1)==4);
  assert(EyeStation_GrabWheelKa(2)==0 && EyeStation_GrabWheelKv(0)==0);
  wheel_ff_seen=1;
 }
}
static void object(int x,int y){
 us+=30000;seq++;frame(1,1,x,y,eye_slot,EyeStation_VisionJob(),1);
}
static void prepare(uint8_t step){
 pos.x=pos.y=pos.yaw=0;reset(1);eye_home_done=1;Enter(step);
 arm_ext_now=70;arm_yaw_now=arm_work_yaw;arm_lift_now=eye_grab.observe_lift;
 ext_motor.Speed=lift_motor.Speed=gimbal_motor.Speed=0;ArmMotor_Hold();
 eye_grab.target_u=eye_grab.target_v=0;
 eye_circle.flags=0;eye_circle.count=0;
}
static void see(int x,int y){object(x,y);EyeStation_Update();}
int main(void){
 assert(eye_grab_close_x==7&&eye_grab_close_y==5&&fabsf(eye_grab_yaw_floor-.04f)<.0001f);
 assert(eye_grab_kp_u==2 && fabsf(eye_grab_kp_v-1.8f)<.001f);
 // Grab lateral anti-sway must use the lateral mode-3 gain groups and four-wheel FF values.
 assert(fabsf(eye_grab_yaw_p-3.5f)<.001f && fabsf(eye_grab_yaw_d-.18f)<.001f);
 assert(fabsf(eye_grab_yaw_p_high-3.5f)<.001f && fabsf(eye_grab_yaw_d_high-.18f)<.001f);
 assert(fabsf(eye_grab_yaw_share-.45f)<.001f && fabsf(eye_grab_yaw_max-.4f)<.001f);
 assert(fabsf(eye_grab_slew_mix-.75f)<.001f);
 for(int i=0;i<4;i++)assert(eye_grab_wheel_kv[i]==0 && eye_grab_wheel_ka[i]==(i<2?4:0));
 eye_grab_min_ext=10;eye_grab_feed_enable=1;
 assert(fabsf(eye_grab_yaw_ff-.16f)<.0001f);
 // 05:04:49 记录。X差7、Y差5，实际高度已到，允许闭爪。超窗和过期图不得闭爪。
 prepare(3);pos.yaw=-1.07f;arm_lift_now=drop_lift=90.56f;lift_motor.Now_Angle=arm_lift_now;
 int prior=close_calls;
 see(-5,-3);assert(eye_step==3&&eye_block==61&&close_calls==prior);
 see(-4,-2);assert(eye_step==3&&eye_block==62&&close_calls==prior);
 eye_object.flags=3;us+=200000;EyeStation_Update();
 assert(eye_step==3 && eye_block==16 && wz==0 && close_calls==prior);
 see(-4,-3);assert(eye_step==5&&close_calls==prior+1&&wz==0);
 eye_grab_min_ext=0;eye_grab_feed_enable=0;
 eye_grab_low_x=20;eye_grab_low_y=30;eye_grab_close_x=eye_grab_close_y=3;
 // In-window X/Y must stop even when old PD velocities are still nonzero.
 prepare(1);grab_cmd_u=40;grab_cmd_v=30;see(0,-4);
 assert(eye_stable==1&&eye_step==1&&ext_motor.Out_Angle==arm_ext_now&&grab_cmd_v==0);
 see(0,-6);assert(eye_stable==1&&eye_step==1);
 for(int i=0;i<5;i++)EyeStation_Update();assert(eye_stable==1&&eye_step==1);
 see(0,-4);assert(eye_step==3);
 // Two outside frames cancel confirmation; an outside current frame cannot start descent.
 prepare(1);see(0,-4);see(0,-6);see(0,-7);assert(eye_step==1&&eye_stable==0);
 see(0,-4);assert(eye_step==1&&eye_stable==1);see(0,-4);assert(eye_step==3);
 // Expired histories still need two new hits.
 prepare(1);see(0,-4);us+=200000;see(0,-4);assert(eye_step==1&&eye_stable==1);
 prepare(1);see(-4,-4);assert(eye_stable==1);
 EyeStation_Update();assert(eye_stable==1);
 see(4,4);assert(eye_step==3);
 int old=close_calls;
 arm_lift_now=40;drop_lift=40;
 see(-20,-30);
 assert(eye_step==3 && close_calls==old && lift_motor.Out_Angle>40);
 assert(ext_motor.Out_Angle!=70 || vy!=0);
 us+=30000;seq++;frame(1,0,0,0,eye_slot,EyeStation_VisionJob(),1);EyeStation_Update();
 assert(eye_step==3 && close_calls==old && vx==0 && vy==0 && lift_motor.Out_Angle==arm_lift_now);
 us+=200000;arm_lift_now=45;EyeStation_Update();
 assert(lift_motor.Out_Angle==45 && eye_step==3 && close_calls==old);
 see(20,30);assert(lift_motor.Out_Angle>45 && eye_step==3);
 arm_lift_now=eye_grab.contact_lift;lift_motor.Now_Angle=arm_lift_now;drop_lift=arm_lift_now;
 see(0,0);assert(eye_step==3 && close_calls==old);
 ext_motor.Now_Angle=arm_ext_now=70;
 ext_motor.Speed=lift_motor.Speed=250;
 see(20,30);assert(eye_step==5 && close_calls==old+1 && vx==0 && vy==0);
 claw_servo.Servo_angle=claw_tar;us+=eye_claw_close_ms*1000U;EyeStation_Update();assert(eye_step==6);
 prepare(1);see(0,0);see(0,0);old=close_calls;
 arm_lift_now=eye_grab.contact_lift;lift_motor.Now_Angle=arm_lift_now;drop_lift=arm_lift_now;
 us+=10000;seq++;frame(1,0,20,30,eye_slot,EyeStation_VisionJob(),1);EyeStation_Update();
 assert(eye_step==3 && close_calls==old);
 see(20,30);assert(eye_step==5 && close_calls==old+1);
 // One missing frame preserves the first in-window observation.
 prepare(1);see(0,0);assert(eye_stable==1);
 us+=30000;seq++;frame(1,0,0,0,eye_slot,EyeStation_VisionJob(),1);EyeStation_Update();
 assert(eye_stable==1 && eye_step==1);
 see(0,0);assert(eye_step==3);
 // One explicit missed frame at 12Hz preserves confirmation across a 160ms valid gap.
 prepare(1);see(0,0);assert(eye_stable==1);
 us+=50000;seq++;frame(1,0,0,0,eye_slot,EyeStation_VisionJob(),1);EyeStation_Update();
 us+=80000;see(0,0);assert(eye_step==3);
 // Two explicit missed packets clear confirmation; polling one packet never counts twice.
 prepare(1);see(0,0);
 for(int i=0;i<2;i++){us+=30000;seq++;frame(1,0,0,0,eye_slot,EyeStation_VisionJob(),1);EyeStation_Update();}
 see(0,0);assert(eye_step==1&&eye_stable==1);
 see(0,0);assert(eye_step==3);
 // Image arrives before height arrival: current valid image may close without another frame.
 old=close_calls;arm_lift_now=eye_grab.contact_lift-10;drop_lift=arm_lift_now;
 see(23,33);assert(eye_step==3 && close_calls==old);
 arm_lift_now=eye_grab.contact_lift-3;lift_motor.Now_Angle=arm_lift_now;
 drop_lift=eye_grab.contact_lift;us+=10000;EyeStation_Update();
 assert(eye_step==5 && close_calls==old+1);
 // Reported low errors and closure use the same target within the height tolerance.
 prepare(3);arm_lift_now=eye_grab.contact_lift-eye_grab_lift_dead;
 drop_lift=arm_lift_now;old=close_calls;see(23,33);
 assert(eye_step==5&&close_calls==old+1&&fabsf(eye_du+3)<.001f&&fabsf(eye_dv+3)<.001f);
 // Outside the configured 3 mm window cannot close; an expired image cannot close either.
 prepare(1);see(0,0);see(0,0);old=close_calls;
 arm_lift_now=eye_grab.contact_lift;drop_lift=arm_lift_now;
 see(24,30);assert(eye_step==3 && close_calls==old);
 arm_lift_now=eye_grab.contact_lift-10;drop_lift=arm_lift_now;see(20,30);
 us+=200000;arm_lift_now=eye_grab.contact_lift;EyeStation_Update();
 assert(eye_step==3 && close_calls==old);
 // Car yaw is not a pickup gate. The cloud's mechanical angle still stays valid.
 prepare(1);pos.yaw=15;see(0,0);see(0,0);assert(eye_step==3);
 arm_lift_now=eye_grab.contact_lift;lift_motor.Now_Angle=arm_lift_now;drop_lift=arm_lift_now;
 old=close_calls;see(20,30);assert(eye_step==5&&close_calls==old+1);
 // The low deadband must use the low 3mm window, never the high 5mm window.
 prepare(1);eye_step=3;assert(GrabSideGoal(3,0)==0&&GrabSideGoal(-3,0)==0);
 assert(fabsf(GrabSideGoal(4,0)-4*eye_grab_kp_v)<.001f&&GrabSideGoal(-4,0)<0);
 eye_step=1;assert(GrabSideGoal(5,100)==0);
 assert(GrabSideGoal(10,-1000)==0); // strong derivative brakes instead of commanding the opposite side
 assert(fabsf(GrabSideGoal(1000,0))<=100);
 eye_grab_yaw_enable=0;pos.yaw=15;see(25,0);assert(wz==0);
 eye_grab_yaw_enable=1;
 // Mode-3 heading gains blend from low (<=100 set speed) to high (>=200).
 home_x=home_y=0;home_yaw=0;pos.x=pos.y=0;pos.yaw=1;
 grab_tracking=1;grab_cmd_v=100;grab_retreat=0;eye_front_valid=0;
 eye_grab_speed_v=100;grab_yaw_us=0;BaseGoal();float low_wz=wz;
 pos.yaw=1;grab_yaw_us=0;eye_grab_speed_v=200;BaseGoal();float high_wz=wz;
 assert(fabsf(low_wz)>0 && fabsf(high_wz)>0 && fabsf(low_wz-high_wz)<.001f);
 // 横移越慢，转向额度越小。前馈与反馈共用额度，0.04不能覆盖横移限幅。
 pos.yaw=3;grab_cmd_v=2;grab_yaw_us=0;eye_grab_speed_v=100;
 BaseGoal();assert(wz<0 && fabsf(wz*235+2*.45f)<.001f);
 pos.yaw=0;grab_cmd_v=100;grab_yaw_us=0;BaseGoal();assert(fabsf(wz*235-16)<.001f);
 grab_cmd_v=-100;grab_yaw_us=0;BaseGoal();assert(fabsf(wz*235+16)<.001f);
 eye_grab_yaw_ff=0;grab_yaw_us=0;BaseGoal();assert(wz==0);
 eye_grab_yaw_ff=.16f;eye_grab_yaw_enable=0;BaseGoal();assert(wz==0);
 eye_grab_yaw_enable=1;pos.yaw=5;grab_cmd_v=grab_feed=0;grab_yaw_us=0;BaseGoal();assert(wz==0);
 assert(wheel_ff_seen && !EyeStation_GrabDriveActive()&&EyeStation_GrabWheelKa(0)==0);
 // Panel override to 5 mm: 4 mm image error may close at contact height.
 prepare(3);eye_grab_close_x=eye_grab_close_y=5;
 arm_lift_now=drop_lift=eye_grab.contact_lift;lift_motor.Now_Angle=arm_lift_now;
 int before_close=close_calls;see(24,34);assert(eye_step==5&&close_calls==before_close+1);
 eye_grab_speed_v=100;grab_cmd_v=0;grab_tracking=0;
 // Third deposit opens directly to 20 at tray height, waits only 100ms, then lifts.
 prepare(7);eye_item=2;arm_holding=1;arm_yaw_now=eye_tray_pose.yaw;
 arm_ext_now=eye_tray_pose.ext;arm_lift_now=eye_tray_pose.lift;
 ArmPose_Move(eye_tray_pose);gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 claw_tar=claw_servo.Servo_angle=eye_close_deg;
 int previous_done=done43;
 ArmPreset_Start(eye_tray_pose,0,eye_grab.safe_lift,1);step=4;
 ArmPreset_Update();assert(claw_tar==20&&step==5);
 claw_servo.Servo_angle=20;us+=99000;ArmPreset_Update();assert(step==5);
 us+=1000;ArmPreset_Update();assert(step==6);assert(ArmPreset_Update());
 Enter(10);EyeStation_Update();
 assert(eye_step==10&&lift_motor.Out_Angle==eye_lift_min&&claw_tar==20);
 arm_lift_now=eye_lift_min;lift_motor.Speed=0;EyeStation_Update();
 assert(eye_step==11&&claw_tar==eye_release_deg&&done43==previous_done);
 eye_grab_low_x=eye_grab.target_v;eye_grab_low_y=eye_grab.target_u;
 eye_place_calibrated=eye_temp_calibrated=eye_stack_calibrated=1;
 us=(us/30000+1)*30000;finish(1);finish(2);finish(3);finish(4);finish(5);
 puts("PASS live drop: two-frame entry, distinct low XY, XY during descent, short miss, expired hold, recovery, valid-cached close, single-miss confirmation, 3mm closed-window, expired reject, no rpm/heading gate, all stations");
}

'''
code=code.replace('void BaseMove_BackRight(float back,float right,float z){',
    'static void test_grab_output(void); void BaseMove_BackRight(float back,float right,float z){test_grab_output();')
with tempfile.TemporaryDirectory(prefix='turntable_grab_')as folder:
 p=Path(folder)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(d['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
