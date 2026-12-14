"""Grab with live images, relative stability, travel limits and 3-item sequences."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8-sig'))
d={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)
   and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
code=d['MAIN'].split('int main(void){')[0]+r'''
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
 // Site calibration is editable. Start this test with both travel limits disabled.
 eye_grab_feed_enable=0;eye_grab_forward_max=eye_grab_back_max=0;
 assert(isfinite(eye_grab.target_v)&&isfinite(eye_grab.target_u));
 assert(eye_grab_kp_u==3 && eye_grab_kp_v==3);
 prepare(1);int old=close_calls;
 arm_ext_now=eye_ext_max;
 for(int i=0;i<15;i++)see(0,-35);
 assert(eye_step==1 && vx==0 && ext_motor.Out_Angle<=eye_ext_max && eye_block==41);
 assert(!EyeStation_GrabBaseAllowed(-5,0) && EyeStation_GrabBaseAllowed(0,10));
 assert(!EyeStation_GrabBaseAllowed(0,121));
 // No mid-station authorisation. Both limits must have been measured.
 eye_grab_feed_enable=1;eye_grab_forward_max=25;see(0,-35);assert(vx==0);
 prepare(1);arm_ext_now=eye_ext_max;see(0,-35);assert(vx==0);
 eye_grab_back_max=15;see(0,-35);assert(vx==0);
 prepare(1);
 for(int i=0;i<8;i++)see(0,-35);
 assert(vx>0 && vx<grab_cmd_u && ext_motor.Out_Angle>70);
 arm_ext_now=eye_ext_max;see(0,-35);
 assert(fabsf(vx-eye_base_feed_speed)<.01f);
 pos.x=-25;see(0,-35);assert(vx==0&&eye_block==37);
 assert(!EyeStation_GrabBaseAllowed(-30,0));
 EyeStation_CoarseDone();assert(!EyeStation_GrabBaseAllowed(-30,0));
 prepare(1);arm_ext_now=eye_ext_min;see(0,35);assert(vx<0);
 pos.x=15;see(0,35);assert(vx==0);
 prepare(1);arm_ext_now=eye_ext_max;
 for(int i=0;i<40;i++)see(0,-35);
 assert(feed_blocked && eye_block==40 && vx==0 && !EyeStation_GrabBaseAllowed(-5,0));
 eye_grab_feed_enable=0;prepare(1);
 // In G2 a single invisible frame cannot count as a hit or restart the sequence.
 see(0,0);see(0,0);see(0,0);assert(eye_step==2&&eye_stable==2);
 us+=30000;seq++;frame(1,0,250,-100,eye_slot,1,1);
 for(int i=0;i<8;i++){us+=5000;EyeStation_Update();}
 assert(eye_step==2&&eye_stable==2&&eye_block==44&&vx==0&&vy==0);
 see(0,0);assert(eye_step==3&&grab_have_rate);
 arm_lift_now=40;see(0,0);assert(lift_motor.Out_Angle==eye_grab.contact_lift);
 us+=30000;seq++;frame(1,0,0,0,eye_slot,1,1);EyeStation_Update();
 assert(eye_step==3&&lift_motor.Out_Angle==40&&eye_block==44);
 see(0,0);assert(eye_step==3&&lift_motor.Out_Angle==eye_grab.contact_lift);
 arm_lift_now=eye_grab.contact_lift;see(0,0);see(0,0);assert(eye_stable==2);
 us+=30000;seq++;frame(1,0,0,0,eye_slot,1,1);EyeStation_Update();
 assert(eye_step==3&&eye_stable==2&&close_calls==old);
 see(0,0);assert(eye_step==5&&close_calls==old+1);old=close_calls;
 prepare(1);see(0,0);see(0,0);
 us+=30000;seq++;frame(1,0,0,0,eye_slot,1,1);EyeStation_Update();
 us+=125000;EyeStation_Update();assert(!grab_tracking&&eye_stable==0);
 see(0,0);us+=30000;seq++;frame(1,3,0,0,eye_slot,1,1);EyeStation_Update();
 assert(!grab_tracking&&eye_stable==0);
 prepare(1);
 // Moving vehicle and arm, but motion relative to the claw is small.
 see(0,0);assert(eye_step==2);
 for(int i=0;i<10;i++){us+=5000;EyeStation_Update();}
 assert(eye_step==2&&eye_stable==0);
 for(int i=0;i<3;i++){arm_ext_now+=4;pos.y+=4;see(0,0);}
 assert(eye_step==3 && !EyeStation_CanCoarse());
 see(0,0);assert(lift_motor.Out_Angle==eye_grab.contact_lift);
 arm_lift_now=40;arm_ext_now=82;ext_motor.Now_Angle=82;see(-18,-20);
 assert(eye_step==3 && lift_motor.Out_Angle==40 && ext_motor.Out_Angle>82 && vy<0);
 seq++;frame(1,0,0,0,eye_slot,EyeStation_VisionJob(),1);EyeStation_Update();
 assert(vx==0&&vy==0&&lift_motor.Out_Angle==40 && close_calls==old);
 assert(eye_block==44);
 us+=30000;seq++;frame(1,0,0,0,eye_slot,1,1);EyeStation_Update();
 assert(!grab_tracking&&eye_stable==0&&eye_step==3&&close_calls==old);
 see(0,0);assert(lift_motor.Out_Angle==40 && eye_block==43);
 see(0,0);assert(lift_motor.Out_Angle==eye_grab.contact_lift);
 us+=160000;EyeStation_Update();
 assert(eye_step==3 && lift_motor.Out_Angle==40 && eye_wait==105);
 see(0,0);arm_lift_now=eye_grab.contact_lift;
 us+=5000;EyeStation_Update();assert(eye_stable==0);
 see(0,0);see(0,0);assert(eye_step==3 && close_calls==old);
 see(4,0);assert(eye_step==3 && eye_stable==0 && eye_block==39);
 for(int i=0;i<10&&eye_step==3;i++)see(0,0);
 assert(eye_step==5 && close_calls==old+1 && vx==0 && vy==0);
 eye_place_calibrated=eye_temp_calibrated=eye_stack_calibrated=1;
 us=(us/30000+1)*30000;finish(1);finish(2);finish(3);finish(4);finish(5);
 puts("PASS tracking descent, stale/invalid holds, new low frames, PD, station limits, stall latch, 3 items and 43s");
}
'''
with tempfile.TemporaryDirectory(prefix='turntable_grab_')as folder:
 p=Path(folder)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(d['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
