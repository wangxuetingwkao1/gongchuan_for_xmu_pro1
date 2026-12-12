"""Actual raw-grab: lost target holds pose; only actual dual limits raise for following; tray does not return chassis."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
t=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value)for n in t.body if isinstance(n,ast.Assign)and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
code=data['MAIN'].split('int main(void){')[0]+r'''
static void seed(uint8_t st,float ext,float lift,float x,float y){
 reset(1);eye_home_done=1;circle_ready=1;home_x=home_y=home_yaw=0;
 eye_front_valid=1;eye_front_x=eye_front_y=0;pos.x=x;pos.y=y;pos.yaw=0;
 base_forward=base_right=forward_limit=0;
 arm_ext_now=ext;arm_lift_now=lift;arm_yaw_now=arm_work_yaw;
 ext_motor.Now_Angle=ext;lift_motor.Now_Angle=lift;ext_motor.Speed=lift_motor.Speed=gimbal_motor.Speed=0;
 ArmMotor_Hold();Enter(st);eye_object.flags=0;GrabHoldBase();
}
static void image(int x,int y){us+=10000;seq++;frame(1,1,x,y,1,1,1);EyeStation_Grab();}
int main(void){
 for(int st=2;st<=3;st++){
  seed(st,50,60,20,30);eye_lost_ms=1;
  for(int n=0;n<700;n++)tick(0); // 3.5s without vision, old code raised after0.5s.
  assert(eye_step==st&&eye_wait==105&&arm_lift_now==60&&lift_motor.Out_Angle==60);
  assert(arm_ext_now==50&&ext_motor.Out_Angle==50&&vx==0&&vy==0);
  float before=ext_motor.Out_Angle;image((int)eye_grab.target_v+20,(int)eye_grab.target_u+20);
  assert(eye_step==st&&ext_motor.Out_Angle!=before&&parked_x>10&&parked_y>10);
 }
 // Commanded max alone is insufficient; actual extension and actual front must both be reached.
 seed(2,50,eye_grab.contact_lift,0,0);ext_motor.Out_Angle=eye_ext_max;
 assert(!ExtAtMax());image((int)eye_grab.target_v+30,(int)eye_grab.target_u+30);
 assert(eye_step==2&&lift_motor.Out_Angle==eye_grab.contact_lift);
 seed(2,eye_ext_max,eye_grab.contact_lift,20,0);assert(ExtAtMax()&&!BaseAtFront());
 image((int)eye_grab.target_v+30,(int)eye_grab.target_u+30);
 assert(eye_step==2&&lift_motor.Out_Angle==eye_grab.contact_lift);
 seed(2,eye_ext_max,eye_grab.contact_lift,0,0);assert(ExtAtMax()&&BaseAtFront());
 image((int)eye_grab.target_v+30,(int)eye_grab.target_u+30);
 assert(eye_step==3&&lift_motor.Out_Angle==eye_grab.approach_lift);
 // Already-aligned circle is a boundary, not a waypoint the chassis must return to.
 seed(1,32,0,20,30);
 for(int n=0;n<eye_min_frames;n++){image((int)eye_grab.target_v+20,(int)eye_grab.target_u+20);assert(vx==0&&vy==0);}
 assert(eye_step==2&&pos.x==20&&pos.y==30);
 // Tray is chassis-mounted; transferring a held block never commands a return to circle XY.
 seed(7,0,0,20,30);arm_holding=1;claw_tar=claw_servo.Servo_angle=eye_close_deg;
 ArmPreset_Start(eye_tray_pose,0,eye_grab.safe_lift,1);int n=3000;
 while(eye_step==7&&--n){tick(0);assert(vx==0&&vy==0);}
 assert(n>0&&eye_step==8&&fabsf(pos.x-20)<.01&&fabsf(pos.y-30)<.01);
 // Corrective targets never cross measured minimum field X, even with small yaw offset.
 seed(2,50,89,20,30);home_yaw=-30;pos.yaw=-30;base_forward=0;base_right=100;
 BaseGoal();assert(parked_x>=eye_front_x);
 puts("PASS actual grab hold: long loss no raise/return, fresh frame resumes actual pose, both physical limits required, aligned-circle no XY gate, tray release remains in place, frontX target cap");
}
'''
with tempfile.TemporaryDirectory(prefix='grab_hold_')as d:
 p=Path(d)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(data['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
