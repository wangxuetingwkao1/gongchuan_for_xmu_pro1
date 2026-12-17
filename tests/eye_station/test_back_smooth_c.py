"""Actual B1 smoothing: between-frame motion, bounded speed and no target windup."""
from pathlib import Path
import ast, shutil, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)
      and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
code=data['MAIN'].split('int main(void){')[0]+r'''
static void observe(int x,int y){
 seq++;frame(3,1,x,y,eye_target_label,EyeStation_VisionJob(),3);
}
int main(void){
 volatile EyeSetting*p=&eye_back;
 reset(3);Enter(1);arm_yaw_now=arm_work_yaw;arm_ext_now=70;arm_lift_now=p->approach_lift;ArmMotor_Hold();
 p->target_v=p->target_u=0;eye_back_kp_u=.03;eye_back_kp_v=.15;p->max_step_deg=.8;p->max_step_mm=3;
 eye_back_yaw_speed=4;eye_back_ext_speed=20;eye_back_smooth_ms=100;
 observe(20,20);TrackArm(p);assert(gimbal_tar==arm_yaw_now&&ext_motor.Out_Angle==arm_ext_now);
 float goal_yaw=eye_back_goal_yaw,goal_ext=eye_back_goal_ext;
 uint32_t count=eye_object.count;float previous_yaw=gimbal_tar,previous_ext=ext_motor.Out_Angle;
 for(int i=1;i<=20;i++){
  us+=5000;assert(TrackArm(p));
  assert(eye_object.count==count&&eye_back_goal_yaw==goal_yaw&&eye_back_goal_ext==goal_ext);
  if(i==1){assert(fabsf(gimbal_tar-previous_yaw)<=.0021f&&fabsf(ext_motor.Out_Angle-previous_ext)<=.0046f);}
  assert(gimbal_tar<previous_yaw&&ext_motor.Out_Angle<previous_ext);
  assert(fabsf(gimbal_tar-previous_yaw)<=.02001f&&fabsf(ext_motor.Out_Angle-previous_ext)<=.10001f);
  previous_yaw=gimbal_tar;previous_ext=ext_motor.Out_Angle;
 }
 /* Motor lags completely: repeated images must not accumulate old yaw targets. */
 for(int i=0;i<100;i++){
  us+=5000;observe(20,20);TrackArm(p);
  assert(fabsf(eye_back_goal_yaw-arm_yaw_now)<=.6001f);
  assert(eye_back_goal_ext==67);
 }
 /* Window stops per-axis noise corrections and confirms only new frames. */
 arm_yaw_now=gimbal_tar;arm_ext_now=ext_motor.Out_Angle;
 us+=5000;observe(1,-1);TrackArm(p);
 assert(eye_back_goal_yaw==arm_yaw_now&&eye_back_goal_ext==arm_ext_now);
 int stable=eye_stable;for(int i=0;i<5;i++){us+=5000;TrackArm(p);}assert(eye_stable==stable);
 /* Lost observation stops the filter immediately; reacquisition starts at actual. */
 eye_object.flags=0;assert(!TrackArm(p));assert(!back_track_ready);ArmMotor_Hold();
 us+=5000;observe(-20,-20);TrackArm(p);assert(gimbal_tar==arm_yaw_now&&ext_motor.Out_Angle==arm_ext_now);
 us+=5000;TrackArm(p);assert(gimbal_tar>arm_yaw_now&&ext_motor.Out_Angle>arm_ext_now);
 /* B1: commanded angle must wait for actual 20 mm, on both sides of work yaw. */
 for(int side=-1;side<=1;side+=2){
  back_track_ready=0;arm_yaw_now=arm_work_yaw+side*20;arm_ext_now=19.99f;ArmMotor_Hold();
  us+=5000;observe(-side*20,20);assert(TrackArm(p));
  us+=5000;assert(TrackArm(p));
  assert(eye_block==130&&gimbal_tar==arm_yaw_now&&ext_motor.Out_Angle>=20);
  arm_ext_now=20;us+=5000;observe(-side*20,20);assert(TrackArm(p));
  assert((gimbal_tar-arm_yaw_now)*side>0 && ext_motor.Out_Angle>=20);
 }
 EyeStation_Pause();assert(!back_track_ready);EyeStation_Resume();
 /* Stack uses exactly the same smooth controller, without target accumulation. */
 reset(5);p=&eye_stack;arm_yaw_now=arm_work_yaw;arm_ext_now=70;ArmMotor_Hold();
 us+=5000;seq++;frame(eye_target,1,lroundf(p->target_v+20),lroundf(p->target_u),eye_target_label,EyeStation_VisionJob(),5);
 float yaw_before=gimbal_tar;TrackArm(p);assert(gimbal_tar==yaw_before);
 us+=5000;TrackArm(p);assert(gimbal_tar<yaw_before&&fabsf(gimbal_tar-yaw_before)<=.02001f);
 puts("PASS actual B1: 5ms continuous commands between frames, 4deg/s and20mm/s bounds, lag no-windup, deadband, fresh-only confirmation, loss/reacquire/pause reset; stack shares the same controller");
}
'''
with tempfile.TemporaryDirectory(prefix='back_smooth_')as folder:
 p=Path(folder)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(data['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
