"""Exercise real tray timing and placement PD with delayed, noisy camera frames."""
from pathlib import Path
import ast
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
parts = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
         if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
         and n.targets[0].id in ('HEAD', 'MAIN')}
code = parts['MAIN'].split('int main(void){')[0] + r'''
static void pickup_wait(uint8_t station,uint8_t item, uint8_t slot){
 ArmPreset_Cancel();eye_active=eye_test_active=arm_holding=0;
 eye_station=station;eye_item=item;eye_slot=slot;eye_pick_prepare_ms=100;
 arm_yaw_now=arm_ext_now=arm_lift_now=0;
 gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 ArmMotor_Hold();
 ArmPose goal_pose=(station==5)?(ArmPose){-24.44f,0,43.58f}:eye_place_pick_pose;
 ArmPreset_Start(goal_pose,1,0,1);
 assert(claw_tar==((station==5)?(item==0?eye_place_prepare_first:eye_place_prepare_next):eye_place_pick_open_deg));
 /* Simulate a LONG return: startup's original 100ms has already elapsed. */
 us+=2000000;step=2;
 arm_yaw_now=goal_pose.yaw;arm_ext_now=(station==5)?0:eye_place_retract_ext;claw_servo.Servo_angle=claw_tar;
 tray_servo.Servo_angle=tray_tar;
 int previous_close=close_calls;
 ArmPreset_Update();
 if(item<2){
  assert(step==2&&lift_motor.Out_Angle==0&&close_calls==previous_close);
  us+=99000;ArmPreset_Update();assert(step==2&&lift_motor.Out_Angle==0);
  /* Losing readiness must prevent descent and restart its own waiting time. */
  claw_servo.Servo_angle=claw_tar+5;ArmPreset_Update();
  us+=200000;claw_servo.Servo_angle=claw_tar;ArmPreset_Update();assert(step==2);
  us+=99000;ArmPreset_Update();assert(step==2);
  us+=1000;ArmPreset_Update();
 }
 assert(step==4&&fabsf(lift_motor.Out_Angle-goal_pose.lift)<.001f);
 assert(close_calls==previous_close); /* No final closure while still high. */
 ArmPreset_Update();assert(step==4&&close_calls==previous_close);
 arm_lift_now=goal_pose.lift;arm_ext_now=goal_pose.ext;ArmPreset_Update();
 assert(step==5&&claw_tar==((station==5)?eye_tray_pick_close_deg:eye_place_pick_close_deg)&&close_calls==previous_close+1);
 if(station==5){
  us+=99000;ArmPreset_Update();assert(step==5);
  us+=1000;ArmPreset_Update();assert(step==6);
 }else{
  us+=(uint32_t)(eye_place_pick_hold_ms*1000)-1000;ArmPreset_Update();assert(step==5);
  us+=1000;ArmPreset_Update();assert(step==6);
 }
 ArmPreset_Cancel();arm_holding=0;
}
int main(void){
 /* First/second OBJECT, not slot number: exercise task codes with permutations. */
 for(uint8_t st=2;st<=5;st+=3){pickup_wait(st,0,3);pickup_wait(st,1,1);pickup_wait(st,2,2);}
 eye_align_kp=.45f;eye_align_kd=.14f;eye_align_accel=50;
 eye_align_speed=20;eye_align_d_filter_ms=80;
 AlignStop(0);us+=5000;eye_object.received_us=us;
 AlignCameraMove((Vec3){200,200,0},0,0);
 for(int i=0;i<100;i++){us+=5000;AlignCameraMove((Vec3){200,200,0},0,0);}
 assert(hypotf(vx,vy)<=20.001f);
 /* A sharp jump toward the target must brake, not kick away from it. */
 us+=60000;eye_object.received_us=us;
 AlignCameraMove((Vec3){1,0,0},0,0);
 assert(align_target_x==0&&align_target_y==0);
 /* Repeated control ticks do not recompute D from the same picture. */
 float history=align_rate_x;us+=5000;
 AlignCameraMove((Vec3){1,0,0},0,0);assert(align_rate_x==history);
 /* A simple lagged plant with 60ms frames and +/-0.6mm image noise. */
 AlignStop(0);float ex=40,ey=-15,actual_x=0,actual_y=0;int reached=0;
 for(int i=0;i<6000;i++){
  if(i%12==0){
   eye_object.received_us=us;
   float noise=((i/12)%3-1)*.6f;
   AlignCameraMove((Vec3){ex+noise,ey-noise,0},0,0);
  }else AlignCameraMove((Vec3){ex,ey,0},0,0);
  actual_x+=(vx-actual_x)*.005f/.18f;
  actual_y+=(vy-actual_y)*.005f/.18f;
  ex-=actual_x*.005f;ey-=actual_y*.005f;us+=5000;
  if(hypotf(ex,ey)<eye_align_dead){reached=1;break;}
 }
 assert(reached);
 /* Exercise the alignment helper only after the real rear-arm observation gate opens. */
 reset(2);eye_align_x=10;eye_align_y=8;eye_min_frames=2;
 int n=3000;
 while((eye_step!=3||eye_substep!=3)&&--n)tick(0);
 assert(n&&arm_holding);
 tick(0);assert(!eye_stable);
 us+=5000;seq++;frame(2,1,10,8,eye_target_label,EyeStation_VisionJob(),2);eye_object.yaw=20;
 assert(!AlignBase(2)&&fabsf(wz)<=eye_align_yaw_max+.0001f);
 us+=60000;seq++;frame(2,1,10,8,eye_target_label,EyeStation_VisionJob(),2);eye_object.yaw=0;
 assert(!AlignBase(2)&&eye_stable==1&&vx==0&&vy==0);
 assert(!AlignBase(2)&&eye_stable==1);
 us+=60000;seq++;frame(2,1,10,8,eye_target_label,EyeStation_VisionJob(),2);
 assert(AlignBase(2));
 /* Small outside-window errors must not command an ineffective ~1mm/s crawl. */
 AlignStop(0);us+=5000;eye_object.received_us=us;
 AlignCameraMove((Vec3){2.2f,0,0},0,0);
 assert(fabsf(align_target_x)>=eye_align_min_speed-.001f);
 /* New localization yaw frames add damping; cached localization is not redifferentiated. */
 align_yaw_ready=0;pos.valid=1;pos.yaw=0;pos.t_us=us;
 float plain=AlignPlaceYaw(4);us+=50000;pos.t_us=us;pos.yaw=1;
 float damped=AlignPlaceYaw(4);assert(damped<plain);
 float previous_rate=align_yaw_rate;AlignPlaceYaw(4);assert(align_yaw_rate==previous_rate);
 /* Placement cannot release 0.6mm or 0.21deg early under the new tolerances. */
 pos.x=pos.y=pos.yaw=0;reset(2);Enter(4);
 drop_pose=Pose(arm_work_yaw+eye_place.ring_yaw[1],eye_place.ring_ext[1],eye_place_ring_lift[1]);
 ArmPose_Move(drop_pose);arm_yaw_now=drop_pose.yaw;arm_ext_now=drop_pose.ext+.6f;arm_lift_now=drop_pose.lift;
 arm_holding=1;arm_release_started=0;claw_tar=eye_close_deg;
 CarryDrop(&eye_place);assert(!arm_release_started&&claw_tar==eye_close_deg);
 arm_ext_now=drop_pose.ext;arm_yaw_now=drop_pose.yaw+.21f;
 CarryDrop(&eye_place);assert(!arm_release_started);
 arm_yaw_now=drop_pose.yaw+.19f;arm_ext_now=drop_pose.ext+.49f;arm_lift_now=drop_pose.lift+.49f;
 CarryDrop(&eye_place);assert(arm_release_started&&claw_tar==eye_release_deg);
 puts("PASS actual C: first two pickups wait 100ms AFTER readiness; final close only at pickup pose; placement capped PD brakes noisy frames and converges in lagged simulation; fresh-frame gate retained");
}
'''
with tempfile.TemporaryDirectory(prefix='place_pick_align_') as folder:
    p = Path(folder)
    for n in ['eye_station.c', 'eye_station.h', 'eye_params.c', 'arm_preset.c',
              'arm_preset.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT / 'USER' / n, p / n)
    (p / 'host.h').write_text(parts['HEAD'], encoding='utf-8')
    for n in ['rcs.h', 'agv_actions.h', 'agv_mission.h', 'agv_navigation.h',
              'arm_motor.h', 'coord_tf.h', 'loc_source.h', 'screen_hmi.h',
              'vision_cmd.h', 'route_exec.h', 'vision_comm.h']:
        (p / n).write_text('#include "host.h"\n', encoding='utf-8')
    (p / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-Wno-unused-function',
                    '-I', str(p), str(p / 'test.c'), '-lm', '-o', str(p / 'test.exe')], check=True)
    subprocess.run([str(p / 'test.exe')], check=True)
