"""Real station code: separate X/right and Y/down must command the correct axes."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
prefix=data['MAIN'].split('int main(void){')[0]
prefix=prefix.replace('Vec3 Cam_Vec_To_Base(Vec3 v){return v;}',
                      'Vec3 Cam_Vec_To_Base(Vec3 v){return (Vec3){v.y,v.x,0};}')
code=prefix+r'''
static void ready(uint8_t station){
 reset(station);
 int n=2000;
 if(station==1){
  while(eye_step==0&&--n)tick(0);
  assert(n>0&&eye_step==1);
 }else if(station==5){
  while(eye_step==0&&eye_wait!=4&&--n)tick(0);
  assert(n>0&&eye_step==0&&eye_wait==4);
 }else if(station==3){
  while(eye_step!=1&&eye_step<250&&--n)tick(1);
  assert(n>0&&eye_step==1&&EyeStation_VisionJob()==1);
 }else if(station==2||station==4){
  while(eye_step<250&&(eye_step!=3||eye_substep!=3)&&--n)tick(0);
  assert(n>0&&eye_step==3&&eye_substep==3);
 }
}
static void check_axis(uint8_t station,uint8_t x_axis){
 ready(station);volatile EyeSetting*p=Setting();
 /* Station 5 exercises the legacy arm helper here. check_pd uses actual S0.
    The wire carries integer mm, so round targets for this axis-isolation fixture. */
 p->target_v=roundf(p->target_v);p->target_u=roundf(p->target_u);
 arm_ext_now=100;arm_lift_now=p->approach_lift;arm_yaw_now=arm_work_yaw;ArmMotor_Hold();
 base_right=base_forward=0;track_stamp=us;eye_stable=0;last_count=0;
 seq++;
 int x=lroundf(p->target_v)-(x_axis?20:0),y=lroundf(p->target_u)-(x_axis?0:20);
 frame(eye_target,1,x,y,eye_target_label,EyeStation_VisionJob(),eye_station);
 assert(eye_rx_reason==0&&eye_wire.u==x&&eye_wire.v==y);
 float before_ext=ext_motor.Out_Angle,before_yaw=gimbal_tar;
 assert(station==1?GrabTrack():TrackArm(p));
 if(station==1){for(int i=0;i<5;i++){us+=5000;assert(GrabTrack());}}
 if(station==3||station==5){for(int i=0;i<5;i++){us+=5000;assert(TrackArm(p));}}
 if(x_axis){
  assert(fabsf(ext_motor.Out_Angle-before_ext)<.001f);
  if(station==1)assert(fabsf(grab_cmd_v)>.01f&&gimbal_tar==before_yaw);
  else assert(fabsf(gimbal_tar-before_yaw)>.01f);
 }else{
  assert(fabsf(ext_motor.Out_Angle-before_ext)>.01f);
  assert(gimbal_tar==before_yaw&&base_right==0);
 }
}
static void check_pd(int station,int term){
 ready(station);volatile EyeSetting*p=Setting();
 volatile float *gain[]={&eye_grab_kp_v,&eye_grab_kd_v,&eye_grab_kp_u,&eye_grab_kd_u,
   &eye_back_kp_u,&eye_back_kd_u,&eye_back_kp_v,&eye_back_kd_v,
   &eye_align_kp,&eye_align_kd,&eye_stack_align_kp,&eye_stack_align_kd,
   &eye_place_kp_v,&eye_place_kd_v};
 /* Isolate P and D below the real minimum speed. Floor/filter behavior
    is covered separately by the station-level traces. */
 eye_place_lat_min=eye_align_min_speed=eye_stack_align_min_speed=0;
 eye_align_d_filter_ms=eye_stack_align_filter_ms=0;
 for(int i=0;i<14;i++)*gain[i]=0;
 *gain[term]=.01f;
 last_count=0;grab_tracking=back_track_ready=align_prev_valid=0;
 for(int j=0;j<2;j++){
  seq++;us+=40000;
  int x=station==5?lroundf(eye_stack_align_x)+10+j:lroundf(p->target_v)-10-j;
  int y=station==5?lroundf(eye_stack_align_y)+10+j:lroundf(p->target_u)-10-j;
  frame(eye_target,1,x,y,eye_target_label,EyeStation_VisionJob(),station);
  assert(eye_rx_reason==0);
  if(station==1)assert(GrabTrack());
  else if(station==3)assert(TrackArm(p));
  else EyeStation_Update();
 }
 if(station==2||station==4){
  /* P3: camera X uses the alignment gains, Y uses its own fore/aft
     PD with 0.5 derivative smoothing. The opposite axis must stay still. */
  float x=term==8?.11f:term==9?.25f:0;
  float y=term==12?.11f:term==13?.125f:0;
  assert(fabsf(place_lat_target-x)<.001f&&fabsf(place_y_goal-y)<.001f);
  return;
 }
 if(term>=8){float want=(term%2?.25f:.11f)*eye_stack_base_gain;
  assert(fabsf(align_target_x+want)<.001f&&fabsf(align_target_y+want)<.001f);return;}
 float x=station==1?grab_goal_v:eye_back_goal_yaw-arm_yaw_now;
 float y=station==1?grab_goal_u:eye_back_goal_ext-arm_ext_now;
 assert((fabsf(x)>.01f)==(term%4<2));assert((fabsf(y)>.01f)==(term%4>=2));
}
int main(void){
 assert(isfinite(eye_grab.target_v)&&isfinite(eye_grab.target_u));
 // Active B1 target is distinct from legacy contact calibration.
 assert(fabsf(eye_back.target_v-3.f)<.001f&&fabsf(eye_back.target_u+8.f)<.001f);
 assert(fabsf(eye_back.contact_v+.8f)<.001f&&fabsf(eye_back.contact_u-6.6f)<.001f);
 assert(fabsf(eye_stack.target_v+2.7f)<.001f&&fabsf(eye_stack.target_u-8.2f)<.001f);
 check_axis(1,1);check_axis(1,0);check_axis(3,1);check_axis(3,0);check_axis(5,1);check_axis(5,0);
 assert(fabsf(eye_stack_base_gain-.70f)<.0001f);
 for(int i=0;i<12;i++)check_pd(i<4?1:i<8?3:i<10?2:5,i);
 // Both selectable gains must scale the two S0 terms, independent of P3/B7.
 eye_stack_base_gain=.6f;check_pd(5,10);check_pd(5,11);
 check_pd(4,8);check_pd(4,9);
 check_pd(2,12);check_pd(2,13);check_pd(4,12);check_pd(4,13);
 puts("PASS actual C: 14 isolated P/D terms, G1 and B1 axes, P3 at both stations and S0 gain; wire XY retained");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='camera_axis_route_') as folder:
 p=Path(folder)
 for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:shutil.copy2(ROOT/'USER'/name,p/name)
 (p/'host.h').write_text(data['HEAD'],encoding='utf-8')
 for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:(p/name).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
