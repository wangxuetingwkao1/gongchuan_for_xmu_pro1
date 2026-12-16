"""Real station code: separate X/right and Y/down must command the correct axes."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
code=data['MAIN'].split('int main(void){')[0]+r'''
static void check_axis(uint8_t station,uint8_t x_axis){
 reset(station);volatile EyeSetting*p=Setting();
 /* Wire XY is integer mm: remove sub-mm rounding error only in this axis-isolation fixture. */
 p->target_v=p->contact_v=roundf(p->target_v);p->target_u=p->contact_u=roundf(p->target_u);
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
 reset(station);volatile EyeSetting*p=Setting();
 volatile float *gain[]={&eye_grab_kp_v,&eye_grab_kd_v,&eye_grab_kp_u,&eye_grab_kd_u,
   &eye_back_kp_u,&eye_back_kd_u,&eye_back_kp_v,&eye_back_kd_v,
   &eye_align_kp,&eye_align_kd,&eye_stack_align_kp,&eye_stack_align_kd};
 for(int i=0;i<12;i++)*gain[i]=0;
 *gain[term]=.01f;
 arm_ext_now=70;arm_yaw_now=arm_work_yaw;arm_lift_now=p->observe_lift;
 last_count=0;grab_tracking=back_track_ready=align_prev_valid=0;
 for(int j=0;j<2;j++){
  seq++;us+=40000;
  frame(eye_target,1,lroundf(p->target_v)-10-j,lroundf(p->target_u)-10-j,eye_target_label,EyeStation_VisionJob(),station);
  if(station==1)assert(GrabTrack());
  else if(station==3)assert(TrackArm(p));
  else {eye_object.received_us=us;AlignCameraMove((Vec3){.x=10+j,.y=10+j},station==5,0);}
 }
 if(term>=8){float want=(term%2?.25f:.11f)*(station==5?.6f:1.f);
  assert(fabsf(align_target_x+want)<.001f&&fabsf(align_target_y+want)<.001f);return;}
 float x=station==1?grab_goal_v:eye_back_goal_yaw-arm_yaw_now;
 float y=station==1?grab_goal_u:eye_back_goal_ext-arm_ext_now;
 assert((fabsf(x)>.01f)==(term%4<2));assert((fabsf(y)>.01f)==(term%4>=2));
}
int main(void){
 assert(isfinite(eye_grab.target_v)&&isfinite(eye_grab.target_u));
 // Circle parameters remain legacy fields; no longer gate the grab.
 assert(fabsf(eye_back.target_v+.8f)<.001f&&fabsf(eye_back.target_u-6.6f)<.001f);
 assert(fabsf(eye_stack.target_v+2.7f)<.001f&&fabsf(eye_stack.target_u-8.2f)<.001f);
 check_axis(1,1);check_axis(1,0);check_axis(3,1);check_axis(3,0);check_axis(5,1);check_axis(5,0);
 for(int i=0;i<12;i++)check_pd(i<4?1:i<8?3:i<10?2:5,i);
 check_pd(4,8);check_pd(4,9);
 puts("通过：逐项仅打开一个视觉增益，核对12项输出轴、暂存共用和码垛倍率");
 puts("PASS actual C: X/right controls chassis lateral or gimbal; Y/down controls extension only; wire fields unmodified; current grab targets retained; other measured targets preserved");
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
