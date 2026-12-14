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
 assert(station==1?GrabTrack(1):TrackArm(p));
 if(station==1){for(int i=0;i<5;i++){us+=5000;assert(GrabTrack(1));}}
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
int main(void){
 assert(isfinite(eye_grab.target_v)&&isfinite(eye_grab.target_u));
 // Circle parameters remain legacy fields; no longer gate the grab.
 assert(fabsf(eye_back.target_v+.8f)<.001f&&fabsf(eye_back.target_u-6.6f)<.001f);
 assert(fabsf(eye_stack.target_v+2.7f)<.001f&&fabsf(eye_stack.target_u-8.2f)<.001f);
 check_axis(1,1);check_axis(1,0);check_axis(3,1);check_axis(3,0);check_axis(5,1);check_axis(5,0);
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
