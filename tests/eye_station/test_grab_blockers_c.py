"""Real grab code: reach boundary must not prohibit aligned pickup; close needs actual arm arrival."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
code=data['MAIN'].split('int main(void){')[0]+r'''
static void pickup(float ext,uint8_t state){
 reset(1);eye_home_done=1;circle_ready=1;pos.x=pos.y=pos.yaw=0;
 home_x=home_y=home_yaw=base_forward=base_right=forward_limit=0;
 arm_ext_now=ext;arm_lift_now=state==3?eye_grab.approach_lift:eye_grab.contact_lift;arm_yaw_now=arm_work_yaw;
 ext_motor.Speed=lift_motor.Speed=gimbal_motor.Speed=0;ArmMotor_Hold();Enter(state);
}
static void image(void){us+=5000;seq++;frame(1,1,lroundf(eye_grab.target_v),lroundf(eye_grab.target_u),1,1,1);}
int main(void){
 pickup(eye_ext_max,2);int old=close_calls;
 for(int n=0;n<eye_min_frames;n++){image();EyeStation_Grab();}
 assert(eye_step==5&&close_calls==old+1); // old code moves to G3 forever at max.
 pickup(eye_ext_max,3);
 for(int n=0;n<eye_min_frames;n++){image();EyeStation_Grab();}
 assert(eye_step==2); // aligned max is valid, not permanently forbidden.
 pickup(100,2);image();eye_stable=eye_min_frames;last_count=eye_object.count;
 old=close_calls;ext_motor.Out_Angle=arm_ext_now+10;EyeStation_Grab();assert(eye_step==2&&close_calls==old);
 ext_motor.Out_Angle=arm_ext_now;for(int n=0;n<eye_min_frames;n++){image();EyeStation_Grab();}assert(eye_step==5&&close_calls==old+1);
 // Fixed mode shares the actual extension/lift closure gate.
 pickup(100,2);eye_grab_fixed_mode=1;fixed_started=1;image();eye_stable=eye_min_frames;last_count=eye_object.count;
 old=close_calls;for(int n=0;n<eye_min_frames;n++){image();EyeStation_Grab();}assert(eye_step==5&&close_calls==old+1);eye_grab_fixed_mode=0;
 // Current source coordinates are already canonical: old reversal flags cannot reverse home return.
 for(int flags=0;flags<4;flags++){
  field_reverse_x=flags&1;field_reverse_y=(flags>>1)&1;pos.x=pos.y=pos.yaw=home_yaw=0;
  BaseAt(0,10);assert(vx==0&&vy<0);BaseAt(10,0);assert(vx<0&&vy==0);
 }
 puts("PASS actual grab blockers: aligned max can close and exit follow, actual ext/lift gate, no new yaw gate, both modes, canonical base home return unaffected by old flags");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='grab_blockers_')as folder:
 p=Path(folder)
 for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:shutil.copy2(ROOT/'USER'/name,p/name)
 (p/'host.h').write_text(data['HEAD'],encoding='utf-8')
 for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:(p/name).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
