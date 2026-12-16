"""Actual AlignBase yaw: invert place/temp visual term only; keep chassis hold; stack follows the same measured relative yaw convention."""
from pathlib import Path
import ast,subprocess,shutil,tempfile
ROOT=Path(__file__).resolve().parents[2]
t=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value)for n in t.body if isinstance(n,ast.Assign)and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
code=data['MAIN'].split('int main(void){')[0]+r'''
int main(void){
 for(int station=2;station<=5;station++){
  if(station==3||station==5)continue;
  reset(station);Enter(0);seq++;frame(eye_target,1,lroundf(eye_align_x),lroundf(eye_align_y),eye_target_label,1,station);
  eye_object.yaw=5;assert(!AlignBase(1));assert(wz<0);
  eye_object.yaw=-5;AlignBase(1);assert(wz>0);
  eye_object.yaw=eye_align_yaw_dead*.5f;AlignBase(1);assert(wz==0);
  us+=(uint32_t)(eye_frame_ms*1000)+1;AlignBase(1);assert(vx==0&&vy==0&&wz==0);
 }
 reset(2);home_x=home_y=home_yaw=0;pos.x=pos.y=0;pos.yaw=-5;
 BaseAt(0,0);assert(wz>0);pos.yaw=5;BaseAt(0,0);assert(wz<0);
 pos.x=3;pos.y=0;pos.yaw=eye_align_yaw_dead*.5f;assert(BaseAt(0,0)&&vx==0&&vy==0&&wz==0);
 pos.x=5;assert(!BaseAt(0,0)&&wz==0);
 pos.x=1;pos.yaw=2;assert(!BaseAt(0,0)&&vx==0&&vy==0&&wz!=0);
 puts("PASS actual place/temp visual yaw signs reversed; stack handled by entry-heading test, invalid-frame stop and localization hold yaw unchanged");
}
'''
with tempfile.TemporaryDirectory(prefix='place_yaw_')as d:
 p=Path(d)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(data['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
