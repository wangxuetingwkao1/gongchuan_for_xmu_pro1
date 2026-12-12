"""Actual grab gate -> exact reason; diagnostics must not change advancement."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
observe=(ROOT/'USER/agv_observe.c').read_text(encoding='utf-8')
start=observe.index('static void Read_Eye_Grab(');i=observe.index('{',start)+1;depth=1
while depth:
 depth+=(observe[i]=='{')-(observe[i]=='}');i+=1
observer=observe[start:i]
code=data['MAIN'].split('int main(void){')[0]+'\n#include "agv_observe.h"\nfloat arm_ext_error,arm_lift_error;\n'+observer+r'''
static void circle(int x,int y,uint8_t flags){us+=10000;seq++;frame(6,flags,x,y,0,1,1);EyeStation_Grab();}
static void object(uint8_t flags){us+=10000;seq++;frame(1,flags,20,30,1,1,1);EyeStation_Grab();}
int main(void){
 reset(1);eye_home_done=1;circle_ready=0;home_yaw=pos.yaw=0;Enter(1);
 EyeStation_Grab();assert(eye_step==1&&eye_block==1);
 circle(0,0,0);assert(eye_block==3&&eye_step==1);
 circle(0,0,3);assert(eye_block==4&&eye_step==1);
 circle((int)eye_circle_stop_v+10,(int)eye_circle_stop_u,1);
 assert(eye_block==21&&fabsf(eye_block_actual-10)<.01&&eye_block_limit==eye_circle_dead);
 pos.yaw=1;circle((int)eye_circle_stop_v,(int)eye_circle_stop_u,1);
 assert(eye_block==22&&eye_block_actual==1&&eye_block_limit==.5f);
 pos.yaw=0;circle((int)eye_circle_stop_v,(int)eye_circle_stop_u,1);
 assert(eye_block==23&&eye_block_actual==1&&eye_block_limit==eye_min_frames);
 for(int n=1;n<eye_min_frames;n++)circle((int)eye_circle_stop_v,(int)eye_circle_stop_u,1);
 assert(circle_ready&&eye_step==1);
 EyeStation_Grab();assert(eye_block==11);
 object(0);assert(eye_block==13);
 object(3);assert(eye_block==14);
 object(5);assert(eye_block==15);
 object(1);assert(eye_block==24&&eye_stable==1);
 us+=(uint32_t)(eye_frame_ms*1000)+1;EyeStation_Grab();
 assert(eye_block==16&&eye_block_actual>eye_block_limit&&eye_step==1);
 AgvObserve_State observed={0};eye_step=3;eye_block=14;eye_wait=105;
 Read_Eye_Grab(&observed,us);assert(observed.step==3&&(observed.reason&OBS_VISION));
 eye_step=1;eye_block=21;eye_wait=103;eye_block_actual=45.4f;eye_block_limit=3;
 observed=(AgvObserve_State){0};Read_Eye_Grab(&observed,us);
 assert(observed.step==1&&(observed.reason&OBS_XY)&&fabsf(observed.xy_mm-45.4f)<.001f&&observed.xy_limit==3);
 puts("PASS actual grab diagnostics: no adopted circle, invisible/clipped/ambiguous/stale observations, XY distance, yaw, stable frames, object gating; no new transition conditions");
}
'''
with tempfile.TemporaryDirectory(prefix='grab_conditions_')as d:
 p=Path(d)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h','agv_observe.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'rcs.h').write_text(data['HEAD'],encoding='utf-8')
 for n in ['agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "rcs.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
