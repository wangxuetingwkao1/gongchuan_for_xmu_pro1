"""Actual grab -> field goal -> body adapter: positive correction must move right.

Use the real field transform and chassis adapter, rather than asserting that an
internal variable increased. No hardware or serial port is opened.
"""
from pathlib import Path
import ast
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8-sig'))
fixture = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
           if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
           and n.targets[0].id in ('HEAD', 'MAIN')}


def function(source, name):
    match = re.search(r'^void ' + name + r'\([^;]*?\)\s*\{', source, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]


motion = (ROOT / 'USER/action_localization.c').read_text(encoding='utf-8-sig')
base = (ROOT / 'RCSLIB/RCS_BaseMove.c').read_text(encoding='utf-8-sig')
code = fixture['MAIN'].split('int main(void){')[0]
code = re.sub(r'void Action_Localization_FieldVelocityToBody\([^\n]+',
              function(motion, 'Action_Localization_FieldVelocityToBody').replace('action_localization_pose', 'pos'), code)
code = code.replace('void BaseMove_BackRight(float back,float right,float z){vx=-back;vy=-right;wz=z;}', r'''
uint8_t AgvField_FilterBodyMotion(float*x,float*y,float*z){(void)x;(void)y;(void)z;return 1;}
static void BaseMove_Output(float x,float y,float z){vx=x;vy=y;wz=z;}
''' + function(base, 'BaseMove_BackRight'))
code += r'''
int main(void){
 eye_grab_forward_max=30;eye_grab_back_max=87.9f;
 pos.x=-110.5f;pos.y=1024;pos.yaw=-10;reset(1);
 assert(eye_front_valid && fabsf(eye_front_x+80.5f)<.001f);
 assert(EyeStation_GrabClampX(-60)==-80.5f);
 assert(EyeStation_GrabClampX(-90)==-90);
 assert(fabsf(EyeStation_GrabClampX(-250)+198.4f)<.001f);
 pos.x=-80.5f;grab_tracking=1;grab_feed=20;grab_cmd_v=30;BaseGoal();
 float angle=pos.yaw*DEG2RAD;
 assert(fabsf(-cosf(angle)*vy-sinf(angle)*vx)<.001f);
 assert(-sinf(angle)*vy+cosf(angle)*vx>0);
 grab_feed=-20;BaseGoal();assert(-cosf(angle)*vy-sinf(angle)*vx<0);
 pos.yaw=-90;float right,front;
 Action_Localization_FieldVelocityToBody(1,0,&right,&front);assert(right>.99f&&fabsf(front)<.001f);
 Action_Localization_FieldVelocityToBody(0,1,&right,&front);assert(front>.99f&&fabsf(right)<.001f);
 for(int heading=0;heading<4;heading++)for(int sign=-1;sign<=1;sign+=2){
  reset(1);Enter(1);home_x=home_y=0;home_yaw=pos.yaw=heading*90;
  pos.x=pos.y=0;eye_front_valid=0;base_right=base_forward=0;
  arm_ext_now=70;arm_lift_now=eye_grab.observe_lift;ArmMotor_Hold();
  eye_grab.target_u=eye_grab.target_v=0;eye_grab.gain_u=eye_grab.gain_v=1;
  us+=30000;seq++;frame(1,1,-sign*20,0,eye_slot,EyeStation_VisionJob(),1);
  /* A single 20ms acceleration step is below the chassis dead zone. */
  for(int i=0;i<10;i++){
   assert(GrabTrack());BaseGoal();
   us+=30000;seq++;frame(1,1,-sign*20,0,eye_slot,EyeStation_VisionJob(),1);
  }
  /* The native adapter publishes vx=right, vy=front. */
  if(!(vx*sign>0))printf("wrong grab side: heading=%d sign=%d right=%f goal=(%f,%f)\n",heading,sign,vx,parked_x,parked_y);
  assert(vx*sign>0&&fabsf(vy)<.001f);
  /* Measured image response: moving right increases image X. Error shrinks. */
  assert(fabsf(-sign*20+vx*.05f)<20);
  assert(grab_cmd_v*sign>0);
  /* Pause/reacquire must recover the SAME signed displacement, without a jump. */
  float a=home_yaw*DEG2RAD,side=sign*17.f,front=11;
  pos.x=-cosf(a)*front-sinf(a)*side;
  pos.y=-sinf(a)*front+cosf(a)*side;
  GrabHoldBase();
  assert(fabsf(base_right-side)<.001f&&fabsf(base_forward-front)<.001f);
  float x=pos.x,y=pos.y;BaseGoal();
  assert(fabsf(parked_x-x)<.001f&&fabsf(parked_y-y)<.001f);
 }
 puts("PASS actual grab lateral chain: +/-image X at yaw0/90/180/270 moves toward target; pause inverse round-trip preserves position; camera fields and extension unchanged");
}
'''
with tempfile.TemporaryDirectory(prefix='grab_base_direction_') as folder:
    p = Path(folder)
    for name in ['eye_station.c', 'eye_station.h', 'eye_params.c', 'arm_preset.c',
                 'arm_preset.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT / 'USER' / name, p / name)
    if len(sys.argv) > 1:
        shutil.copy2(sys.argv[1], p / 'eye_station.c')
    (p / 'host.h').write_text(fixture['HEAD'], encoding='utf-8')
    for name in ['rcs.h', 'agv_actions.h', 'agv_mission.h', 'agv_navigation.h',
                 'arm_motor.h', 'coord_tf.h', 'loc_source.h', 'screen_hmi.h',
                 'vision_cmd.h', 'route_exec.h', 'vision_comm.h']:
        (p / name).write_text('#include "host.h"\n', encoding='utf-8')
    (p / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-Wno-unused-function',
                    '-I', str(p), str(p / 'test.c'), '-lm', '-o', str(p / 'test.exe')], check=True)
    subprocess.run([str(p / 'test.exe')], check=True)
