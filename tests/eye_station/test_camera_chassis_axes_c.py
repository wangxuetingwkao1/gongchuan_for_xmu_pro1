"""Actual camera matrix + station alignment + chassis adapter, no hardware.

The recorded stationary-ring response is image X increasing with body-right
motion and image Y decreasing with body-forward motion.  Test that independent
plant response, rather than stubbing the camera transform as the identity.
"""
from pathlib import Path
import ast
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
fixture = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
           if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
           and n.targets[0].id in ('HEAD', 'MAIN')}


def function(source, name):
    match = re.search(r'^(?:static )?(?:void|Vec3) ' + name + r'\([^;]*?\)\s*\{', source, re.M)
    assert match, name
    depth = 1
    end = match.end()
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]


coord = (ROOT / 'USER/coord_tf.c').read_text(encoding='utf-8')
base = (ROOT / 'RCSLIB/RCS_BaseMove.c').read_bytes().decode('gbk', errors='replace')
camera = '\n'.join(re.search(r'^float ' + name + r'\b[^;]*;', coord, re.M).group(0)
                   for name in ('c2g_r', 'cam_yaw', 'base_gim_yaw_deg', 'gim_dir'))
camera += '\n' + '\n'.join(function(coord, n) for n in
                           ('Rotate', 'CameraVector', 'Cam_Set_Yaw', 'Cam_Vec_To_Base'))
code = fixture['MAIN'].split('int main(void){')[0]
code = code.replace('Vec3 Cam_Vec_To_Base(Vec3 v){return v;}', camera)
code = code.replace('void BaseMove_BackRight(float back,float right,float z){vx=-back;vy=-right;wz=z;}', r'''
static float filter_front, filter_left;
uint8_t AgvField_FilterBodyMotion(float*x,float*y,float*z){
 filter_front=*x;filter_left=*y;(void)z;return 1;
}
static void BaseMove_Output(float x,float y,float z){vx=x;vy=y;wz=z;}
''' + function(base, 'BaseMove_BackRight'))
code += r'''
int main(void){
 eye_align_x=eye_align_y=0;eye_align_x_dir=eye_align_y_dir=1;
 eye_align_gain=1;eye_base_hold_speed=100;
 for(int station=2;station<=5;station++){
  if(station==3)continue;
  for(int heading=0;heading<4;heading++)for(int g=0;g<3;g++)for(int axis=0;axis<2;axis++)for(int sign=-1;sign<=1;sign+=2){
   reset(station);Enter(0);pos.yaw=heading*90;
   float angle=(g-1)*90.f,c=cosf(angle*DEG2RAD),s=sinf(angle*DEG2RAD);
   arm_yaw_now=arm_work_yaw+angle;
   float ix=axis?0:sign*20,iy=axis?sign*20:0;
   seq++;frame(eye_target,1,(int)ix,(int)iy,eye_target_label,1,station);
   eye_object.yaw=0;assert(!AlignBase(1));
   /* Measured camera installation at work angle: +imageX is body-left,
      +imageY is body-forward. Gimbal rotates that basis, world yaw does not. */
   float right=-ix*c-iy*s,front=-ix*s+iy*c;
   assert(fabsf(vx-right)<.001f&&fabsf(vy-front)<.001f);
   assert(fabsf(filter_front-front)<.001f&&fabsf(filter_left+right)<.001f);
   /* Independent camera response to actual body displacement: both errors shrink. */
   float local_right=c*vx+s*vy,local_front=-s*vx+c*vy;
   assert(hypotf(ix+.1f*local_right,iy-.1f*local_front)<hypotf(ix,iy));
  }
 }
 /* The raw-disc circle uses the same camera/body adapter, without visual yaw. */
 reset(1);Enter(1);pos.yaw=home_yaw=180;arm_yaw_now=arm_work_yaw;
 eye_circle_stop_v=eye_circle_stop_u=0;eye_circle_gain=1;
 seq++;frame(6,1,20,0,0,EyeStation_VisionJob(),1);
 assert(!AlignCircle());assert(fabsf(vx+20)<.001f&&fabsf(vy)<.001f);
 us+=(uint32_t)(eye_frame_ms*1000)+1;AlignCircle();assert(vx==0&&vy==0&&wz==0);
 puts("PASS real camera/station/chassis adapter: 144 axis cases, yaw 0/90/180/270, gimbal +/-90, negative feedback and stale stop");
}
'''
with tempfile.TemporaryDirectory(prefix='camera_chassis_') as folder:
    p = Path(folder)
    for name in ['eye_station.c', 'eye_station.h', 'eye_params.c', 'arm_preset.c',
                 'arm_preset.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT / 'USER' / name, p / name)
    if len(sys.argv) > 1:
        shutil.copy2(sys.argv[1], p / 'eye_station.c')
    (p / 'host.h').write_text(fixture['HEAD'], encoding='utf-8')
    for name in ['rcs.h', 'agv_actions.h', 'agv_mission.h', 'agv_navigation.h',
                 'arm_motor.h', 'coord_tf.h', 'loc_source.h', 'screen_hmi.h',
                 'vision_cmd.h', 'route_exec.h', 'vision_comm.h', 'mechanism_control.h']:
        (p / name).write_text('#include "host.h"\n', encoding='utf-8')
    (p / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-Wno-unused-function',
                    '-I', str(p), str(p / 'test.c'), '-lm', '-o', str(p / 'test.exe')], check=True)
    subprocess.run([str(p / 'test.exe')], check=True)
