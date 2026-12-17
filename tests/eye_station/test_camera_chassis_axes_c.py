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
/* Exercise the real stationary observation stage before injecting a target.
   In particular P2 and B0 do not accept camera frames. */
static void ready(int station,int heading){
 pos.x=pos.y=0;pos.yaw=heading;test_nav_targets[9].yaw=heading;
 vx=vy=wz=0;reset(station);
 int n=2000;
 if(station==3){
  while(eye_step==7 && !eye_substep && --n)tick(0);
  assert(n>0&&eye_step==7&&eye_substep==1);
 }else if(station==5){
  while(eye_step==0 && eye_wait!=4 && --n)tick(0);
  assert(n>0&&eye_step==0&&eye_wait==4);
 }else{
  while(eye_step<250 && (eye_step!=3||eye_substep!=3) && --n)tick(0);
  assert(n>0&&eye_step==3&&eye_substep==3);
 }
 assert(fabsf(arm_yaw_now-arm_work_yaw)<.6f);
}
int main(void){
 eye_align_x=eye_align_y=0;eye_align_x_dir=eye_align_y_dir=1;
 eye_align_kp=eye_stack_align_kp=1;eye_base_hold_speed=100;
 eye_stack_align_x=eye_stack_align_y=0;eye_stack_align_x_dir=eye_stack_align_y_dir=1;
 eye_align_accel=eye_stack_align_accel=eye_place_accel_ext=1000;
 eye_place_kp_v=1;eye_stack_base_gain=1;eye_stack_base_speed=100;
 int accepted=0,blocked=0;
 for(int station=2;station<=5;station++){
  for(int heading=0;heading<4;heading++)for(int g=0;g<3;g++)for(int axis=0;axis<2;axis++)for(int sign=-1;sign<=1;sign+=2){
   ready(station,heading*90);
   float angle=(g-1)*90.f,c=cosf(angle*DEG2RAD),s=sinf(angle*DEG2RAD);
   arm_yaw_now=arm_work_yaw+angle;
   volatile EyeSetting*p=Setting();
   float ix=axis?0:sign*20,iy=axis?sign*20:0;
   if(station!=5 && angle!=0){
    /* As soon as P3 or B7 is out of view, even a matching frame is wire-only. */
    EyeStation_Update();
    seq++;frame(eye_target,1,lroundf(p->target_v+ix),lroundf(p->target_u+iy),
               eye_target_label,EyeStation_VisionJob(),station);
    assert(eye_rx_reason==(station==3?11:10)&&eye_object.count==0);
    EyeStation_Update();assert(vx==0&&vy==0&&eye_stable==0);blocked++;
    continue;
   }
   float tx=station==5?eye_stack_align_x:p->target_v;
   float ty=station==5?eye_stack_align_y:p->target_u;
   seq++;frame(eye_target,1,lroundf(tx+ix),lroundf(ty+iy),eye_target_label,EyeStation_VisionJob(),station);
   assert(eye_rx_reason==0);
   for(int i=0;i<5;i++){
    us+=5000;
    /* S0 at +/-90 tests the transform in isolation. Actual S0 only
       calls AlignBase after the gimbal returns to the working angle. */
    if(station==5&&angle!=0)assert(!AlignBase(0));
    else EyeStation_Update();
   }
   float right=-ix*c-iy*s,front=-ix*s+iy*c;
   assert(fabsf(vx-right)<.001f&&fabsf(vy-front)<.001f);
   assert(fabsf(filter_front-front)<.001f&&fabsf(filter_left+right)<.001f);
   /* Independent camera response to actual body displacement: both errors shrink. */
   float local_right=c*vx+s*vy,local_front=-s*vx+c*vy;
   assert(hypotf(ix+.1f*local_right,iy-.1f*local_front)<hypotf(ix,iy));
   us+=(uint32_t)(eye_frame_ms*1000)+1;
   if(station==5&&angle!=0)assert(!AlignBase(0));
   else EyeStation_Update();
   assert(vx==0&&vy==0&&eye_stable==0);accepted++;
  }
 }
 assert(accepted==96&&blocked==96);
 puts("PASS real camera/station/chassis adapter: 96 negative feedback and stale stops, 96 P3/B7 off-angle rejections, four headings, S0 matrix +/-90");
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
