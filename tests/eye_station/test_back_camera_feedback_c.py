"""Back tracking with the actual camera kinematics and current calibration.

Checks software frame consistency, not physical installation calibration.
"""
from pathlib import Path
import ast
import sys
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
fixture = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
           if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
           and n.targets[0].id in ('HEAD', 'MAIN')}
STATION = int(sys.argv[1]) if len(sys.argv) > 1 else 3
assert STATION in (3, 5)
coord = (ROOT/'USER/coord_tf.c').read_text(encoding='utf-8')


def function(name):
    match = re.search(r'^(?:static )?(?:void|Vec3) '+name+r'\([^;]*?\)\s*\{', coord, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (coord[end] == '{') - (coord[end] == '}')
        end += 1
    return coord[match.start():end]


camera = '\n'.join(re.search(r'^float '+n+r'\b[^;]*;', coord, re.M).group(0) for n in
                   ['grip_org', 'cam_grip_offset', 'c2g_t', 'c2g_r', 'cam_yaw',
                    'base_gim_yaw_deg', 'base_gim_t', 'gim_dir'])
camera += '\n'+'\n'.join(function(n) for n in ['Rotate', 'CameraVector', 'Cam_Set_Yaw',
                           'Cam_To_Grip', 'Cam_To_Gim', 'Cam_Vec_To_Base', 'Cam_To_Base'])
code = fixture['MAIN'].split('int main(void){')[0]
code = code.replace('Vec3 Cam_Vec_To_Base(Vec3 v){return v;}', camera)
code += ('\n#define CHECK_STATION %d\n#define CHECK_TYPE %d\n' % (STATION, 3 if STATION == 3 else 4))
code += r'''
/* Project a fixed world point into the camera after actual arm motion.
   Forward/left -> world back/right, with whole-car CCW heading. */
static Vec3 to_world(Vec3 b,float heading){
 float c=cosf(heading*DEG2RAD),s=sinf(heading*DEG2RAD);
 return(Vec3){-c*b.x+s*b.y,-s*b.x-c*b.y,b.z};
}
static Vec3 image(Vec3 world,float heading){
 float c=cosf(heading*DEG2RAD),s=sinf(heading*DEG2RAD);
 Vec3 body={-c*world.x-s*world.y,s*world.x-c*world.y,world.z};
 Vec3 zero=Cam_To_Base((Vec3){0,0,0});
 Vec3 ax=Cam_Vec_To_Base((Vec3){1,0,0}),ay=Cam_Vec_To_Base((Vec3){0,1,0});
 float x=body.x-zero.x,y=body.y-zero.y;
 return(Vec3){x*ax.x+y*ax.y,x*ay.x+y*ay.y,0};
}
static void ready(int heading,int ring){
 pos.x=pos.y=0;pos.yaw=heading;vx=vy=wz=0;
 if(CHECK_STATION==3){
  /* Run B7 and B0 with the actual first-ring mapping, not a forced B1. */
  for(int i=0;i<3;i++)eye_rings[0][i]=(ring-1+i)%3+1;
  reset(3);assert(eye_step==7&&EyeStation_VisionJob()==0);
  int n=1500;
  while(eye_step!=1&&eye_step<250&&--n)tick(1);
  assert(n>0&&eye_step==1&&eye_ring==ring&&EyeStation_VisionJob()==1);
  assert(fabsf(arm_ext_now-eye_back.ring_ext[ring-1])<1.5f);
  assert(fabsf(arm_yaw_now-arm_work_yaw-eye_back.ring_yaw[ring-1])<.6f);
 }else{
  /* Optional station 5 run covers the shared arm helper only. Stack S0
     itself moves the chassis and is exercised by test_camera_chassis_axes_c. */
  test_nav_targets[9].yaw=heading;reset(5);Enter(1);
  arm_yaw_now=arm_work_yaw;arm_ext_now=70;arm_lift_now=eye_stack.approach_lift;ArmMotor_Hold();
 }
}
int main(void){
 const int confirm=CHECK_STATION==3?eye_back_min_frames:eye_min_frames;
 assert(confirm>=1);
 volatile EyeSetting*p=CHECK_STATION==3?&eye_back:&eye_stack;
 assert(p->gain_u>0&&p->gain_v>0);
 int cases=0;
 for(int ring=1;ring<=(CHECK_STATION==3?3:1);ring++)
 for(int h=0;h<4;h++)for(int axis=0;axis<3;axis++)for(int sign=-1;sign<=1;sign+=2){
  ready(h*90,ring);
  Vec3 first={p->target_v+(axis!=1?10*sign:0),p->target_u+(axis!=0?10*sign:0),0};
  Vec3 target=to_world(Cam_To_Base(first),pos.yaw);
  int settled=0,inside=0;
  for(int j=0;j<250;j++){
   Vec3 obs=image(target,pos.yaw);us+=30000;seq++;
   frame(CHECK_TYPE,1,lroundf(obs.x),lroundf(obs.y),eye_target_label,EyeStation_VisionJob(),CHECK_STATION);
   assert(eye_rx_reason==0&&TrackArm(p));
   float yaw=gimbal_tar,ext=ext_motor.Out_Angle;
   inside=InWindow(p)?inside+1:0;assert(eye_stable==inside);
   assert(TrackArm(p));assert(gimbal_tar==yaw&&ext_motor.Out_Angle==ext&&eye_stable==inside);
   assert(fabsf(yaw-arm_yaw_now)<=p->max_step_deg+.001f);
   assert(fabsf(ext-arm_ext_now)<=p->max_step_mm+.001f);
   assert(ext>=eye_ext_min&&ext<=eye_ext_max);
   arm_yaw_now=yaw;arm_ext_now=ext;
   if(InWindow(p)&&eye_stable>=confirm){settled=1;break;}
  }
  if(!settled)printf("not converged heading=%d axis=%d sign=%d dx=%f dy=%f\n",h*90,axis,sign,eye_dv,eye_du);
  assert(settled);cases++;
  if(CHECK_STATION==3){EyeStation_Update();assert(eye_step==2&&vx==0&&vy==0);}
  BaseAt(home_x,home_y);assert(vx==0&&vy==0&&wz==0);
 }
 /* Signed one-axis routing: a camera-X error cannot change extension;
    a camera-Y error cannot change the gimbal target. */
 ready(0,2);
 seq++;frame(CHECK_TYPE,1,lroundf(p->target_v+20),lroundf(p->target_u),eye_target_label,EyeStation_VisionJob(),CHECK_STATION);
 TrackArm(p);us+=5000;TrackArm(p);assert(gimbal_tar<arm_yaw_now);assert(fabsf(ext_motor.Out_Angle-arm_ext_now)<.2f);
 us+=(uint32_t)(eye_frame_ms/5+1)*5000U;assert(!TrackArm(p)); /* preserve 5 ms fixture clock */
 ready(0,2);
 seq++;frame(CHECK_TYPE,1,lroundf(p->target_v),lroundf(p->target_u+20),eye_target_label,EyeStation_VisionJob(),CHECK_STATION);
 assert(TrackArm(p));us+=5000;assert(TrackArm(p));
 assert(ext_motor.Out_Angle<arm_ext_now&&fabsf(gimbal_tar-arm_yaw_now)<.01f);
 printf("PASS station %d camera feedback: %d world-heading/XY cases converge in actual camera model; one goal per new frame with smooth output, limits, base hold and stale rejection; physical mounting still requires measurement\n",CHECK_STATION,cases);
}
'''
with tempfile.TemporaryDirectory(prefix='back_camera_') as folder:
    p = Path(folder)
    for n in ['eye_station.c', 'eye_station.h', 'eye_params.c', 'arm_preset.c',
              'arm_preset.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT/'USER'/n, p/n)
    (p/'host.h').write_text(fixture['HEAD'], encoding='utf-8')
    for n in ['rcs.h', 'agv_actions.h', 'agv_mission.h', 'agv_navigation.h',
              'arm_motor.h', 'coord_tf.h', 'loc_source.h', 'screen_hmi.h',
              'vision_cmd.h', 'route_exec.h', 'vision_comm.h', 'mechanism_control.h']:
        (p/n).write_text('#include "host.h"\n', encoding='utf-8')
    (p/'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-Wno-unused-function', '-Wno-unused-but-set-variable',
                    '-I', str(p), str(p/'test.c'), '-lm', '-o', str(p/'test.exe')], check=True)
    subprocess.run([str(p/'test.exe')], check=True)
