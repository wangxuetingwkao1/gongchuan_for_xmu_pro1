"""Actual C: only first P3 calibrates heading; 999 preserves XY; later pieces hold it."""
from pathlib import Path
import ast
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
parts = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
         if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
         and n.targets[0].id in ('HEAD', 'MAIN')}
prefix = parts['MAIN'].split('int main(void){')[0]
prefix = prefix.replace('Vec3 Cam_Vec_To_Base(Vec3 v){return v;}',
                        'Vec3 Cam_Vec_To_Base(Vec3 v){return (Vec3){v.y,v.x,0};}')
code = prefix + r'''
static void yaw_frame(int x,int y,int wire_yaw){
 us+=30000;pos.t_us=us;seq++;
 uint8_t d[12]={seq,EyeStation_VisionJob(),0x21,eye_target_label};
 d[4]=x&255;d[5]=(uint16_t)x>>8;d[6]=y&255;d[7]=(uint16_t)y>>8;
 d[8]=wire_yaw&255;d[9]=(uint16_t)wire_yaw>>8;d[10]=eye_station;
 EyeLink_Frame(0x35,d,12,us);EyeStation_Update();
}
static void view_ready(void){
 eye_substep=3;ArmPose view=Pose(arm_work_yaw,Setting()->observe_ext,Setting()->observe_lift);
 arm_yaw_now=view.yaw;arm_ext_now=view.ext;arm_lift_now=view.lift;
 ArmPose_Move(view);gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 PlaceResetControl();
}
int main(void){
 EyeStation_OnQr("412+321+214+312",15);
 eye_align_yaw_dead=.5f;eye_stack_yaw_dead=.5f;eye_stack_min_frames=2;eye_align_dead=3;
 eye_align_yaw_kd=eye_stack_yaw_d=0;eye_align_yaw_gain=1;
 for(int station=2;station<=4;station+=2){
  float route=station==2?180:90;
  test_nav_targets[station==2?4:5].yaw=route;
  pos.yaw=route-10;pos.valid=1;reset(station);Enter(3);view_ready();
  Setting()->target_v=15;Setting()->target_u=31;
  uint32_t old_rx=eye_rx_count;
  yaw_frame(25,31,32767);
  assert(eye_rx_count==old_rx+1&&eye_wire.yaw==999&&eye_object.yaw==999);
  assert(eye_du==0&&eye_dv==-10&&eye_place_yaw_mode==0&&eye_work_yaw==route);
  assert(eye_step==3); /* Invalid yaw does not invalidate usable XY. */

  yaw_frame(15,31,200);
  float recorded=route-12;
  assert(eye_step==3&&eye_block==92&&eye_place_yaw_mode==1&&wz<0);
  assert(fabsf(eye_work_yaw-recorded)<.001f&&eye_place_yaw_error==-2);
  pos.yaw-=1;us+=5000;pos.t_us=us;EyeStation_Update();
  assert(fabsf(eye_work_yaw-recorded)<.001f); /* Never integrate a cached frame repeatedly. */
  yaw_frame(15,31,32767);
  assert(eye_place_yaw_mode==2&&fabsf(eye_work_yaw-recorded)<.001f&&wz<0);
  pos.yaw=recorded;
  yaw_frame(15,31,0);assert(eye_step==3&&eye_stable==1&&eye_place_yaw_mode==1);
  yaw_frame(15,31,0);assert(eye_step==4&&eye_substep==0);

  /* Once P3 finishes, even a fresh different visual yaw cannot move the reference. */
  pos.yaw=recorded+2;yaw_frame(15,31,-1000);
  assert(eye_step==4&&eye_substep==0&&eye_place_yaw_mode==2&&wz<0);
  assert(fabsf(eye_work_yaw-recorded)<.001f);
  assert(fabsf(lift_motor.Out_Angle-Setting()->observe_lift)<.001f);
  for(int item=1;item<=2;item++){
   eye_item=item;NewItem();Enter(3);view_ready();pos.yaw=recorded;
   yaw_frame(15,31,2000);
   assert(eye_step==3&&eye_stable==1&&eye_place_yaw_mode==2&&wz==0);
   assert(fabsf(eye_work_yaw-recorded)<.001f);
   yaw_frame(15,31,-2000);assert(eye_step==4);
   assert(fabsf(eye_work_yaw-recorded)<.001f);
  }
  eye_cmd=3;EyeStation_Update();eye_cmd=1;EyeStation_Update();
  assert(eye_work_yaw==route&&eye_place_yaw_mode==0);
 }
 /* Wire 999 is a valid 9.99 degrees, not the invalid marker. */
 reset(2);Enter(3);view_ready();yaw_frame(15,31,999);
 assert(fabsf(eye_object.yaw-9.99f)<.001f&&eye_place_yaw_mode==1);
 /* Any other out-of-range yaw is invalid too; XY must remain usable. */
 reset(2);Enter(3);view_ready();yaw_frame(25,31,20000);
 assert(eye_object.yaw==999&&eye_rx_reason==0&&eye_step==3&&eye_place_yaw_mode==0);
 assert(eye_du==0&&eye_dv==-10);
 yaw_frame(25,31,-20001);
 assert(eye_object.yaw==999&&eye_rx_reason==0&&eye_step==3);
 puts("PASS first-piece visual yaw, +/- direction, 999 wire marker and XY, invalid 32767/range keeps XY, one update per frame, later pieces/global hold, restart reset");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='place_visual_first_') as directory:
    tmp = Path(directory)
    for name in ['eye_station.c', 'eye_params.c', 'eye_link.c', 'arm_preset.c',
                 'eye_station.h', 'eye_link.h', 'arm_preset.h']:
        shutil.copy2(ROOT / 'USER' / name, tmp / name)
    (tmp / 'host.h').write_text(parts['HEAD'], encoding='utf-8')
    for name in ['rcs.h', 'arm_motor.h', 'loc_source.h', 'coord_tf.h', 'agv_mission.h',
                 'agv_actions.h', 'vision_cmd.h', 'screen_hmi.h', 'vision_comm.h',
                 'mechanism_control.h', 'agv_navigation.h', 'route_exec.h']:
        (tmp / name).write_text('#include "host.h"\n', encoding='utf-8')
    (tmp / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-Wno-misleading-indentation',
                    '-Wno-unused-function', '-I', str(tmp), str(tmp / 'test.c'), '-lm',
                    '-o', str(tmp / 'test.exe')], check=True)
    subprocess.run([str(tmp / 'test.exe')], check=True)
