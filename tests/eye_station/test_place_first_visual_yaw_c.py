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
static void yaw_frame_age(int x,int y,int wire_yaw,uint32_t age){
 us+=30000;pos.t_us=us;seq++;
 uint8_t d[12]={seq,EyeStation_VisionJob(),0x21,eye_target_label};
 d[4]=x&255;d[5]=(uint16_t)x>>8;d[6]=y&255;d[7]=(uint16_t)y>>8;
 d[8]=wire_yaw&255;d[9]=(uint16_t)wire_yaw>>8;d[10]=eye_station;
 EyeLink_Frame(0x35,d,12,us-age);EyeStation_Update();
}
static void yaw_frame(int x,int y,int wire_yaw){
 yaw_frame_age(x,y,wire_yaw,0);
}
/* Reach P3 through the actual P2 pickup, tray clearance and gimbal rotation. */
static void view_ready(void){
 int n=3000,rotating=0;
 float heading=eye_work_yaw;
 uint32_t accepted=eye_rx_count;
 while((eye_step!=3||eye_substep!=3)&&--n){
  assert(eye_step==2||eye_step==3);
  if(eye_step==3&&eye_substep==2&&fabsf(arm_yaw_now-arm_work_yaw)>1)rotating++;
  plant();
  uint32_t wire=eye_wire_count;
  yaw_frame(15,31,1500); /* A false tray ring with the correct label. */
  assert(eye_wire_count==wire+1&&eye_wire.seq==seq&&eye_rx_reason==10);
  assert(eye_rx_count==accepted&&!eye_object.count&&!eye_stable);
  assert(eye_work_yaw==heading&&eye_place_yaw_mode!=1&&!vx&&!vy&&!wz);
 }
 assert(n&&rotating&&arm_holding&&fabsf(arm_yaw_now-arm_work_yaw)<.6f);
 us+=5000;pos.t_us=us;EyeStation_Update();
 assert(eye_work_yaw==heading&&!eye_stable&&!vx&&!vy&&!wz);
}
int main(void){
 EyeStation_OnQr("412+321+214+312",15);
 eye_align_yaw_dead=.5f;eye_stack_yaw_dead=.5f;eye_stack_min_frames=2;
 eye_align_yaw_kd=eye_stack_yaw_d=0;eye_align_yaw_gain=1;
 for(int station=2;station<=4;station+=2){
  float route=station==2?180:90;
  test_nav_targets[station==2?4:5].yaw=route;
  float manual=station==2?-1.5f:3.25f;
  pos.yaw=manual;pos.valid=1;reset(station);
  assert(eye_work_yaw==manual&&eye_step==2);
  Setting()->target_v=15;Setting()->target_u=31;
  view_ready();
  uint32_t old_rx=eye_rx_count;
  /* Queued packet received before the pose became ready must not update heading. */
  yaw_frame_age(15,31,2500,45000);
  assert(eye_work_yaw==manual&&!eye_stable&&eye_rx_count==old_rx);
  seq+=150; /* Ignore the sequence of rejected packets while the arm was moving. */
  yaw_frame(25,31,32767);
  assert(eye_rx_count==old_rx+1&&eye_wire.yaw==999&&eye_object.yaw==999);
  assert(eye_du==0&&eye_dv==-10&&eye_place_yaw_mode==0&&eye_work_yaw==manual);
  assert(eye_step==3); /* Invalid yaw does not invalidate usable XY. */

  /* A Case hold or a station pause must not re-use a tray frame after resume. */
  for(int hold=0;hold<=1;hold++){
   if(hold)eye_hold_case=4;else eye_cmd=4;
   EyeStation_Update();old_rx=eye_rx_count;
   yaw_frame(15,31,1200);
   assert(eye_rx_reason==10&&eye_rx_count==old_rx&&!eye_stable);
   eye_cmd=5;EyeStation_Update();tick(0);
   assert(!eye_stable&&!eye_paused&&eye_work_yaw==manual&&!vx&&!vy&&!wz);
  }
  /* Loss of actual pose invalidates both XY and yaw, including the last accepted frame. */
  yaw_frame(15,31,0);assert(eye_stable==1&&eye_place_yaw_mode==1);
  arm_yaw_now=arm_work_yaw+5;
  us+=5000;pos.t_us=us;EyeStation_Update();
  assert(!eye_stable&&!EyeLink_VisiblePlace(&eye_object)&&!vx&&!vy);
  old_rx=eye_rx_count;
  yaw_frame(15,31,-1300);
  assert(eye_rx_reason==10&&eye_rx_count==old_rx&&eye_work_yaw==manual&&!eye_stable);
  for(int i=0;i<8;i++)tick(0);
  assert(eye_step==3&&eye_substep==3&&!eye_stable&&eye_work_yaw==manual);
  seq+=150;
  yaw_frame(15,31,200);
  float recorded=manual-2;
  assert(eye_step==3&&eye_block==92&&eye_place_yaw_mode==1&&wz<0);
  assert(fabsf(eye_work_yaw-recorded)<.001f&&eye_place_yaw_error==-2);
  pos.yaw-=1;us+=5000;pos.t_us=us;EyeStation_Update();
  assert(fabsf(eye_place_yaw_error+1)<.001f);
  assert(fabsf(eye_work_yaw-recorded)<.001f); /* Never integrate a cached frame repeatedly. */
  yaw_frame(15,31,32767);
  assert(eye_place_yaw_mode==2&&fabsf(eye_work_yaw-recorded)<.001f&&wz<0);
  pos.yaw=recorded;
  yaw_frame(15,31,0);assert(eye_step==3&&eye_stable==1&&eye_place_yaw_mode==1);
  yaw_frame(15,31,0);assert(eye_step==4&&eye_substep==0);

  /* Once P3 finishes, even a fresh different visual yaw cannot move the reference. */
  old_rx=eye_rx_count;pos.yaw=recorded+2;yaw_frame(15,31,-1000);
  assert(eye_rx_reason==10&&eye_rx_count==old_rx&&eye_wire.seq==seq);
  assert(eye_step==4&&eye_substep==0&&eye_place_yaw_mode==2&&wz<0);
  assert(fabsf(eye_work_yaw-recorded)<.001f);
  assert(fabsf(lift_motor.Out_Angle-Setting()->observe_lift)<.001f);
  assert(eye_ring==3&&!place_reference_valid);
  for(int item=1;item<=2;item++){
   eye_item=item;NewItem();Enter(2);pos.yaw=recorded;wz=0;view_ready();
   pos.x=25*item;pos.y=-35*item;pos.t_us=us;
   yaw_frame(15,31,2000);
   assert(eye_step==3&&eye_stable==1&&eye_place_yaw_mode==2&&wz==0);
   assert(fabsf(eye_work_yaw-recorded)<.001f);
   yaw_frame(15,31,-2000);assert(eye_step==4);
   assert(fabsf(eye_work_yaw-recorded)<.001f);
   /* Task 321: preserve physical ring 2 after ring 1; temporary station never seeds it. */
   if(station==2){
    assert(place_reference_valid&&place_reference_batch==1);
    assert(place_reference.x==25&&place_reference.y==-35&&place_reference.yaw==recorded);
   }else assert(!place_reference_valid);
  }
  pos.yaw=manual+3;
  reset(station);
  assert(eye_work_yaw==pos.yaw&&eye_place_yaw_mode==0);

  /* Automatic route retains its actual endpoint until the first visual correction. */
  eye_cmd=3;EyeStation_Update();
  test_nav_targets[station==2?4:5].yaw=route-45;
  pos.yaw=route;pos.t_us=us;EyeStation_SetRouteYaw(station,1,route);
  eye_cmd=1;EyeStation_Update();
  assert(eye_active&&eye_step==2&&eye_work_yaw==route);
  view_ready();
  pos.yaw=route-10;
  yaw_frame(25,31,32767);
  assert(eye_work_yaw==route&&eye_place_yaw_mode==0&&wz>0);
  yaw_frame(15,31,200);
  assert(fabsf(eye_work_yaw-(route-12))<.001f&&eye_place_yaw_mode==1&&wz<0);
  yaw_frame(15,31,32767);
  assert(fabsf(eye_work_yaw-(route-12))<.001f&&eye_place_yaw_mode==2);
 }
 /* 02:49:50 trace: -10.5 mm/s + -0.045 rad/s cancelled both rear wheels.
    Test X in both directions, no visual yaw, then a 0.6-degree residual. */
 for(int sign=-1;sign<=1;sign+=2){
  pos.yaw=0;reset(2);view_ready();float held=eye_work_yaw;
  pos.yaw=held-sign*1.72f;stack_yaw_ready=0;
  yaw_frame(15-sign*10,31,32767);
  assert(eye_block==131 && !vx && !vy && wz*sign>0 && !eye_stable);
  pos.yaw=held-sign*1.10f;yaw_frame(15-sign*10,31,32767);
  assert(eye_block==131 && !vx && !vy); // 滞回，避免擦过1.5度来回切换
  pos.yaw=held-sign*.7f;EyeStation_Update();assert(!vx&&!vy); // 旧图不恢复平移
  yaw_frame(15-sign*10,31,32767);assert(eye_block==91&&vy*sign<0);
  pos.yaw=held-sign*1.4f;stack_yaw_ready=0;
  for(int i=0;i<8;i++){
   yaw_frame(15-sign*10,31,32767);
   for(int j=0;j<5;j++){us+=5000;pos.t_us=us;EyeStation_Update();}
  }
  assert(fabsf(place_lat_cmd-12*sign)<.01f&&!vx&&EyeStation_PlaceDriveActive());
  assert(fabsf(wz*235-sign*5.4f)<.01f);
  assert(fabsf(place_lat_cmd-wz*235)>6.5f);
  assert(fabsf(PlaceMoveYaw(10.5f,0,.045f)*235-4.725f)<.001f);
  assert(fabsf(PlaceMoveYaw(0,10,.05f)-4.5f/235)<.0001f);
  eye_place_yaw_share=0;assert(fabsf(PlaceMoveYaw(10,0,.05f)-.05f)<.0001f);eye_place_yaw_share=.45f;
  pos.yaw=held-sign*.6f;stack_yaw_ready=0;
  yaw_frame(15,31,32767);
  assert(!vx&&!vy&&eye_block==92&&!eye_stable&&fabsf(wz-sign*.025f)<.0001f);
  assert(!EyeStation_PlaceDriveActive());
  yaw_frame(21,31,32767);
  assert(!vx&&!vy&&eye_block==92&&!eye_stable);
  pos.yaw=held;us+=5000;pos.t_us=us;EyeStation_Update();
  assert(!vx&&!vy&&!wz&&!eye_stable&&eye_step==3);
  yaw_frame(21,31,32767);assert(vy>0&&!wz&&eye_step==3&&!eye_stable);
  pos.yaw=held+2;stack_yaw_ready=0;
  yaw_frame(15,31,32767);yaw_frame(24,31,32767);
  assert(!vy&&!vx&&wz<0&&eye_block==131&&!eye_stable);
  eye_place_turn_first=0; yaw_frame(24,31,32767);
  assert(vy>0&&wz<0&&eye_block==91&&!eye_stable);
  eye_place_turn_first=1.5f;
  pos.yaw=held;stack_yaw_ready=0;
  yaw_frame(15,31,60);assert(!vx&&!vy&&eye_block==92&&fabsf(wz+.025f)<.0001f);
  yaw_frame(15,31,0);assert(eye_step==3&&eye_stable==1&&!wz);
  EyeStation_Update();assert(eye_step==3&&eye_stable==1);
  yaw_frame(15,31,0);assert(eye_step==4&&!vx&&!vy&&!wz);
 }
 /* Wire 999 is a valid 9.99 degrees, not the invalid marker. */
 reset(2);view_ready();yaw_frame(15,31,999);
 assert(fabsf(eye_object.yaw-9.99f)<.001f&&eye_place_yaw_mode==1);
 /* Any other out-of-range yaw is invalid too; XY must remain usable. */
 reset(2);view_ready();yaw_frame(25,31,20000);
 assert(eye_object.yaw==999&&eye_rx_reason==0&&eye_step==3&&eye_place_yaw_mode==0);
 assert(eye_du==0&&eye_dv==-10);
 yaw_frame(25,31,-20001);
 assert(eye_object.yaw==999&&eye_rx_reason==0&&eye_step==3);
 puts("PASS manual heading, tray/pose frame gate, first-piece visual yaw, +/- direction, 999 wire marker and XY, invalid 32767/range keeps XY, one update per frame, later pieces/global hold, restart reset");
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
