"""Actual C: rear placement safety order, fixed observation, XY, yaw, lower only."""
from pathlib import Path
import ast, shutil, subprocess, tempfile

ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
parts = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
         if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
         and n.targets[0].id in ('HEAD', 'MAIN')}
prefix = parts['MAIN'].split('int main(void){')[0]
# Real camera mapping at base_gim_yaw=180: camera X(right)/Y(down) -> base Y/X.
prefix = prefix.replace('Vec3 Cam_Vec_To_Base(Vec3 v){return v;}',
                        'Vec3 Cam_Vec_To_Base(Vec3 v){return (Vec3){v.y, v.x, 0};}')
# This regression checks the no-visual-yaw fallback; encode the explicit 999 sentinel.
prefix = prefix.replace('d[10]=station;', 'd[10]=station;if(type==2){d[8]=255;d[9]=127;}')
prefix = prefix.replace('void BaseMove_P2P(float x,float y,float z){','static unsigned writes;void BaseMove_P2P(float x,float y,float z){writes++;')
prefix = prefix.replace('void BaseMove_BackRight(float back,float right,float z){','void BaseMove_BackRight(float back,float right,float z){writes++;')
code = prefix + r'''
static void observe(int x,int y,int valid){
 us+=30000;seq++;pos.t_us=us;
 frame(2,valid,x,y,eye_target_label,EyeStation_VisionJob(),eye_station);
 EyeStation_Update();
}
/* RouteExec uses the route-end heading before requesting automatic station start. */
static void start_route(int station,int batch,float yaw){
 eye_cmd=3;EyeStation_Update();ArmPreset_Cancel();arm_holding=0;
 eye_station=station;eye_batch=batch;eye_setup_ready=eye_task_valid=1;eye_auto_back=0;mis_stop=0;
 EyeStation_SetRouteYaw(station,batch,yaw);
 eye_cmd=1;EyeStation_Update();
 assert(eye_active&&eye_work_yaw==yaw);
}
int main(void){
 assert(fabsf(eye_align_dead-4)<.001f&&fabsf(eye_align_kp-1.05f)<.001f);
 assert(fabsf(eye_align_min_speed-6)<.001f&&fabsf(eye_align_kd-.04f)<.001f);
 assert(eye_stack_min_frames==2&&eye_stack_yaw_dead==.5f&&eye_align_yaw_dead==.5f);
 /* 本测试只固定观察目标与到位窗口，取料角度/等待沿用当前现场参数。 */
 eye_place_fixed_ext=139.71f;
 eye_place.observe_ext=eye_temp.observe_ext=52.15f;eye_place_min_ext=eye_place_retract_ext=54;
 eye_place.observe_lift=eye_temp.observe_lift=0;
 eye_place.contact_lift=eye_temp.contact_lift=167.04f;
 eye_place.target_v=eye_temp.target_v=15;eye_place.target_u=eye_temp.target_u=31;
 eye_stack_align_dead=3;eye_stack_min_frames=2;
 EyeStation_OnQr("412+321+214+312",15);
 /* P2 后爪取料：后爪版姿态、张爪角和料盘角。 */
 ArmPreset_Cancel();eye_active=eye_test_active=arm_holding=0;eye_station=2;eye_slot=2;eye_item=0;
 arm_yaw_now=arm_ext_now=arm_lift_now=0;gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;ArmMotor_Hold();
 ArmPreset_Start(eye_place_pick_pose,1,0,1);
 assert(fabsf(tray_tar-eye_place_pick_tray_deg[1])<.01f&&claw_tar==eye_place_pick_open_deg);
 ArmPreset_Cancel();
 for(int st=2;st<=4;st+=2){
  float desired=st==2?180:90;
  test_nav_targets[st==2?4:5].yaw=desired-45;
  pos.yaw=desired-10;pos.valid=1;pos.t_us=us;start_route(st,1,desired);
  assert(eye_step==2&&eye_target_label==eye_ring&&eye_work_yaw==desired);
  int old=done43,n=3000;
  while(eye_step==2&&--n)tick(0);
  assert(n&&eye_step==3&&arm_holding);
  while(eye_substep<3&&--n){
    int before_sub=eye_substep;tick(1);
    if(before_sub==1&&eye_substep==1)assert(fabsf(ext_motor.Out_Angle-54)<.01f);
    assert(ext_motor.Out_Angle>=52.15f);
  }
  assert(n&&eye_step==3&&eye_substep==3&&eye_stable==0);
  assert(fabsf(arm_ext_now-52.15f)<.01f&&fabsf(arm_lift_now)<.01f);
  tick(0);assert(!eye_stable&&!EyeStation_PlaceDriveActive());
  pos.yaw=desired-1;stack_yaw_ready=0; /* 人工改变模拟航向，重置角速度历史。 */
  observe(5,31,3);
  assert(eye_step==3&&eye_stable==0&&eye_block==98&&place_lat_cmd>0&&EyeStation_PlaceDriveActive());
  assert(!EyeLink_Visible(&eye_object)&&EyeLink_VisiblePlace(&eye_object));
  observe(15,31,3);assert(eye_step==3&&!eye_stable&&eye_block==92&&wz>0);
  observe(15,31,3);assert(eye_step==3&&!eye_stable);
  pos.yaw=desired;observe(15,31,3);assert(eye_step==3&&eye_stable==1&&!vx&&!vy);
  EyeStation_Update();assert(eye_step==3&&eye_stable==1);
  observe(5,31,7);assert(!vx&&!vy&&!eye_stable&&eye_block==94&&!EyeStation_PlaceDriveActive());
  observe(5,31,3);assert(place_lat_cmd>0);
  us+=(uint32_t)(eye_frame_ms*1000)+1000;pos.t_us=us;EyeStation_Update();
  assert(!vx&&!vy&&!eye_stable&&eye_block==94&&!EyeStation_PlaceDriveActive());
  writes=0;us+=150000;pos.t_us=us;EyeStation_Update();assert(writes==1&&vx<0&&eye_block==99);
  writes=0;EyeStation_Update();assert(writes==1&&vx<0);
  float origin=pos.x;
  if(st==2){
   pos.x+=6;EyeStation_Update();assert(!vx&&!vy&&place_lost_state==3);
   for(int i=0;i<3;i++){us+=100000;pos.t_us=us;EyeStation_Update();assert(!vx&&!vy);}
  }else{
   us+=1000001;pos.t_us=us;EyeStation_Update();assert(!vx&&!vy&&place_lost_state==3);
  }
  writes=0;observe(5,31,1);assert(writes==1&&place_lost_state==0);pos.x=origin;

  assert(place_lat_cmd>0&&EyeStation_PlaceDriveActive());
  observe(15,31,0);assert(!EyeStation_PlaceDriveActive()&&!vx&&!vy);
  observe(25,31,1);assert(place_lat_cmd<0&&EyeStation_PlaceDriveActive());
  observe(15,31,0);observe(15,11,1);
  assert(!EyeStation_PlaceDriveActive()&&vx<0&&fabsf(ext_motor.Out_Angle-52.15f)<.01f);
  observe(15,31,0);observe(16,35,1);assert(eye_step==3&&vx>0); /* sqrt(1+16)>4 */
  observe(16,34,1);assert(eye_stable==1&&!vx&&!vy); /* sqrt(1+9)>3, within 4 */
  EyeStation_Update();assert(eye_stable==1&&eye_step==3);
  observe(15,31,0);assert(!eye_stable);
  /* 两张贴边图、完整+贴边均允许推进；同一缓存图不能重复计数。 */
  observe(15,31,st==2?3:1);assert(eye_step==3&&eye_stable==1);
  EyeStation_Update();assert(eye_step==3&&eye_stable==1);
  seq--;observe(15,31,3);assert(eye_step==3&&eye_stable==1&&eye_rx_reason==8);
  observe(15,31,3);
  assert(eye_step==4&&eye_substep==0&&!EyeStation_PlaceDriveActive());
  eye_place_extra_mm=12;EyeStation_Update();
  assert(eye_substep==0&&eye_block==96&&fabsf(ext_motor.Out_Angle-139.71f)<.001f);
  assert(lift_motor.Out_Angle==0&&fabsf(arm_ext_now-52.15f)<.01f);
  /* 伸出未到位时，正负航向误差均持续纠偏；观察高度不提前下降。 */
  float saved_yaw_d=eye_stack_yaw_d;
  eye_stack_yaw_d=0;stack_yaw_ready=0;pos.yaw=desired-2;
  for(int i=0;i<4;i++){
   us+=5000;pos.t_us=us;EyeStation_Update();
   assert(eye_substep==0&&wz>0&&lift_motor.Out_Angle==0);
   assert(fabsf(wz-fminf(eye_stack_yaw_p*2*DEG2RAD,eye_stack_yaw_max))<.0001f);
  }
  pos.yaw=desired+2;us+=5000;pos.t_us=us;EyeStation_Update();
  assert(eye_substep==0&&wz<0&&lift_motor.Out_Angle==0);
  eye_stack_yaw_d=saved_yaw_d;stack_yaw_ready=0;pos.yaw=desired;
  arm_ext_now=139.0f;EyeStation_Update();assert(eye_substep==0&&lift_motor.Out_Angle==0);
  arm_ext_now=139.71f;pos.yaw=desired+1;EyeStation_Update();
  assert(eye_substep==0&&eye_block==92&&lift_motor.Out_Angle==0&&wz<0);
  pos.yaw=desired+.4f;EyeStation_Update();
  assert(eye_substep==1&&eye_block==97&&fabsf(lift_motor.Out_Angle-167.04f)<.01f);
  assert(claw_tar==eye_place_pick_close_deg);
  arm_lift_now=167.04f;ArmMotor_Hold();
  pos.yaw=desired-1;PlaceRearDrop(Setting());assert(eye_substep==1&&eye_block==92&&claw_tar==eye_place_pick_close_deg&&wz>0);
  pos.yaw=desired+359.6f;PlaceRearDrop(Setting());assert(eye_substep==2&&claw_tar==150&&arm_holding);
  assert(fabsf(lift_motor.Out_Angle-167.04f)<.01f);
  claw_servo.Servo_angle=150;us+=499000;
  PlaceRearDrop(Setting());assert(eye_substep==2&&arm_holding&&fabsf(lift_motor.Out_Angle-167.04f)<.01f);
  us+=1000;PlaceRearDrop(Setting());assert(eye_substep==3&&!arm_holding&&lift_motor.Out_Angle==0);
  while(eye_step==4&&--n)tick(0);
  assert(n&&eye_step==2&&done43==old+1&&arm_lift_now<1.5f);
  us=(us/30000+1)*30000;
  finish(st);
 }
 /* Second batch: keep the route value during work, never leak it to a manual restart. */
 pos.yaw=-2;test_nav_targets[8].yaw=180;start_route(2,2,90);
 test_nav_targets[8].yaw=45;EyeStation_Update();assert(eye_work_yaw==90);
 start_route(2,2,180);
 eye_cmd=3;EyeStation_Update();eye_cmd=1;EyeStation_Update();
 assert(eye_active&&eye_work_yaw==pos.yaw&&eye_work_yaw==-2);
 puts("PASS rear stations 2/4: safe 54, observe52.15@0, XY15/31, fixed139.71@167.04, XY plus route90/180 yaw gate, clipped steer and confirm, stale retreat once, timeout, ambiguity stop, two fresh frames even clipped, extend before lowering, 3x43");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='place_rear_') as directory:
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
