"""B7 chassis centering, B1 arm-only tracking and side clearance (no hardware)."""
from pathlib import Path
import ast, shutil, subprocess, tempfile
ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
        if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id in ('HEAD', 'MAIN')}
code = data['MAIN'].split('int main(void){')[0].replace(
    'Vec3 Cam_Vec_To_Base(Vec3 v){return v;}',
    'Vec3 Cam_Vec_To_Base(Vec3 v){return (Vec3){v.y,v.x,0};}') + r"""
static void wait_view(void){
 int n=1000;while(!observe_ready&&--n)tick(0);
 assert(n&&eye_step==7&&eye_substep==1&&eye_object.count==0);
 assert(fabsf(arm_yaw_now+155)<.6f&&fabsf(arm_ext_now-70)<1.5f&&fabsf(arm_lift_now-50)<1.5f);
 assert(claw_tar==70&&us-back_open_started>=600000);
}
static void sample(int x,int y){
 seq++;frame(3,1,x,y,eye_target_label,EyeStation_VisionJob(),3);tick(0);
}
static void turn_guard(int side){
 arm_ext_now=arm_lift_now=0;arm_yaw_now=arm_work_yaw;ArmMotor_Hold();
 gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 ArmBackTransit_Start((ArmPose){arm_work_yaw+side*35,100,50},0,side>0?1:3);
 int n=300;
 while(gimbal_tar==arm_work_yaw&&--n){plant();ArmTransit_Update();}
 assert(n&&arm_ext_now>=20);
 plant(); // moving; simulate actual extension falling below the threshold
 assert(fabsf(arm_yaw_now-arm_work_yaw)>0);
 arm_ext_now=19.99f;
 assert(!ArmTransit_Update()&&eye_block==130);
 assert(gimbal_tar==arm_yaw_now&&ext_motor.Out_Angle>=20&&lift_motor.Out_Angle==0);
 while(--n){plant();if(ArmTransit_Update())break;}
 assert(n&&arm_ext_now>=84.27f&&arm_lift_now==50);
}
int main(void)
{
 arm_work_yaw=-155;
 turn_guard(-1);turn_guard(1);
 eye_rings[0][0]=3;eye_rings[0][1]=1;eye_rings[0][2]=2;
 eye_min_frames=1;
 reset(3);
 assert(eye_step==7&&eye_target==3&&eye_target_label==3&&EyeStation_VisionJob()==0);
 uint32_t early=us;
 seq++;frame(3,1,3,-8,3,0,3);assert(eye_rx_reason==11&&eye_wire.count&&!eye_object.count);
 wait_view();
 uint8_t d[12]={++seq,0,0x31,3,3,0,248,255,0,0,3};
 EyeLink_Frame(0x35,d,12,early);assert(eye_rx_reason==11&&!eye_object.count);
 seq++;frame(3,1,3,-8,3,1,3);assert(eye_rx_reason==4);
 seq++;frame(3,1,3,-8,2,0,3);assert(eye_rx_reason==7);
 tick(0);assert(eye_block==123&&vx==0&&vy==0);
 sample(3,20);assert(vx>0&&!vy&&!EyeStation_BackDriveActive());
 sample(30,20);assert(vx>0&&vy>0&&eye_block==124&&EyeStation_BackDriveActive());
 eye_paused=1;assert(!EyeStation_BackDriveActive());eye_paused=0;
 ring_shift_state=2;assert(!EyeStation_BackDriveActive());ring_shift_state=0;
 for(int i=0;i<60;i++)tick(0);
 assert(!vx&&!vy&&eye_step==7&&!done43&&!EyeStation_BackDriveActive());
 pos.x=0;pos.y=151;sample(-40,-8);assert(vy<0&&eye_block==124);
 pos.y=201;sample(-40,-8);assert(!vx&&!vy&&eye_block==120&&!done43&&!EyeStation_BackDriveActive());
 pos.y=151;sample(3,-8);assert(!vx&&!vy&&eye_stable==1&&eye_block==126&&!EyeStation_BackDriveActive());
 for(int i=0;i<6;i++)tick(0);
 assert(eye_stable==1&&eye_step==7&&!done43);
 sample(3,-8);
 assert(eye_step==0&&done43==1&&!eye_done&&!eye_item&&eye_target_label==1&&eye_ring==3);
 sample(3,-8);assert(eye_rx_reason==11);
 int n=1000;while(eye_step==0&&--n)tick(0);
 assert(n&&eye_step==1&&fabsf(arm_yaw_now+190)<.6f&&fabsf(arm_ext_now-100)<1.5f);
 assert(eye_back_side_deg==20&&eye_back_turn_min_ext_mm==20);
 for(int ring=1;ring<=3;ring++){
  float minimum=ring==2?20.0f:84.27f;
  for(int yaw=-190;yaw<=-120;yaw+=35){
   assert(EyeBack_DescentCheck(ring,yaw,minimum-.01f)==129);
   assert(!EyeBack_DescentCheck(ring,yaw,minimum));
  }
 }
 assert(!EyeBack_WideTurn(-174.99f)&&!EyeBack_WideTurn(-135.01f));
 assert(EyeBack_WideTurn(-175)&&EyeBack_WideTurn(-135));
 sample(-20,-50);for(int i=0;i<8;i++)tick(0);
 assert(gimbal_tar>-190&&ext_motor.Out_Angle>100&&!vx&&!vy&&!EyeStation_BackDriveActive());
 for(int i=0;i<150;i++)tick(0);
 assert(eye_step==1&&!vx&&!vy&&!eye_stable);
 arm_ext_now=ext_motor.Out_Angle=eye_ext_max;sample(3,-60);assert(eye_block==121&&!vx&&!vy);
 arm_ext_now=ext_motor.Out_Angle=100;arm_yaw_now=gimbal_tar=-190;back_track_ready=0;
 eye_back_min_ext_mm=0; // Invalid calibration cannot unlock the sides.
 sample(3,-8);assert(eye_step==1&&eye_block==128);
 sample(3,-8);assert(eye_block==128&&eye_step==1&&lift_motor.Out_Angle==50);
 pos.y+=8; /* localization drift during arm-only tracking must not command the base */
 eye_back_side_deg=20;eye_back_min_ext_mm=110;
 for(int i=0;i<20;i++)sample(3,-8);
 assert(eye_block==129&&eye_step==1&&fabsf(arm_ext_now-100)<.1f&&lift_motor.Out_Angle==50&&!vx&&!vy);
 assert(EyeBack_DescentCheck(3,-175,109.99f)==129&&!EyeBack_DescentCheck(3,-175,110));
 eye_back_min_ext_mm=95;
 tick(0);assert(eye_step==1&&!eye_stable);
 sample(3,-8);assert(eye_step==1&&eye_block==127&&eye_stable==1);
 sample(3,-8);
 assert(eye_step==2&&back_pick.ext>=95);
 tick(0);arm_ext_now=ext_motor.Out_Angle=90;tick(0);assert(eye_step==1&&lift_motor.Out_Angle==50);
 arm_ext_now=ext_motor.Out_Angle=100;
 n=2000;while((eye_step!=4||!eye_substep)&&--n)tick(1);
 assert(n&&arm_holding&&claw_tar==eye_close_deg);
 while(us-close_started<795000){tick(0);assert(eye_substep==1&&eye_step==4);}
 tick(0);assert(eye_substep==2&&us-close_started>=800000);
 eye_back_min_ext_mm=84.27f;
 // Simulate a completed placement followed immediately by same-batch B7.
 reset(2);eye_auto_back=1;place_reference=pos;place_reference.y+=150;
 place_reference_valid=1;place_reference_batch=eye_batch;eye_item=2;
 ItemComplete(1);tick(0);assert(eye_step==7&&back_find_reference);
 wait_view();for(int i=0;i<45;i++){writes=0;tick(0);assert(writes==1);}
 assert(vy<0&&eye_block==122&&!EyeStation_BackDriveActive());
 // 04:53:46 旧分配会让一对轮接近零。失图、见图、对中每周期只发一条底盘命令。
 pos.yaw=home_yaw-1.66f;align_yaw_ready=0;
 for(int i=0;i<22;i++){
  writes=0;sample(-10,-8);
  assert(writes==1&&eye_block==124&&fabsf(wz*235)<=fabsf(vy)*.45f+.001f);
 }
 assert(fabsf(vy)>12&&fabsf(vy)-fabsf(wz*235)>6);
 writes=0;sample(3,-8);assert(writes==1&&!back_find_reference&&!vy&&eye_step==7);
 for(int i=0;i<60;i++)tick(0);
 assert(!vy&&!vx&&!eye_stable&&eye_block==123);
 reset(3);wait_view();for(int i=0;i<60;i++)tick(0);
 assert(!vy&&!vx&&!back_find_reference&&eye_block==123);
 puts("PASS B7 job0 slot lookup, fresh XY, radius, same-round fallback, B1 arm only, actual clearance, B4 wait");
 return 0;
}
"""
code = code.replace('void BaseMove_P2P(float x,float y,float z){','static unsigned writes;void BaseMove_P2P(float x,float y,float z){writes++;')
code = code.replace('void BaseMove_BackRight(float back,float right,float z){','void BaseMove_BackRight(float back,float right,float z){writes++;')
with tempfile.TemporaryDirectory(prefix='back_center_') as folder:
    p = Path(folder)
    for n in ['eye_station.c', 'eye_station.h', 'eye_params.c', 'arm_preset.c',
              'arm_preset.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT / 'USER' / n, p / n)
    (p / 'host.h').write_text(data['HEAD'], encoding='utf-8')
    for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h',
              'coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h',
              'vision_comm.h']:
        (p / n).write_text('#include "host.h"\n', encoding='utf-8')
    (p / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),
                    str(p / 'test.c'),'-lm','-o',str(p / 'test.exe')], check=True)
    subprocess.run([str(p / 'test.exe')], check=True)
