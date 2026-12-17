"""Run the real three-piece back flow and check deposit, tray and43 ordering."""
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
code = parts['MAIN'].split('int main(void){')[0]
code = code.replace('void Claw_Move_Abs(float x){', 'void Claw_Move_Abs(float x){back_claw_trace(x);')
code = code.replace('void Tray_Move_Abs(float x){tray_tar=x;}',
                    'void Tray_Move_Abs(float x){back_tray_trace(x);tray_tar=x;}')
code = code.replace('void Vision_Comm_Send_Response(int code){',
                    'void Vision_Comm_Send_Response(int code){back_done_trace();')
code = ('static void back_claw_trace(float);static void back_tray_trace(float);'
        'static void back_done_trace(void);\n') + code + r'''
static int deposits[3],avoidances[3],completed[3];
static float store_angle(uint8_t item){
 return item==0?tray_id1_deg:item==1?tray_id2_deg:tray_id3_deg;
}
static void back_claw_trace(float angle){
 if(!eye_active||eye_station!=3||eye_item>=3)return;
 if(eye_step==5&&arm_holding&&angle!=eye_close_deg){
  assert(fabsf(arm_yaw_now-eye_tray_pose.yaw)<.6f);
  assert(fabsf(arm_ext_now-eye_tray_pose.ext)<1.5f);
  assert(fabsf(arm_lift_now-eye_tray_pose.lift)<1.5f);
  assert(fabsf(tray_tar-store_angle(eye_item))<.001f);
  assert(fabsf(tray_servo.Servo_angle-tray_tar)<=1);
  assert(angle==(eye_item==2?eye_grab_last_clear_deg:eye_tray_open_deg));
  deposits[eye_item]++;
 }
 if(eye_step==6&&angle==eye_release_deg){
  assert(eye_item==2&&fabsf(arm_lift_now-eye_back.safe_lift)<1.5f);
 }
}
static void back_tray_trace(float angle){
 if(!eye_active||eye_station!=3||eye_item>=3)return;
 if(angle==eye_tray_after_deg[eye_item]){
  assert(eye_step==6&&deposits[eye_item]==1&&!arm_holding);
  assert(fabsf(arm_lift_now-eye_back.safe_lift)<1.5f);
  avoidances[eye_item]++;
 }
}
static void back_done_trace(void){
 if(!eye_active||eye_station!=3)return;
 if(eye_step==7){assert(eye_item==0);return;} /* 中间物块对中独立43，不计入三件 */
 assert(eye_item<3&&eye_step==6&&!arm_preset_busy);
 assert(deposits[eye_item]==1&&avoidances[eye_item]==1);
 assert(fabsf(arm_yaw_now-arm_work_yaw)<.6f);
 assert(fabsf(arm_ext_now)<1.5f&&fabsf(arm_lift_now-eye_back.safe_lift)<1.5f);
 assert(fabsf(tray_tar-eye_tray_after_deg[eye_item])<.001f);
 assert(fabsf(tray_servo.Servo_angle-tray_tar)<=1);
 if(eye_item==2)assert(claw_tar==eye_release_deg);
 completed[eye_item]++;
}
int main(void){
 tray_id1_deg=25;tray_id2_deg=140;tray_id3_deg=260;
 eye_verify_enable=1;reset(3);int old_done=done43;uint8_t held[3]={0};
 for(int n=0;n<22000&&eye_active;n++){
  tick(1);
  // All three pieces, including travel both ways to the tray and the final return.
  if(fabsf(gimbal_tar-arm_yaw_now)>.6f &&
     (EyeBack_WideTurn(gimbal_tar)||EyeBack_WideTurn(arm_yaw_now))){
    assert(arm_ext_now>=20 && ext_motor.Out_Angle>=20);
    assert(fabsf(arm_lift_now-eye_back.safe_lift)<1.5f);
  }
  if(eye_step==5 && lift_motor.Out_Angle==eye_tray_pose.lift){
    assert(fabsf(arm_ext_now-eye_tray_pose.ext)<1.5f);
    assert(fabsf(arm_yaw_now-eye_tray_pose.yaw)<.6f);
  }
  if(eye_active&&eye_step<=5){
   assert(fabsf(tray_tar-store_angle(eye_item))<.001f);
  }
  if(eye_active&&eye_step==6&&eye_substep==1&&!held[eye_item]&&
     fabsf(tray_servo.Servo_angle-tray_tar)>1){
   uint8_t item=eye_item;float yaw=gimbal_tar;int before=done43;
   for(int j=0;j<12;j++){
    us+=5000;EyeStation_Update();
    assert(eye_item==item&&eye_step==6&&done43==before);
    assert(gimbal_tar==yaw); /* Wait for tray before swinging home. */
   }
   held[item]=1;
  }
 }
 assert(!eye_active&&eye_done==3&&done43-old_done==4);
 for(int i=0;i<3;i++)assert(completed[i]==1&&held[i]);
 assert(vx==0&&vy==0&&wz==0&&!arm_preset_busy);
 puts("PASS real back flow: center43 plus three item43, early storage angles25/140/260, no avoidance before deposit, release160/160/20, lift before avoidance0/124/252, all three home before item43, delayed-tray hold, no verification dependency");
}
'''
with tempfile.TemporaryDirectory(prefix='back_tray_tail_') as folder:
    p = Path(folder)
    for n in ['eye_station.c', 'eye_station.h', 'eye_params.c', 'arm_preset.c',
              'arm_preset.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT / 'USER' / n, p / n)
    (p / 'host.h').write_text(parts['HEAD'], encoding='utf-8')
    for n in ['rcs.h', 'agv_actions.h', 'agv_mission.h', 'agv_navigation.h', 'arm_motor.h',
              'coord_tf.h', 'loc_source.h', 'screen_hmi.h', 'vision_cmd.h', 'route_exec.h', 'vision_comm.h']:
        (p / n).write_text('#include "host.h"\n', encoding='utf-8')
    (p / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-Wno-unused-function',
                    '-I', str(p), str(p / 'test.c'), '-lm', '-o', str(p / 'test.exe')], check=True)
    subprocess.run([str(p / 'test.exe')], check=True)
