"""Real C stack flow: base-align, current tray pickup, absolute fixed placement."""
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
code = code.replace('void Claw_Move_Abs(float x){', 'void Claw_Move_Abs(float x){stack_release_trace(x);')
code = code.replace('void Vision_Comm_Send_Response(int code){',
                    'void Vision_Comm_Send_Response(int code){stack_done_trace();')
code = ('static void stack_release_trace(float);static void stack_done_trace(void);\n'
        + code + r'''
static int releases[3],completions[3];
static void stack_release_trace(float angle){
 if(!eye_active||eye_station!=5||!arm_holding||angle!=eye_release_deg)return;
 assert(eye_step==4&&eye_item<3);
 assert(fabsf(arm_yaw_now-arm_work_yaw)<.6f);
 assert(fabsf(arm_ext_now-eye_stack_view_ext)<1.5f);
 assert(fabsf(arm_lift_now-eye_stack.contact_lift)<1.5f);
 assert(drop_pose.ext==eye_stack_view_ext&&drop_pose.yaw==arm_work_yaw);
 releases[eye_item]++;
}
static void stack_done_trace(void){
 if(!eye_active||eye_station!=5)return;
 assert(eye_step==5&&eye_item<3&&releases[eye_item]==1);
 assert(fabsf(arm_ext_now)<1.5f&&fabsf(arm_lift_now-eye_stack.safe_lift)<1.5f);
 completions[eye_item]++;
}
int main(void){
 /* Distinct values reproduce the previous wrong 'observed extension + extra'. */
 eye_stack.observe_ext=37;eye_stack_view_ext=86;eye_stack_extra_mm=25;
 for(int i=0;i<3;i++){eye_stack.ring_ext[i]=1000;eye_stack.ring_yaw[i]=1234;}
 reset(5);int old=done43;uint8_t offset[3]={0},simultaneous[3]={0};
 for(int n=0;n<22000&&eye_active;n++){
  tick(1);
  if(eye_active&&eye_step==1&&!offset[eye_item]){
   assert(fabsf(arm_ext_now-eye_stack.observe_ext)<1.5f);
   pos.x+=30;pos.y-=20;offset[eye_item]=1; /* No return to an old field pose. */
  }
  if(eye_active&&eye_step>=1&&eye_step<=5)assert(vx==0&&vy==0&&wz==0);
  if(eye_active&&eye_step==2&&transit_started&&fixed_place_step==1&&!simultaneous[eye_item]){
   assert(gimbal_tar==arm_work_yaw);
   assert(ext_motor.Out_Angle==eye_stack_view_ext&&lift_motor.Out_Angle==eye_stack.contact_lift);
   assert(fabsf(arm_ext_now)<1.5f&&fabsf(arm_lift_now-eye_stack.safe_lift)<1.5f);
   simultaneous[eye_item]=1;
  }
 }
 assert(!eye_active&&eye_done==3&&done43-old==3);
 for(int i=0;i<3;i++)assert(offset[i]&&simultaneous[i]&&releases[i]==1&&completions[i]==1);
 assert(vx==0&&vy==0&&wz==0);
 puts("PASS actual stack: observed37/extra25 ignored for fixed absolute86; legacy ring poses unused; current tray pickup preserved; base stopped after align despite field drift; fixed yaw then simultaneous extension/descent; retract/lift before exactly43");
}
''')
with tempfile.TemporaryDirectory(prefix='stack_fixed_place_') as folder:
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
