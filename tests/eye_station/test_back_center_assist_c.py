"""Actual back center-align and lateral-assist flow (no hardware)."""
from pathlib import Path
import ast, shutil, subprocess, tempfile
ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT / 'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
        if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
        and n.targets[0].id in ('HEAD', 'MAIN')}
code = data['MAIN'].split('int main(void){')[0] + r"""
int main(void)
{
 volatile EyeSetting *p = &eye_back;
 /* 物理2号环在任务码中不一定是槽2；目标label按任务码映射。 */
 eye_rings[0][0] = 3; eye_rings[0][1] = 1; eye_rings[0][2] = 2;
 reset(3);
 assert(eye_step == 7 && eye_target == 3 && eye_target_label == 3);
 eye_rings[0][0] = 1; eye_rings[0][1] = 2; eye_rings[0][2] = 3;
 reset(3);
 assert(eye_step == 7 && eye_target == 3 && eye_target_label == 2);
 assert(fabsf(eye_back_open_deg-80.0f)<.001f);
 assert(EyeStation_VisionJob()==0&&eye_item==0&&eye_done==0);
 uint8_t mid = eye_target_label;
 int old_center43=done43;
 /* job1不能冒充中心job0。 */
 seq++;frame(3,1,0,0,mid,1,3);assert(eye_rx_reason==4);

 /* 让 HomeStep、观察姿态和开爪走完，同时持续发中物块且X偏20mm。 */
 for (int i = 0; i < 6000 && !(eye_step == 7 && eye_substep == 1); i++)
 {
  us += 5000;
  if (us % 30000 == 0)
  {
   seq++;
   frame(3, 1, (int)p->target_v - 20, (int)p->target_u, mid,
         EyeStation_VisionJob(), 3);
  }
  plant();
  EyeStation_Update();
 }
 assert(eye_step == 7 && eye_substep == 1);
 /* 新帧目标在左，底盘应只向右（不前后）修正。 */
 us += 30000; seq++;
 frame(3, 1, (int)p->target_v - 20, (int)p->target_u, mid, EyeStation_VisionJob(), 3);
 EyeStation_Update();
 assert(eye_step == 7 && eye_substep == 1);
 assert(fabsf(vx) < .001f && vy < -.01f);
 /* 底盘横向入窗后只进入精逼近阶段；中间物块Y未到时不能提前发43。 */
 int old_center43_before_approach = done43;
 for (int i = 0; i < 20 && eye_substep < 2; i++)
 {
  us += 30000; seq++;
  frame(3, 1, (int)p->target_v, (int)p->target_u + 20, mid, EyeStation_VisionJob(), 3);
  EyeStation_Update();
 }
 assert(eye_step == 7 && eye_substep == 2 && done43 == old_center43_before_approach);
 for (int i = 0; i < 6; i++)
 {
  us += 30000; seq++;
  frame(3, 1, (int)p->target_v, (int)p->target_u + 20, mid, EyeStation_VisionJob(), 3);
  EyeStation_Update();
 }
 assert(eye_step == 7 && eye_substep == 2 && done43 == old_center43_before_approach);
 /* Y也入窗、精逼近稳定后才发中心43，切到第一件job1。 */
 for (int i = 0; i < 20 && eye_step == 7; i++)
 {
  us += 30000; seq++;
  frame(3, 1, (int)p->target_v, (int)p->target_u, mid, EyeStation_VisionJob(), 3);
  EyeStation_Update();
 }
 assert(eye_step == 0&&EyeStation_VisionJob()==1&&eye_item==0&&eye_done==0&&done43==old_center43+1);
 seq++;frame(3,1,0,0,mid,0,3);assert(eye_rx_reason==4);
 EyeStation_Update();assert(done43==old_center43+1);

 float center_x = home_x, center_y = home_y;
 /* B1丢目标超过eye_lost_ms：横向一步，仍不前后。 */
 Enter(1); arm_lift_now = p->approach_lift; arm_ext_now = 70; ArmMotor_Hold();
 us += 600000; last_good = us - 600000; back_assist_us = 0;
 EyeStation_Update();
 assert(fabsf(home_x - center_x) < .001f);
 assert(home_y > center_y + 4.9f && home_y < center_y + 5.1f);
 assert(fabsf(vx) < .001f);
 /* B1伸缩已到上上限且Y仍未入窗：触发横向微移。 */
 center_x = home_x; center_y = home_y;
 us += 600000; arm_ext_now = eye_ext_max; ArmMotor_Hold(); seq++;
 frame(3, 1, (int)p->target_v, (int)p->target_u - 20, eye_target_label,
       EyeStation_VisionJob(), 3);
 EyeStation_Update();
 assert(fabsf(home_x - center_x) < .001f);
 assert(home_y < center_y - 4.9f && home_y > center_y - 5.1f);
 assert(eye_step == 1);
 puts("PASS back center: ring2 task-slot label, lateral base coarse, arm fine approach before 43, open80, lock, lost-target and extension-limit lateral assist");
 return 0;
}
"""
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
