"""Actual EyeStation case hold/continue/reset semantics with the normal test plant."""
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
 eye_cmd = 3; EyeStation_Update();       /* 空闲复位，先清掉任何暂停点 */
 eye_station = 1; eye_batch = 1; eye_setup_ready = eye_task_valid = 1;
 eye_auto_back = 0; mis_stop = 0; eye_grab_fixed_mode = 0;
 eye_hold_case = 1;                       /* 1 = 在Case0执行前冻结 */
 eye_cmd = 1; EyeStation_Update();
 assert(eye_active && eye_step == 0 && eye_hold_case == 1);
 float yaw = arm_yaw_now, ext = arm_ext_now, lift = arm_lift_now;
 for (int i = 0; i < 100; i++) { us += 5000; plant(); EyeStation_Update(); }
 assert(eye_active && eye_step == 0 && eye_hold_case == 1);
 assert(fabsf(arm_yaw_now - yaw) < .001f && fabsf(arm_ext_now - ext) < .001f &&
        fabsf(arm_lift_now - lift) < .001f);
 /* eye_cmd=5清除Case暂停并恢复；G0随后能走到G1。 */
 eye_cmd = 5; EyeStation_Update();
 assert(!eye_hold_case);
 for (int i = 0; i < 4000 && eye_active && eye_step == 0; i++) tick(1);
 assert(eye_active && eye_step == 1);
 /* 暂停当前Case后，继续应再次取消暂停；停止会清暂停。 */
 eye_hold_case = 2;                       /* 2 = 在Case1执行前冻结 */
 for (int i = 0; i < 100; i++) { us += 5000; plant(); EyeStation_Update(); }
 assert(eye_active && eye_step == 1 && eye_hold_case == 2);
 eye_cmd = 5; EyeStation_Update();
 assert(!eye_hold_case);
 eye_hold_case = 3; eye_cmd = 2; EyeStation_Update();
 assert(!eye_hold_case);
 puts("PASS eye case hold: N+1 encoding, Case0 and Case1 freeze, eye_cmd=5 clear/continue, stop clear");
 return 0;
}
"""
with tempfile.TemporaryDirectory(prefix='eye_case_hold_') as folder:
    p = Path(folder)
    for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c',
              'arm_preset.h','eye_link.c','eye_link.h']:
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
