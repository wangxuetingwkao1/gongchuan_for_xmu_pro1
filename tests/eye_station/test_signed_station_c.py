"""All five station paths with real signed mm/rotor conversion and delayed feedback."""
from pathlib import Path
import ast,re,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
coord=(ROOT/'USER/coord_tf.c').read_text(encoding='utf-8')
def value(name):return re.search(r'float\s+'+name+r'\s*=\s*([^;]+);',coord)[1].strip()
code=data['MAIN'].split('int main(void){')[0]
code=code.replace('ext_k=1,lift_k=1,ext_dir=1,lift_dir=1',f"ext_k={value('ext_k')},lift_k={value('lift_k')},ext_dir={value('ext_dir')},lift_dir={value('lift_dir')}")
code=code.replace('ext_motor.Out_Angle=arm_ext_now','ext_motor.Out_Angle=arm_ext_zero+arm_ext_now/ext_k*ext_dir').replace('lift_motor.Out_Angle=arm_lift_now','lift_motor.Out_Angle=arm_lift_zero+arm_lift_now/lift_k*lift_dir')
code=code.replace('fabsf(ext_motor.Out_Angle-arm_ext_now)','fabsf((ext_motor.Out_Angle-arm_ext_zero)*ext_k/ext_dir-arm_ext_now)').replace('fabsf(lift_motor.Out_Angle-arm_lift_now)','fabsf((lift_motor.Out_Angle-arm_lift_zero)*lift_k/lift_dir-arm_lift_now)')
code=code.replace('follow(arm_ext_now,ext_motor.Out_Angle,2)','follow(arm_ext_now,(ext_motor.Out_Angle-arm_ext_zero)*ext_k/ext_dir,2)').replace('follow(arm_lift_now,lift_motor.Out_Angle,2)','follow(arm_lift_now,(lift_motor.Out_Angle-arm_lift_zero)*lift_k/lift_dir,2)')
code=code.replace('ext_motor.Now_Angle=arm_ext_now','ext_motor.Now_Angle=arm_ext_zero+arm_ext_now/ext_k*ext_dir').replace('lift_motor.Now_Angle=arm_lift_now','lift_motor.Now_Angle=arm_lift_zero+arm_lift_now/lift_k*lift_dir')
code+=r'''
int main(void){
 assert(ext_dir==-1&&lift_dir==-1);arm_work_yaw=-155;
 arm_ext_zero=12345;arm_lift_zero=-23456;ArmMotor_Hold();
 eye_place_calibrated=eye_temp_calibrated=eye_stack_calibrated=1;
 for(uint8_t s=1;s<=5;s++)finish(s);
 assert(done43==16);
 puts("PASS signed actual five-station paths: source mm/rotor factors, negative extension/lift directions, nonzero origins, 16 real completion events (back center43 + 15 item events), actual close/release gates");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='signed_stations_') as folder:
 p=Path(folder)
 for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:shutil.copy2(ROOT/'USER'/name,p/name)
 (p/'host.h').write_text(data['HEAD'],encoding='utf-8')
 for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:(p/name).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
