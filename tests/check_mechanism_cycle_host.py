"""Compile the real mechanism cycle and check one PID update per physical sample."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

D = Path(__file__).resolve().parents[1]
source = (D / 'USER/mechanism_control.c').read_text(encoding='utf-8')
def function(name):
    match = re.search(r'^void ' + name + r'\([^\n]*\)\s*\{', source, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]

stub = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#define CAN_GROUP_1 0
typedef struct {float Out_Angle;} Motor;
Motor ext_motor, lift_motor;
int gimbal_servo, tray_servo, claw_servo;
float gimbal_tar, tray_tar, claw_tar;
float gimbal_servo_scale=6.0f,claw_servo_scale=1.0f;
uint8_t dbg_gim_cmd, dbg_tray_cmd, dbg_claw_cmd, dbg_ext_cmd, dbg_lift_cmd;
uint8_t dbg_ext_dist_cmd, dbg_lift_dist_cmd, dbg_calc_cmd;
int busy, lift_updates, ext_updates, servo_updates, sends, manual_applied;
uint8_t AgvMission_OwnsActuators(void) {return busy;}
void Mech_Dbg(void) {manual_applied += dbg_lift_cmd; dbg_lift_cmd=0;}
void eva_angle(int *servo,float target) {(void)servo;(void)target;servo_updates++;}
void eva_angle_scaled(int *servo,float target,float scale) {
 if((servo==&gimbal_servo&&scale!=6.0f)||(servo==&claw_servo&&scale!=1.0f)||(servo!=&gimbal_servo&&servo!=&claw_servo))exit(4);
 (void)target;servo_updates++;
}
void MotorNode_Update_Angle(float target,Motor *node) {
 (void)target;
 if(node==&lift_motor)lift_updates++;else if(node==&ext_motor)ext_updates++;
}
void MotorList_Excute_RM_Group(uint8_t group,uint8_t first_id) {
 if(group!=CAN_GROUP_1||first_id!=5U)exit(2);
 sends++;
}
'''
main = r'''
int main(void) {
 ext_motor.Out_Angle=120;lift_motor.Out_Angle=-100;
 for(int cycle=1;cycle<=500;cycle++) {
   busy=cycle>250;dbg_lift_cmd=1;
   Mech_Update();
   if(lift_updates!=cycle||ext_updates!=cycle||servo_updates!=cycle*3||sends!=cycle) {
     fprintf(stderr,"cycle %d: lift PID %d, ext PID %d, servos %d, mechanism sends %d\n",
       cycle,lift_updates,ext_updates,servo_updates,sends);return 1;
   }
 }
 if(manual_applied!=250||ext_motor.Out_Angle!=120||lift_motor.Out_Angle!=-100)return 3;
 puts("PASS: 500 real mechanism cycles; exactly one lift/ext PID update and one mechanism frame per cycle; manual commands cancelled while task owns actuators; targets retained");
}
'''
temp = Path(tempfile.mkdtemp(prefix='agv-mechanism-cycle-'))
cfile = temp / 'test.c'; exe = temp / 'test.exe'
cfile.write_text(stub + function('Mech_Dbg_Cancel') + function('Mech_Update') + main, encoding='utf-8')
build = subprocess.run([shutil.which('gcc') or 'gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', str(cfile), '-o', str(exe)], capture_output=True, text=True)
if build.returncode:
    print(build.stderr); raise SystemExit(build.returncode)
result = subprocess.run([str(exe)], capture_output=True, text=True)
print(result.stdout, result.stderr)
raise SystemExit(result.returncode)
