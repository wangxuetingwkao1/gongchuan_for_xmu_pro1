"""Actual new wrist-camera transform: rack motion must not be subtracted twice."""
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HEADER = r'''
#ifndef HOST_H
#define HOST_H
#include <stdint.h>
#define pi 3.14159265358979323846f
#define DEG2RAD (pi/180)
#define ACTION_FIELD_XY_DIR (-1)
extern volatile float arm_ext_now,arm_lift_now,arm_yaw_now,arm_work_yaw;
extern uint8_t field_reverse_x,field_reverse_y;
typedef struct {float x,y,yaw;} Pose;
extern Pose action_localization_pose;
#endif
'''
MAIN = r'''
#include "host.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
volatile float arm_ext_now,arm_lift_now,arm_yaw_now,arm_work_yaw;
uint8_t field_reverse_x,field_reverse_y;
Pose action_localization_pose;
#include "coord_tf.c"
static void near(float a,float b){assert(fabsf(a-b)<.001f);}
int main(void){
 Vec3 p={139.4f,2.6f,1.9f};Vec3 q=Cam_To_Grip(p);
 near(q.x,0);near(q.y,0);near(q.z,0);
 arm_ext_now=80;arm_lift_now=100;q=Cam_To_Grip(p);
 near(q.x,0);near(q.y,0);near(q.z,0); // same rigid wrist offset
 q=Cam_To_Gim(p);near(q.x,44.8f+80);near(q.y,187.3f);near(q.z,-17.3f-100);
 arm_yaw_now=arm_work_yaw=35;q=Cam_Vec_To_Base((Vec3){20,10,0});
 near(q.x,10);near(q.y,20); // default body installation yaw180
 q=Cam_Vec_To_Base((Vec3){10,0,0});near(q.x,0);near(q.y,10);
 q=Cam_Vec_To_Base((Vec3){0,10,0});near(q.x,10);near(q.y,0);
 arm_ext_now=10;Vec3 fixed=Cam_To_Gim((Vec3){12,20,0});
 arm_ext_now=30;Vec3 tracked=Cam_To_Gim((Vec3){12,40,0});
 near(fixed.x,tracked.x);near(fixed.y,tracked.y);near(fixed.z,tracked.z);
 Cam_Set_Yaw(0);q=Cam_To_Grip(p);near(q.x,0);near(q.y,0);
 Cam_Set_Yaw(90);q=Cam_To_Grip((Vec3){0,1,0});
 near(q.x,2.6f);near(q.y,138.4f);
 puts("PASS actual coord_tf: fixed camera/grip offset, no double rack compensation, down-positive lift, measured work-yaw reference");
}
'''
with tempfile.TemporaryDirectory(prefix='agv_coord_') as folder:
    target = Path(folder)
    for name in ['coord_tf.c', 'coord_tf.h']:
        shutil.copy2(ROOT/'USER'/name, target/name)
    (target/'host.h').write_text(HEADER, encoding='utf-8')
    for name in ['arm_motor.h', 'mechanism_control.h', 'action_localization.h', 'agv_navigation.h']:
        (target/name).write_text('#include "host.h"\n', encoding='utf-8')
    (target/'test.c').write_text(MAIN, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-I', str(target),
                    str(target/'test.c'), '-o', str(target/'test.exe')], check=True)
    subprocess.run([str(target/'test.exe')], check=True)
