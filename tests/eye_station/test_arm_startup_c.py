"""Actual arm_motor and Mech_Update: gear conversion, independent startup zeros, single-axis isolation."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HEAD = r'''
#ifndef HOST_H
#define HOST_H
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
typedef struct {float Out_Angle,Out_Spd,Out_Current,Now_Angle;int Now_Speed,Motor_Type,Use_Mech_PID;} Motor_Ctrl_Node;
typedef struct {float P,I,D,Limit_Output;} PID_Struct;
typedef struct {float Servo_angle,Servo_Max_Angle;} Servo;
extern Motor_Ctrl_Node ext_motor,lift_motor;
extern PID_Struct ext_ang_pid,lift_ang_pid,lift_spd_pid;
extern Servo gimbal_servo,tray_servo,claw_servo;
extern float ext_k,lift_k,ext_dir,lift_dir,gimbal_tar,tray_tar,claw_tar,claw_servo_scale;
extern volatile float eye_ext_min,eye_ext_max,eye_lift_min,eye_lift_max;
static float (*test_angle_limit)(float,Motor_Ctrl_Node*);
static int16_t (*test_speed_limit)(int16_t,Motor_Ctrl_Node*);
static inline void MotorNode_SetLimitHooks(float (*a)(float,Motor_Ctrl_Node*),int16_t (*v)(int16_t,Motor_Ctrl_Node*)){test_angle_limit=a;test_speed_limit=v;}
#define RMESC_M2006 1
#define CAN_GROUP_1 0
#define CAN_GROUP_2 1
#include "motor_bus.h"
#define MotorNode_Init_C610(...) ((void)0)
#define MotorNode_Add_SpeedPid(...) ((void)0)
#define MotorNode_Add_AnglePid(...) ((void)0)
#define MotorNode_Add(...) ((void)0)
#define MotorList_Excute_RM_Group(...) ((void)0)
static inline PID_Struct PID_Get_RM2006_Speed_Pid(void){return (PID_Struct){0};}
static inline PID_Struct PID_Get_RM3508_Angle_Pid(void){return (PID_Struct){0};}
uint32_t RTOS_Get_RealTime_Us(void);
float MotorNode_Get_Angle(Motor_Ctrl_Node*);
int MotorNode_Get_Speed(Motor_Ctrl_Node*);
void MotorNode_Update_Angle(float,Motor_Ctrl_Node*);
void MotorNode_Update_Current(float,Motor_Ctrl_Node*);
static inline int AgvMission_OwnsActuators(void){return 1;}
static inline void Mech_Dbg_Cancel(void){}
static inline void Mech_Dbg(void){}
static inline void eva_angle(Servo*s,float target){(void)s;(void)target;}
static inline void Servo_Ctrl(Servo*s,float target){s->Servo_angle=target;}
static inline void eva_angle_scaled(Servo*s,float target,float scale){(void)s;(void)target;(void)scale;}
#endif
'''
MAIN = r'''
#include "host.h"
#include "arm_motor.h"
#include "mech_calibration.h"
#include <assert.h>
#include <stdio.h>
volatile float eye_ext_min=0,eye_ext_max=139.98f,eye_lift_min=0,eye_lift_max=168.45f;
volatile uint8_t eye_active,eye_paused,eye_station,eye_step;
volatile float eye_grab_lift_rpm,eye_grab_ext_ang_p,eye_grab_lift_ang_p;
volatile float eye_grab_drop_p,eye_grab_drop_i,eye_grab_drop_d;
Motor_Ctrl_Node ext_motor,lift_motor;
PID_Struct ext_ang_pid,lift_ang_pid,lift_spd_pid;
Servo gimbal_servo,tray_servo,claw_servo;
float ext_k=.01f,lift_k=.01f,ext_dir=__EXT_DIR__,lift_dir=__LIFT_DIR__,gimbal_tar,tray_tar,claw_tar,claw_servo_scale=1;
volatile uint32_t motor_rx_us[9],motor_rx_count[9];
volatile uint8_t mech_cal_enabled=1,mech_cal_state=1,mech_cal_axis=3;
static uint32_t now=10000;
static int race;
uint32_t RTOS_Get_RealTime_Us(void){
 uint32_t snapshot=now;
 if(race){now+=1000;motor_rx_us[race]=now;race=0;}
 return snapshot;
}
float MotorNode_Get_Angle(Motor_Ctrl_Node*n){return n->Now_Angle;}
int MotorNode_Get_Speed(Motor_Ctrl_Node*n){return n->Now_Speed;}
void MotorNode_Update_Angle(float v,Motor_Ctrl_Node*n){n->Out_Angle=test_angle_limit?test_angle_limit(v,n):v;}
void MotorNode_Update_Current(float v,Motor_Ctrl_Node*n){n->Out_Current=v;}
uint8_t MechCal_DriveSpeed(uint8_t axis){(void)axis;return 0;}
#include "arm_motor.c"
#include "mech_update.c"
#include "claw_move.c"
#include "arm_pose_move.c"
static void near(float a,float b){assert(fabsf(a-b)<.01f);}
static void fresh(int id){motor_rx_us[id]=now;motor_rx_count[id]=3;}
int main(void){
 ArmMotor_Init();assert(test_angle_limit==ArmMotor_LimitAngle&&test_speed_limit==ArmMotor_LimitSpeed);
 claw_servo.Servo_Max_Angle=180;
 Claw_Move_Abs(30);near(claw_tar,30);Claw_Move_Abs(100);near(claw_tar,100);
 Claw_Move_Abs(175);near(claw_tar,175);Claw_Move_Abs(-5);near(claw_tar,0);Claw_Move_Abs(190);near(claw_tar,180);
 near(arm_yaw_ratio,36.0f*69/41);
 ext_motor.Now_Angle=1234;lift_motor.Now_Angle=-2345;gimbal_motor.Now_Angle=3456;
 ArmMotor_Update();assert(!arm_ext_zeroed&&!arm_lift_zeroed&&!arm_zeroed);
 fresh(6);ArmMotor_Update();assert(arm_ext_zeroed&&!arm_lift_zeroed&&!arm_zeroed);
 near(arm_ext_now,0);near(ext_motor.Out_Angle,1234);
 fresh(7);ArmMotor_Update();assert(arm_zeroed&&!ArmMotor_Ready());near(arm_yaw_now,0);
 near(arm_work_yaw,-155);near(gimbal_tar,-155);near(gimbal_motor.Out_Angle,3456-155*arm_yaw_ratio);
 fresh(5);ArmMotor_Update();assert(ArmMotor_Ready());near(arm_lift_now,0);near(lift_motor.Out_Angle,-2345);
 ext_motor.Now_Angle-=100;lift_motor.Now_Angle-=200;gimbal_motor.Now_Angle+=arm_yaw_ratio*10;
 gimbal_tar=15;ArmMotor_Update();near(arm_ext_now,1);near(arm_lift_now,2);near(arm_yaw_now,10);
 near(gimbal_motor.Out_Angle,3456+arm_yaw_ratio*15);
 ArmMotor_Hold();ArmMotor_Update();near(gimbal_motor.Out_Angle,gimbal_motor.Now_Angle);
 near(ext_motor.Out_Angle,ext_motor.Now_Angle);near(lift_motor.Out_Angle,lift_motor.Now_Angle);
 ArmMotor_SetZero(1);ArmMotor_Update();near(arm_ext_now,0);near(arm_lift_now,2);near(arm_yaw_now,10);
 for(int id=5;id<=7;id++){
  fresh(5);fresh(6);fresh(7);race=id;ArmMotor_Update();assert(ArmMotor_Ready());
  race=id;assert(ArmMotor_Ready());
  motor_rx_us[id]=now-100000;assert(ArmMotor_Ready());
  motor_rx_us[id]=now-100001;assert(!ArmMotor_Ready()&&arm_bad_id==id&&arm_bad_reason==1);
  near(arm_bad_age_ms,100.001f);
  ArmMotor_Update();fresh(id);assert(!ArmMotor_Ready()&&arm_bad_id==id);
  ArmMotor_Update();assert(ArmMotor_Ready());
  motor_rx_count[id]=2;assert(!ArmMotor_Ready()&&arm_bad_id==id&&arm_bad_reason==2);
 }
 fresh(5);fresh(6);fresh(7);motor_rx_us[5]=now-110000;race=5;ArmMotor_Update();assert(ArmMotor_Ready());
 now=UINT32_MAX-50;fresh(5);fresh(6);fresh(7);now+=2000;ArmMotor_Update();assert(ArmMotor_Ready());
 now+=100001;ArmMotor_Update();assert(!ArmMotor_Ready());
 fresh(5);fresh(6);fresh(7);ArmMotor_Update();assert(ArmMotor_Ready());near(arm_lift_now,2);near(arm_yaw_now,10);
 // Valid targets on unselected axes stay unchanged; illegal ones are bounded at the motor entry.
 ext_motor.Out_Angle=ext_motor.Now_Angle-20;
 lift_motor.Out_Angle=lift_motor.Now_Angle-400;
 float ext_target=ext_motor.Out_Angle,lift_target=lift_motor.Out_Angle;
 Mech_Update();near(ext_motor.Out_Angle,ext_target);near(lift_motor.Out_Angle,lift_target);
 // Reproduce one silent extension motor while lift and yaw keep reporting.
 now+=103000;fresh(5);fresh(7);ext_motor.Out_Current=400;
 Mech_Update();assert(!ArmMotor_Ready()&&arm_bad_id==6&&arm_bad_reason==1);
 near(arm_bad_age_ms,103);near(ext_motor.Out_Current,0);
 now+=29000000;fresh(5);fresh(7);Mech_Update();
 assert(!ArmMotor_Ready()&&arm_bad_id==6&&arm_bad_age_ms>29000);
 fresh(6);Mech_Update();assert(ArmMotor_Ready());
 // Positive engineering extension must command the negative rotor direction on this car.
 ArmPose_Move((ArmPose){arm_yaw_now,100,43.66f});
 near(ext_motor.Out_Angle,arm_ext_zero-100/ext_k);
 near(lift_motor.Out_Angle,arm_lift_zero-43.66f/lift_k);
 ext_motor.Now_Angle=ext_motor.Out_Angle;lift_motor.Now_Angle=lift_motor.Out_Angle;
 ArmMotor_Update();near(arm_ext_now,100);near(arm_lift_now,43.66f);
 ArmPose_Move((ArmPose){arm_yaw_now,0,0});
 near(ext_motor.Out_Angle,arm_ext_zero);near(lift_motor.Out_Angle,arm_lift_zero);
 ext_motor.Now_Angle=ext_motor.Out_Angle;lift_motor.Now_Angle=lift_motor.Out_Angle;
 ArmMotor_Update();near(arm_ext_now,0);near(arm_lift_now,0);
 ext_motor.Out_Angle=arm_ext_zero+10000;lift_motor.Out_Angle=arm_lift_zero-99999;
 Mech_Update();
 near((ext_motor.Out_Angle-arm_ext_zero)*ext_k/ext_dir,0);
 near((lift_motor.Out_Angle-arm_lift_zero)*lift_k/lift_dir,ARM_LIFT_MAX_MM);
 puts("PASS actual arm/Mech_Update: registered limits and out-of-range clipping, signed extension target/feedback roundtrip 100mm and zero, lift signed roundtrip 43.66mm and zero, 41:69 ratio, independent first-feedback zeros, no auto rezero after dropout, relative travel, hold, unselected-axis targets unchanged");
}
'''
coord=(ROOT/'USER/coord_tf.c').read_text(encoding='utf-8')
def source_value(name):
    return re.search(r'float\s+'+name+r'\s*=\s*([^;]+);',coord)[1].strip()
assert float(source_value('ext_dir'))==-1
assert float(source_value('lift_dir'))==-1
MAIN=MAIN.replace('__EXT_DIR__',source_value('ext_dir')).replace('__LIFT_DIR__',source_value('lift_dir'))
preset=(ROOT/'USER/arm_preset.c').read_text(encoding='utf-8')
pose_start=preset.index('void ArmPose_Move(')
pose_end=preset.index('uint8_t ArmPose_At',pose_start)
with tempfile.TemporaryDirectory(prefix='agv_arm_startup_') as folder:
    target = Path(folder)
    shutil.copy2(ROOT/"USER/motor_bus.h", target/"motor_bus.h")
    for name in ['arm_motor.c', 'arm_motor.h', 'mech_calibration.h', 'eye_station.h']:
        shutil.copy2(ROOT/'USER'/name, target/name)
    source = (ROOT/'USER/mechanism_control.c').read_text(encoding='utf-8')
    claw_start = source.index('void Gimbal_Move_Abs(float angle)')
    claw_end = source.index('\n}', source.index('void Claw_Move_Abs(float angle)')) + 2
    (target/'claw_move.c').write_text(source[claw_start:claw_end], encoding='utf-8')
    start = source.index('void Mech_Update(void)')
    end = source.index('void Grab_Start(void)', start)
    (target/'mech_update.c').write_text(source[start:end], encoding='utf-8')
    (target/'host.h').write_text(HEAD, encoding='utf-8')
    (target/'arm_pose_move.c').write_text(preset[pose_start:pose_end],encoding='utf-8')
    for name in ['mechanism_control.h', 'coord_tf.h', 'rcs.h']:
        (target/name).write_text('#include "host.h"\n', encoding='utf-8')
    (target/'test.c').write_text(MAIN, encoding='utf-8')
    for bus in (1, 2):
        subprocess.run(['gcc', '-DMOTOR_CAN_BUS='+str(bus), '-std=c11', '-Wall', '-Werror', '-I', str(target),
                        str(target/'test.c'), '-o', str(target/'test.exe')], check=True)
        subprocess.run([str(target/'test.exe')], check=True)
