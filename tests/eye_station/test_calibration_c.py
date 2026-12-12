"""Run actual calibration + metric observation C sources with a controllable CAN clock."""
from pathlib import Path
import tempfile
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
HEADER = r'''
#ifndef HOST_H
#define HOST_H
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
typedef struct {float Integral,Last_Error,Last_Current,Last_Diff,Limit_Output;} PID_Struct;
typedef struct {float Out_Angle,Out_Spd,Out_Current;uint8_t CAN_ID;PID_Struct* Motor_Angle_PID;} Motor_Ctrl_Node;
typedef struct {float Servo_angle;} Servo;
extern Motor_Ctrl_Node ext_motor,lift_motor,gimbal_motor,base_move_node[4];
extern Servo tray_servo,claw_servo;
extern volatile float arm_ext_now,arm_lift_now,arm_yaw_now,arm_ext_zero,arm_lift_zero;
extern volatile float arm_yaw_min,arm_yaw_max,gimbal_tar,arm_work_yaw;
extern float ext_k,lift_k,ext_dir,lift_dir,tray_tar,claw_tar;
extern uint8_t route_busy,eye_active,act_kind,base_rel_active,route_cmd,eye_cmd;
extern uint8_t route_owner,route_owner_request,route_estop,mis_stop;
extern uint8_t eye_job,eye_station,eye_step,eye_done,eye_error;
extern uint8_t eye_test_active,eye_test_cmd;
extern float eye_frame_ms;
extern volatile float eye_ext_min,eye_ext_max,eye_lift_min,eye_lift_max;

#define ARM_GIMBAL_CAN_ID 7
#define CAN_GROUP_1 0
#define CAN_GROUP_2 1
#include "motor_bus.h"
extern volatile float arm_yaw_ratio,arm_yaw_dir;
void MotorNode_Update_Spd(int16_t,Motor_Ctrl_Node*);
void MotorNode_Update_Angle(float,Motor_Ctrl_Node*);
void MotorNode_Update_Current(int16_t,Motor_Ctrl_Node*);
void MotorList_Excute_RM_Group(uint8_t,uint8_t);
uint32_t RTOS_Get_RealTime_Us(void);
float MotorNode_Get_Speed(Motor_Ctrl_Node*);
float MotorNode_Get_Angle(Motor_Ctrl_Node*);
void ArmMotor_Hold(void);void ArmMotor_SetZero(uint8_t);
void BaseMove_P2P(float,float,float);
void Gimbal_Move_Abs(float);void Tray_Move_Abs(float);void Claw_Move_Abs(float);
uint8_t EyeStation_VisionJob(void);
void RouteExec_Status(uint8_t*);
uint8_t Vision_Comm_Send_Data(uint8_t,const uint8_t*,uint8_t);
#endif
'''
MAIN = r'''
#include "host.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
Motor_Ctrl_Node ext_motor,lift_motor,gimbal_motor,base_move_node[4];
PID_Struct position_pid={.Limit_Output=1000};
volatile float arm_yaw_ratio=36.0f*69/41,arm_yaw_dir=1;
Servo tray_servo,claw_servo;
volatile float arm_ext_now,arm_lift_now,arm_yaw_now,arm_ext_zero=100,arm_lift_zero=200;
volatile float arm_yaw_min=-180,arm_yaw_max=180,gimbal_tar,arm_work_yaw;
float ext_k=.01f,lift_k=.02f,ext_dir=1,lift_dir=-1,tray_tar,claw_tar;
uint8_t route_busy,eye_active,act_kind,base_rel_active,route_cmd,eye_cmd;
uint8_t route_owner,route_owner_request,route_estop,mis_stop;
uint8_t eye_job,eye_station=1,eye_step,eye_done,eye_error,eye_task_valid=1;
volatile float eye_ext_min=0,eye_ext_max=139.98f,eye_lift_min=0,eye_lift_max=168.45f;
uint8_t eye_test_active,eye_test_cmd;
float eye_frame_ms=150;
volatile uint32_t motor_rx_count[9],motor_rx_us[9];
volatile int16_t motor_feedback_current[9];volatile uint8_t motor_feedback_aux[9];
static uint32_t clock_us=10000;static int holds,base_stops;static uint8_t wire_job=1;
uint32_t RTOS_Get_RealTime_Us(void){return clock_us;}
float MotorNode_Get_Speed(Motor_Ctrl_Node*n){return n->Out_Spd;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*n){return n->Out_Angle;}
static int speed_calls,angle_calls,wheel_calls[4];
void MotorNode_Update_Spd(int16_t v,Motor_Ctrl_Node*n){n->Out_Spd=v;speed_calls++;for(int i=0;i<4;i++)if(n==&base_move_node[i])wheel_calls[i]++;}
void MotorNode_Update_Angle(float v,Motor_Ctrl_Node*n){n->Out_Angle=v;n->Out_Spd=0;angle_calls++;}
void MotorNode_Update_Current(int16_t v,Motor_Ctrl_Node*n){n->Out_Current=v;}
void MotorList_Excute_RM_Group(uint8_t g,uint8_t id){assert(g==MOTOR_BUS_GROUP&&id==1);base_stops++;}
void ArmMotor_Hold(void){holds++;gimbal_tar=arm_yaw_now;}
void ArmMotor_SetZero(uint8_t a){if(a==1)arm_ext_now=0;}
void BaseMove_P2P(float x,float y,float z){assert(x==0&&y==0&&z==0);base_stops++;}
void Gimbal_Move_Abs(float v){gimbal_tar=v;}
void Tray_Move_Abs(float v){tray_tar=v;}
void Claw_Move_Abs(float v){claw_tar=v;}
uint8_t EyeStation_VisionJob(void){return eye_active?wire_job:0;}
void RouteExec_Status(uint8_t*d){(void)d;}
uint8_t Vision_Comm_Send_Data(uint8_t c,const uint8_t*d,uint8_t n){(void)c;(void)d;(void)n;return 1;}
uint8_t EyeStation_ResolveObservation(uint8_t type,uint8_t label,volatile uint8_t*c,volatile uint8_t*s,volatile uint8_t*r){
 *c=*s=*r=type==6?0:label;return type==6?label==0:(label>=1&&label<=3);
}
#include "arm_limit_mm.c"
#include "mech_calibration.c"
#include "eye_link.c"
static void fresh(uint8_t a){motor_rx_count[a]++;motor_rx_us[a]=clock_us;}
int main(void){
 const uint8_t wheel_ids[4]={1,2,3,4};for(int i=0;i<4;i++)base_move_node[i].CAN_ID=wheel_ids[i];
 assert(Id(6)==1&&Id(7)==2&&Id(8)==3&&Id(9)==4);
 motor_rx_count[1]=3;motor_rx_us[1]=clock_us;assert(Fresh(6)&&!Fresh(8));motor_rx_count[1]=0;
 ext_motor.Motor_Angle_PID=lift_motor.Motor_Angle_PID=gimbal_motor.Motor_Angle_PID=&position_pid;
 assert(!MechCal_Owns());assert(MechCal_Request(1,0,5)==1);
 assert(!MechCal_Enable(1));assert(MechCal_Request(1,0,5)==4);
 motor_rx_count[6]=3;motor_rx_us[6]=clock_us;
 assert(!MechCal_Request(1,0,5));assert(fabsf(ext_motor.Out_Angle-600)<.01f);
 assert(MechCal_Request(1,0,6)==2);
 arm_ext_now=5;ext_motor.Out_Spd=0;
 MechCal_Update();clock_us+=30000;fresh(6);MechCal_Update();
 assert(mech_cal_state==1);clock_us+=30000;fresh(6);MechCal_Update();
 assert(mech_cal_state==2 && mech_cal_settle_ms==60);
 assert(MechCal_Request(1,0,189)==5);assert(MechCal_Request(2,0,149)==4);
 motor_rx_count[5]=3;motor_rx_us[5]=clock_us;
 assert(MechCal_Request(2,0,eye_lift_max+1)==5);assert(!MechCal_Request(2,0,10));
 assert(fabsf(lift_motor.Out_Angle-(-300))<.01f);
 MechCal_Stop();assert(mech_cal_state==4);assert(MechCal_Request(1,0,0)==1);
 assert(!MechCal_Enable(1));int old=holds;clock_us+=1000001;MechCal_Update();
 assert(mech_cal_state==5 && holds==old+1);MechCal_Update();assert(holds==old+1);
 assert(!MechCal_Enable(1));motor_rx_us[6]=clock_us;assert(!MechCal_Request(1,1,2));
 assert(mech_cal_target==7);clock_us+=100001;MechCal_Update();assert(mech_cal_state==6);
 assert(!MechCal_Enable(1));motor_rx_us[6]=clock_us;assert(!MechCal_Request(1,0,8));
 mech_cal_timeout_s=.01f;clock_us+=20000;fresh(6);MechCal_Update();assert(mech_cal_state==7);
 float out[MECH_CAL_FIELDS];motor_feedback_current[6]=-432;ext_motor.Out_Current=123;
 MechCal_Snapshot(out);assert(out[11]==123 && out[12]==-432 && isnan(out[13]));
 assert(MechCal_RecordWork()==4);
 motor_rx_count[7]=3;motor_rx_us[7]=clock_us;arm_yaw_now=27;
 assert(!MechCal_RecordWork());assert(arm_work_yaw==27);
 assert(!MechCal_Enable(1));assert(!MechCal_Request(5,0,30));
 MechCal_Snapshot(out);assert(out[5]==30 && out[6]==0 && out[17]==0 && isnan(out[12]));
 MechCal_Stop();assert(claw_tar==claw_servo.Servo_angle);
 mech_cal_timeout_s=15;
 // The independent speed loop bypasses the position loop and stops at its deadline.
 assert(!MechCal_Enable(1));arm_ext_now=5;fresh(6);
 assert(MechCal_RequestSpeed(4,100,100)==3);
 assert(MechCal_RequestSpeed(1,100.5f,100)==3);
 assert(!MechCal_RequestSpeed(1,200,100));int angle_before=angle_calls,spd_before=speed_calls;
 assert(!MechCal_DriveSpeed(2));assert(MechCal_DriveSpeed(1));
 assert(speed_calls==spd_before+1&&angle_calls==angle_before&&ext_motor.Out_Spd==200);
 MechCal_Update();assert(mech_cal_state==1); // Starting position is not speed completion.
 clock_us+=100000;fresh(6);assert(MechCal_DriveSpeed(1));assert(mech_cal_state==2&&ext_motor.Out_Spd==0);
 assert(position_pid.Last_Current==ext_motor.Out_Angle);
 arm_ext_now=eye_ext_max;assert(MechCal_RequestSpeed(1,100,200)==5);arm_ext_now=5;
 // Exactly one wheel-group output, with only the selected wheel nonzero.
 assert(!MechCal_Enable(1));for(int i=1;i<=4;i++){motor_rx_count[i]=3;fresh(i);}
 assert(MechCal_Request(6,0,1)==3);assert(MechCal_RequestSpeed(6,501,100)==5);
 assert(!MechCal_RequestSpeed(7,-100,100));
 for(int i=0;i<4;i++){wheel_calls[i]=0;}
 int groups=base_stops;
 MechCal_Update();assert(base_stops==groups+1);
 for(int i=0;i<4;i++){assert(wheel_calls[i]==1);assert(base_move_node[i].Out_Spd==(i==1?-100:0));}
 clock_us+=100000;for(int i=1;i<=4;i++)fresh(i);MechCal_Update();assert(mech_cal_state==2);
 for(int i=0;i<4;i++)assert(base_move_node[i].Out_Spd==0);
 assert(!MechCal_RequestSpeed(6,100,2000));clock_us+=1000001;for(int i=1;i<=4;i++)fresh(i);
 MechCal_Update();assert(mech_cal_state==5);for(int i=0;i<4;i++)assert(base_move_node[i].Out_Spd==0);
 assert(!MechCal_Enable(1));for(int i=1;i<=4;i++)fresh(i);
 assert(!MechCal_RequestSpeed(9,-100,500));clock_us+=100001;MechCal_Update();assert(mech_cal_state==6);
 assert(base_move_node[3].Out_Current==0);
 // Wire capture works when no FSM is active, using signed mm / centidegrees.
 uint8_t d[12]={250,1,0x11,3,0xfb,0xff,0x8b,0,0x9c,0xff,1,0};
 assert(EyeLink_Frame(0x35,d,12,clock_us));assert(eye_wire_count==1);
 assert(eye_wire.u==-5 && eye_wire.v==139 && fabsf(eye_wire.yaw+1)<.001f);
 eye_active=1;EyeLink_Task(1,3,1);EyeLink_Frame(0x35,d,12,clock_us);
 assert(eye_object.count==1 && EyeLink_Visible(&eye_object));
 EyeLink_Frame(0x35,d,12,clock_us);assert(eye_rx_old==1);
 d[2]=0x61;d[3]=0;EyeLink_Frame(0x35,d,12,clock_us);
 assert(eye_circle.count==1); // Same seq, two independently tracked streams.
 d[0]++;d[1]=2;d[2]=0x11;d[3]=3;EyeLink_Frame(0x35,d,12,clock_us);
 assert(eye_object.count==1);d[1]=1;d[10]=2;EyeLink_Frame(0x35,d,12,clock_us);
 assert(eye_object.count==1);d[10]=1;d[2]=0x10;EyeLink_Frame(0x35,d,12,clock_us);
 assert(!EyeLink_Visible(&eye_object));d[0]++;d[2]=0x11;EyeLink_Frame(0x35,d,12,clock_us);
 assert(EyeLink_Visible(&eye_object));clock_us+=150001;assert(!EyeLink_Visible(&eye_object));
 d[11]=1;uint32_t count=eye_wire_count;EyeLink_Frame(0x35,d,12,clock_us);assert(eye_wire_count==count);
 assert(base_stops>0);puts("PASS actual C: mm conversion, bounds, feedback settling, H/rearm, timeout latching, actual current, 16B metric35, station/job gating, missing/stale frames, speed bypass/deadline, four-wheel isolation and loss stop");
}
'''

arm=(ROOT/'USER/arm_motor.c').read_text(encoding='utf-8')
limit_mm=arm[arm.index('float ArmMotor_LimitMm('):arm.index('static uint8_t LimitAxis(')]
with tempfile.TemporaryDirectory(prefix='agv_cal_') as folder:
    target = Path(folder)
    shutil.copy2(ROOT/"USER/motor_bus.h", target/"motor_bus.h")
    for name in ['mech_calibration.c', 'mech_calibration.h', 'eye_link.c', 'eye_link.h']:
        shutil.copy2(ROOT/'USER'/name, target/name)
    (target/'host.h').write_text(HEADER, encoding='utf-8')
    (target/'arm_limit_mm.c').write_text('#define ARM_EXT_MAX_MM 139.98f\n#define ARM_LIFT_MAX_MM 168.45f\n'+limit_mm,encoding='utf-8')
    for name in ['arm_motor.h', 'coord_tf.h', 'eye_station.h', 'agv_mission.h',
                 'agv_actions.h', 'route_exec.h', 'rcs.h', 'vision_comm.h']:
        (target/name).write_text('#include "host.h"\n', encoding='utf-8')
    (target/'test.c').write_text(MAIN, encoding='utf-8')
    for bus in (1, 2):
        subprocess.run(['gcc', '-DMOTOR_CAN_BUS='+str(bus), '-std=c11', '-Wall', '-Werror', '-I', str(target),
                        str(target/'test.c'), '-o', str(target/'test.exe')], check=True)
        subprocess.run([str(target/'test.exe')], check=True)
