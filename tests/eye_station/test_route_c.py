"""Actual route + current station code, no hardware."""
from pathlib import Path
import subprocess,tempfile,shutil
ROOT=Path(__file__).resolve().parents[2]
HEAD=r'''
#ifndef HOST_RCS
#define HOST_RCS
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#define DEG2RAD 0.01745329252f
#define ACTION_FIELD_XY_DIR -1.f
#define ACTION_COORD_ROT_DIR 1.f
#define AGV_ACT_NONE 0
#define VISION_COMM_RESPONSE_CRANE_DONE 0x43
#define UPCTRL_TASK_CYCLE_MS 5
#define AGV_LAT_V1 1
typedef struct {float Out_Angle,Now_Angle;int Speed;} Motor_Ctrl_Node;
typedef struct {float P,I,D,Limit_Output;} PID_Struct;
typedef struct {float Servo_angle,Servo_Max_Angle;} PWM_Device_t;
typedef struct {float x,y,z;} Vec3;
typedef struct {float x,y,yaw;} Action_Pose;
typedef struct {float x,y,yaw;uint32_t t_us;uint8_t valid,src;} Loc_Pose;
extern Motor_Ctrl_Node ext_motor,lift_motor,gimbal_motor;
extern PWM_Device_t claw_servo,tray_servo,gimbal_servo;
extern float ext_k,lift_k,ext_dir,lift_dir,gimbal_tar,claw_tar,tray_tar;
extern volatile float arm_work_yaw,arm_ext_zero,arm_lift_zero;
extern volatile float arm_yaw_now,arm_ext_now,arm_lift_now;
extern volatile uint8_t arm_zeroed,arm_feedback_ok,loc_zeroed;
extern volatile uint8_t act_kind,act_step,act_slot,mis_nav_running,mis_stop,mis_qr_valid,base_rel_active,ring_shift_state,field_reverse_x,field_reverse_y;
extern volatile uint32_t obj_cnt,ring_cnt,obj_us,ring_us;
extern volatile Vec3 obj_cam,ring_off;
extern volatile float obj_yaw,ring_yaw;
extern volatile uint8_t obj_yaw_ok,ring_yaw_ok;
extern float tray_id1_deg,tray_id2_deg,tray_id3_deg;
uint32_t RTOS_Get_RealTime_Us(void);
float MotorNode_Get_Angle(Motor_Ctrl_Node*);
int MotorNode_Get_Speed(Motor_Ctrl_Node*);
void Claw_Move_Abs(float);void Gimbal_Move_Abs(float);void Tray_Move_Abs(float);
uint8_t ArmMotor_Ready(void);uint8_t ArmMotor_Settled(void);void ArmMotor_Hold(void);
uint8_t Loc_Ready(void);Loc_Pose Loc_Get(void);
void Action_Localization_FieldVelocityToBody(float,float,float*,float*);
void BaseMove_P2P(float,float,float);void BaseMove_BackRight(float,float,float);
void BaseMove_NavBegin(float,float,float);void BaseMove_NavEnd(void);
Vec3 Cam_Vec_To_Base(Vec3);
void RouteExec_Status(uint8_t*);
void Action_PlaceAlign_Reset(void);
void Screen_ReportGrabSuccess(void);void Screen_ReportPlaceSuccess(void);
void Vision_Comm_Send_Response(int);
uint8_t Vision_Comm_Send_Command(uint8_t,const uint8_t*);
uint8_t Vision_Comm_Send_Data(uint8_t,const uint8_t*,uint8_t);

#define VISION_COMM_RESPONSE_MOVE_DONE 0x39
#define AGV_NAV_POINT_COUNT 11
#define ACTION_LOC_NORMAL 0
extern volatile uint8_t loc_src;
typedef struct {uint8_t state;} Action_Recovery_Record;
extern Action_Recovery_Record action_recovery;
extern volatile uint8_t nav_fault;
extern volatile uint8_t mis_station,mis_zone,mis_phase,mis_nav_point;
extern volatile uint8_t ring_shift_test_cmd,ring_shift_test_time,ring_shift_test_id;
extern volatile uint8_t ring_shift_reason,ring_shift_id,ring_shift_zone,ring_shift_wait_cause,ring_shift_reject_id,ring_shift_reject_reason,mis_search_state;
extern volatile float ring_shift_max_mm,ring_shift_speed,ring_shift_vmax,ring_shift_dead_mm,ring_shift_target_x,ring_shift_target_y,ring_shift_target_yaw,ring_shift_test_dx,ring_shift_test_dy;
extern volatile uint32_t ring_shift_tx_count,ring_shift_wait_ms,mis_tx39_count,mis_reject_count,mis_duplicate_count;
typedef struct {uint8_t ready,order;} AgvNav_Setting;
typedef struct {Action_Pose *target;AgvNav_Setting *setting;} AgvNav_Point;
extern const AgvNav_Point nav_points[11];
uint8_t AgvField_Ready(void);uint8_t AgvField_PathSafe(float,float,float,float,float,float);
uint8_t AgvNav_Run(uint8_t,float,float);void AgvNav_Reset(void);void AgvNav_Edit(uint8_t);
Action_Pose AgvNav_Get_Target(uint8_t);
uint8_t MechCal_Owns(void);
#endif

'''
MAIN=r'''
#include "rcs.h"
#include "eye_station.h"
#include "eye_link.h"
#include "arm_preset.h"
#include "route_exec.h"
#include <assert.h>
#include <stdio.h>
Motor_Ctrl_Node ext_motor,lift_motor,gimbal_motor;
PWM_Device_t claw_servo,tray_servo,gimbal_servo;
float ext_k=1,lift_k=1,ext_dir=1,lift_dir=1,gimbal_tar,claw_tar,tray_tar;
volatile float arm_yaw_now,arm_ext_now,arm_lift_now,arm_ext_zero,arm_lift_zero;
volatile float arm_work_yaw=-155.909f;
volatile uint8_t arm_zeroed=1,arm_feedback_ok=1,loc_zeroed=1;
uint8_t arm_bad_id,arm_bad_reason;float arm_bad_age_ms;
volatile uint8_t act_kind,act_step,act_slot,mis_nav_running,mis_stop,mis_qr_valid,base_rel_active,ring_shift_state,field_reverse_x,field_reverse_y;
volatile uint32_t obj_cnt,ring_cnt,obj_us,ring_us;
volatile Vec3 obj_cam,ring_off;
volatile float obj_yaw,ring_yaw;
volatile uint8_t obj_yaw_ok,ring_yaw_ok;
float tray_id1_deg=30,tray_id2_deg=147,tray_id3_deg=268;
static int done39,pose28,node2b;static uint8_t last_event,last_reason;
static uint32_t us;static Loc_Pose pos={0,0,0,0,1,0};
static float vx,vy,wz;static int done43,close_calls,status29;static uint8_t seq;
uint32_t RTOS_Get_RealTime_Us(void){return us;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*m){return m->Now_Angle;}
int MotorNode_Get_Speed(Motor_Ctrl_Node*m){return m->Speed;}
void Claw_Move_Abs(float x){
 claw_tar=x;
 if(x==eye_close_deg){
  close_calls++;
  assert(fabsf(arm_ext_now-(ext_motor.Out_Angle-arm_ext_zero)*ext_k/ext_dir)<1.5f);
  assert(fabsf(arm_lift_now-(lift_motor.Out_Angle-arm_lift_zero)*lift_k/lift_dir)<1.5f);
  if(eye_active && eye_station==1)assert(fabsf(arm_lift_now-eye_grab.contact_lift)<1.5f);
  if(eye_active && eye_station==3)assert(fabsf(arm_lift_now-eye_back.contact_lift)<1.5f);
 }
}
void Gimbal_Move_Abs(float x){gimbal_tar=x;}
void Tray_Move_Abs(float x){tray_tar=x;}
uint8_t ArmMotor_Ready(void){return arm_feedback_ok;}
uint8_t ArmMotor_Settled(void){return !ext_motor.Speed&&!lift_motor.Speed&&!gimbal_motor.Speed&&fabsf(gimbal_tar-arm_yaw_now)<.6f&&fabsf(ext_motor.Out_Angle-arm_ext_now)<1.5f&&fabsf(lift_motor.Out_Angle-arm_lift_now)<1.5f;}
void ArmMotor_Hold(void){gimbal_tar=arm_yaw_now;ext_motor.Out_Angle=arm_ext_now;lift_motor.Out_Angle=arm_lift_now;}
uint8_t Loc_Ready(void){return pos.valid;}
Loc_Pose Loc_Get(void){return pos;}
void Action_Localization_FieldVelocityToBody(float x,float y,float*bx,float*by){float a=pos.yaw*DEG2RAD;*bx=-sinf(a)*x+cosf(a)*y;*by=-(cosf(a)*x+sinf(a)*y);}
void BaseMove_P2P(float x,float y,float z){vx=x;vy=y;wz=z;}
static int nav_comp_calls,nav_comp_context;
void BaseMove_NavBegin(float yaw,float speed,float cap){assert(isfinite(yaw)&&speed>0&&cap>=0);nav_comp_calls++;nav_comp_context=1;}
void BaseMove_NavEnd(void){nav_comp_context=0;}
void BaseMove_BackRight(float back,float right,float z){vx=-back;vy=-right;wz=z;}
Vec3 Cam_Vec_To_Base(Vec3 v){return v;}

void Action_PlaceAlign_Reset(void){}
void Screen_ReportGrabSuccess(void){}void Screen_ReportPlaceSuccess(void){}
void Vision_Comm_Send_Response(int code){assert(code==0x43||code==0x39);if(code==0x43)done43++;else done39++;}
uint8_t Vision_Comm_Send_Command(uint8_t c,const uint8_t*p){(void)c;(void)p;return 1;}

uint8_t Vision_Comm_Send_Data(uint8_t c,const uint8_t*p,uint8_t n){
 assert(n==6||n==10);if(c==0x29)status29++;
 if(c==0x28){assert(n==10);pose28++;}
 if(c==0x2b){assert(n==10);node2b++;}
 if(c==0x2a){last_event=p[1];last_reason=p[4];}return 1;
}
#include "eye_params.c"
#include "arm_preset.c"
#include "eye_station.c"
#include "eye_link.c"
static float follow(float n,float t,float s){return n+fmaxf(-s,fminf(s,t-n));}
static void plant(void){
 us+=5000;
 arm_yaw_now=follow(arm_yaw_now,gimbal_tar,4);arm_ext_now=follow(arm_ext_now,ext_motor.Out_Angle,2);arm_lift_now=follow(arm_lift_now,lift_motor.Out_Angle,2);
 gimbal_motor.Speed=fabsf(gimbal_tar-arm_yaw_now)>.05?100:0;ext_motor.Speed=fabsf(ext_motor.Out_Angle-arm_ext_now)>.05?100:0;lift_motor.Speed=fabsf(lift_motor.Out_Angle-arm_lift_now)>.05?100:0;
 ext_motor.Now_Angle=arm_ext_now;lift_motor.Now_Angle=arm_lift_now;gimbal_motor.Now_Angle=arm_yaw_now*36;
 claw_servo.Servo_angle=follow(claw_servo.Servo_angle,claw_tar,8);tray_servo.Servo_angle=follow(tray_servo.Servo_angle,tray_tar,8);
 float a=pos.yaw*DEG2RAD;pos.x+=(-cosf(a)*vx+sinf(a)*vy)*.005f;pos.y+=(-sinf(a)*vx-cosf(a)*vy)*.005f;pos.t_us=us;pos.yaw+=wz*.005f/DEG2RAD;
}
static void frame(uint8_t type,uint8_t flags,int x,int y,uint8_t label,uint8_t job,uint8_t station){
 uint8_t d[12]={seq,job,(uint8_t)((type<<4)|flags),label};
 d[4]=x&255;d[5]=(uint16_t)x>>8;d[6]=y&255;d[7]=(uint16_t)y>>8;d[10]=station;
 EyeLink_Frame(0x35,d,12,us);
}
static void camera(void){
 seq++;
 volatile EyeSetting*p=Setting();
 int x=lroundf(p->target_v),y=lroundf(p->target_u);
 if(((eye_station==2||eye_station==4)&&eye_step<=1) || (eye_station==5&&eye_step==0)){x=lroundf(eye_align_x);y=lroundf(eye_align_y);}
 frame(eye_target,1,x,y,eye_target_label,EyeStation_VisionJob(),eye_station);
 if(eye_station==1)frame(6,1,lroundf(eye_circle_stop_v),lroundf(eye_circle_stop_u),0,EyeStation_VisionJob(),1);
}
static void tick(int images){plant();if(images&&us%30000==0)camera();EyeStation_Update();}
static void reset(uint8_t station){
 eye_cmd=3;EyeStation_Update();ArmPreset_Cancel();arm_holding=0;eye_station=station;eye_batch=1;eye_setup_ready=eye_task_valid=1;eye_auto_back=0;eye_grab_fixed_mode=0;mis_stop=0;eye_cmd=1;EyeStation_Update();assert(eye_active);
}
static void finish(uint8_t station){
 reset(station);int old=done43,n=16000;
 while(eye_active&&eye_step<250&&--n)tick(1);
 if(eye_active)printf("stuck station=%d step=%d sub=%d err=%d us=%u\n",station,eye_step,eye_substep,eye_error,us);
 assert(n>0&&!eye_active&&eye_done==3&&done43-old==3);
 if(station==5){assert(eye_teach_mask==7);for(int i=0;i<3;i++)assert(fabsf(eye_taught[i].lift-eye_stack.contact_lift)<1.5f);}
}

volatile uint8_t loc_src;
Action_Recovery_Record action_recovery;
volatile uint8_t nav_fault,mis_station,mis_zone,mis_phase,mis_nav_point;
volatile uint8_t ring_shift_test_cmd,ring_shift_test_time=30,ring_shift_test_id=1;
volatile uint8_t ring_shift_reason,ring_shift_id,ring_shift_zone,ring_shift_wait_cause,ring_shift_reject_id,ring_shift_reject_reason,mis_search_state;
volatile float ring_shift_max_mm=600,ring_shift_speed=80,ring_shift_vmax=100,ring_shift_dead_mm=10,ring_shift_target_x,ring_shift_target_y,ring_shift_target_yaw,ring_shift_test_dx,ring_shift_test_dy;
volatile uint32_t ring_shift_tx_count,ring_shift_wait_ms,mis_tx39_count,mis_reject_count,mis_duplicate_count;
static AgvNav_Setting setting={1,0};static Action_Pose oldpoints[11];
const AgvNav_Point nav_points[11]={{oldpoints,&setting}};
static uint8_t old_run[40],old_runs;
uint8_t MechCal_Owns(void){return 0;}
uint8_t AgvField_Ready(void){return 0;}
uint8_t AgvField_PathSafe(float a,float b,float c,float d,float e,float f){(void)a;(void)b;(void)c;(void)d;(void)e;(void)f;return 1;}
uint8_t AgvNav_Run(uint8_t n,float a,float b){(void)a;(void)b;old_run[old_runs++]=n;return 1;}
void AgvNav_Reset(void){}void AgvNav_Edit(uint8_t b){(void)b;}
Action_Pose AgvNav_Get_Target(uint8_t n){return oldpoints[n-1];}
#include "route_exec.c"
static void run(int images){plant();if(images&&us%30000==0){RouteExec_OnRx(us);camera();}if(!RouteExec_Update())EyeStation_Update();}
static void clear(void){
 eye_cmd=3;EyeStation_Update();route_cmd=5;RouteExec_Update();route_owner=2;route_station_owned=0;route_rx_us=us;
 eye_setup_ready=eye_task_valid=1;eye_auto_back=0;pos.valid=1;
}
static void pathcmd(uint8_t id,uint8_t count,uint8_t a,uint8_t b){uint8_t d[10]={id,count,a,b};RouteExec_OnRx(us);RouteExec_OnFrame(0x36,d,10);}
int main(void){
 // Real adapter returns right/front; test plant consumes front/left.
 pos.x=pos.y=pos.yaw=0;
 Move(-80,0,0,30,1);assert(vx>0&&fabsf(vy)<.001f);
 Move(0,80,0,30,1);assert(vy<0&&fabsf(vx)<.001f);
 // Functional route simulation uses explicit valid taught extents for the uncalibrated stations.
 for(int i=0;i<3;i++){eye_stack.ring_ext[i]=999;eye_stack.ring_yaw[i]=999;}
 EyeStation_OnQr("412+321+214+312",15);
 clear();route_auto_work=0;route_owner=1;
 pathcmd(1,1,1,0);run(1);assert(!route_busy&&last_event==2&&last_reason==2);
 route_nodes[0]=(RouteNode){-100,0,0,1};route_nodes[1]=(RouteNode){-200,0,90,1};
 pathcmd(2,2,1,2);assert(route_busy);int n=10000;
 while(route_busy&&--n)run(1);assert(n>0&&route_state==3&&route_node_now==2&&done39==1);
 pathcmd(2,2,1,2);for(int i=0;i<20;i++)run(1);assert(!route_busy&&done39==1);
 pathcmd(2,1,1,0);run(1);assert(last_event==2&&last_reason==16);
 route_owner=2;pathcmd(3,1,1,0);run(1);assert(last_reason==4&&!route_busy);
 route_owner=1;route_auto_work=1;route_nodes[15]=(RouteNode){pos.x,pos.y,pos.yaw,1};pathcmd(4,1,16,0);
 n=4000;while(!eye_active&&--n)run(1);assert(n>0&&eye_station==1);
 pathcmd(5,1,1,0);run(1);assert(last_event==2&&last_reason==3&&eye_active);
 clear();route_owner=1;route_auto_work=0;route_nodes[0]=(RouteNode){-600,0,0,1};pathcmd(6,1,1,0);
 for(int i=0;i<100;i++)run(1);route_cmd=3;run(1);assert(route_state==4&&vx==0&&vy==0);
 route_cmd=4;run(1);assert(route_state!=4);
 route_cmd=2;run(0);assert(!route_busy&&vx==0&&vy==0);
 clear();assert(RouteExec_StartVisionFlow());uint8_t region[6]={1};RouteExec_OnRx(us);RouteExec_OnFrame(0x21,region,6);
 run(1);pos.valid=0;action_recovery.state=1;for(int i=0;i<30;i++)run(1);assert(route_busy&&route_state!=5&&vx==0&&vy==0);
 pos.valid=1;action_recovery.state=0;n=4000;while(route_state!=3&&--n)run(1);assert(n>0&&old_run[old_runs-1]==1);
 clear();eye_station=3;eye_cmd=1;EyeStation_Update();
 // Center step7 must finish its own job0/43 before ordinary coarse search can start.
 n=4000;while(eye_step!=1&&--n)run(1);assert(n>0&&eye_active&&!arm_holding);
 uint8_t shift2[6]={0,0,50,0,0,32};
 RouteExec_OnFrame(0x23,shift2,6);int d39=done39,d43=done43;
 n=15000;while(ring_shift_state!=3&&--n)run(1);assert(n>0&&done39==d39&&done43==d43);
 assert(pose28>0&&node2b==18);
 // Custom route must keep its initial heading while the reported position shifts during rotation.
 clear();route_auto_work=0;route_owner=1;pos.x=pos.y=pos.yaw=0;
 route_nodes[0]=(RouteNode){0,-600,0,1};pathcmd(41,1,1,0);
 n=4000;while(route_busy && route_stage!=1 && --n)run(1);
 assert(n&&route_busy);run(1);assert(fabsf(route_target_yaw-90)<.1f);
 pos.x+=55;run(1);assert(route_stage==1&&fabsf(route_target_yaw-90)<.1f);
 n=6000;while(route_busy&&--n)run(1);assert(n&&route_state==3);
 // A node-route work yaw must override the unrelated legacy point table.
 clear();route_auto_work=1;route_owner=1;pos.x=pos.y=pos.yaw=0;
 route_nodes[16]=(RouteNode){0,0,90,1};pathcmd(42,1,17,0);
 n=8000;while(!eye_active&&--n)run(1);
 assert(n>0&&eye_station==2&&fabsf(eye_work_yaw-90)<.001f);
 route_nodes[16].yaw=180;assert(fabsf(eye_work_yaw-90)<.001f);
 clear();
 // 视觉强启 0x46 同样走视觉全流程入口；payload不是1时不启动。
 uint8_t force46[6]={1,0,0,0,0,0},force46off[6]={0};
 RouteExec_OnRx(us);
 assert(RouteExec_OnFrame(0x46,force46off,6));assert(route_owner==2);
 assert(RouteExec_OnFrame(0x46,force46,6));assert(route_owner==1&&route_phase==1&&!route_busy);
 clear();
 assert(nav_comp_calls>0&&!nav_comp_context);
 puts("PASS actual route: path validity/duplicates/owner, automatic work, panel pause/stop, legacy21 Action recovery, queued23/idempotence/no false completion, 25Hz28, boot node table, vision 46 start");
 return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='eye_route_current_') as directory:
    t=Path(directory)
    for name in ['route_exec.c','route_exec.h','eye_station.c','eye_station.h','eye_params.c','eye_link.c','eye_link.h','arm_preset.c','arm_preset.h']:
        shutil.copy2(ROOT/'USER'/name,t/name)
    (t/'host.h').write_text(HEAD,encoding='utf-8')
    for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','mech_calibration.h']:
        (t/name).write_text('#include "host.h"\n',encoding='utf-8')
    (t/'test.c').write_text(MAIN,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-Wno-misleading-indentation','-Wno-array-parameter','-I',str(t),str(t/'test.c'),'-lm','-o',str(t/'test.exe')],check=True)
    subprocess.run([str(t/'test.exe')],check=True)
