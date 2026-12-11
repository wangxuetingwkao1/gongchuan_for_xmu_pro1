from pathlib import Path
import shutil, subprocess, tempfile
D=Path(__file__).resolve().parents[1]
T=Path(tempfile.mkdtemp(prefix='agv-mission-host-'))
T.mkdir(exist_ok=True)
for n in ['mcu_heartbeat.h','agv_observe.h','action_localization.h','agv_actions.c','agv_actions.h','agv_navigation.h','agv_mission.c','agv_mission.h','vision_cmd.c','vision_cmd.h','vision_comm.c','vision_comm.h']:
    shutil.copy2(D/'USER'/n,T/n)
def put(n,s): (T/n).write_text(s,encoding='utf-8')
# Screen IO is replaced only in the host test; real completion calls remain compiled.
put('screen_hmi.h', '#pragma once\nvoid Screen_ReportGrabSuccess(void);void Screen_ReportPlaceSuccess(void);void Screen_SetText(const char*,const char*);\n')
put('RCS_Pin_Mapping.h','''#ifndef PIN_H
#define PIN_H
#include <stdint.h>
typedef struct {void *USARTx,*GPIOx;uint16_t GPIO_Pin_Tx,GPIO_Pin_Rx;} RCS_PIN_USART;
#endif
''')
put('coord_tf.h','''#ifndef COORD_H
#define COORD_H
typedef struct {float x,y,z;} Vec3;
#endif
''')
put('rcs.h','''#ifndef RCS_H
#define RCS_H
#include <stdint.h>
#include <math.h>
#include <stddef.h>
#include "RCS_Pin_Mapping.h"
typedef struct {float P,I,D,Integral,Last_Error,Last_Diff,Limit_Output;} PID_Struct;
extern PID_Struct base_speed_pid[4];
float Get_Gyro_Z(void);
#define SET 1
#define USART_IT_RXNE 1
#define USART_IT_TXE 2
#define ENABLE 1
#define DISABLE 0
#define VISION_PRI 1
uint32_t RTOS_Get_RealTime_Us(void);
void BaseMove_P2P(float,float,float);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
void __DMB(void);
void delay_ms(int);
void RCS_USART_Config(void*,void*,uint16_t,uint16_t,void(*)(void),uint32_t,int);
void RCS_USART_Send_Data(void*,uint8_t*,uint8_t);
int USART_GetITStatus(void*,int);
int RCS_USART_Accept_Char(void*);
void USART_ClearITPendingBit(void*,int);
void USART_ITConfig(void*,int,int);
void USART_SendData(void*,uint16_t);
#endif
''')
put('mechanism_control.h','''#ifndef MECH_H
#define MECH_H
typedef struct {float Out_Angle,Now_Angle;} Motor_Ctrl_Node;
typedef struct {float Servo_angle;} ServoNode;
extern Motor_Ctrl_Node ext_motor,lift_motor;
extern ServoNode tray_servo,claw_servo,gimbal_servo;
extern float tray_tar,claw_tar,gimbal_tar,dbg_err,ext_k,lift_k,ext_dir,lift_dir;
float MotorNode_Get_Angle(Motor_Ctrl_Node*);
void Tray_Move_Abs(float);void Claw_Move_Abs(float);void Gimbal_Move_Abs(float);
void Ext_Move_Dist(float);void Lift_Move_Dist(float);
#endif
''')
put('GPS_Action.h','''#include <stdint.h>
extern volatile uint32_t gps_action_rx_count,gps_action_rx_us;
''')
manual_source='volatile uint8_t test_send_resp;\nvolatile uint32_t manual_tx39_count;\nvolatile uint32_t manual_tx43_count;\nstatic void Manual_Response_Update(void)\n{\n    uint8_t cmd = test_send_resp;\n    test_send_resp = 0;\n    if (cmd == 1U)\n    {\n        Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);\n        manual_tx39_count++;\n    }\n    else if (cmd == 3U)\n    {\n        Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);\n        manual_tx43_count++;\n    }\n}\n\n'
put('test.c',r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rcs.h"
#include "mechanism_control.h"
#include "action_localization.h"
#include "agv_actions.h"
#include "agv_mission.h"
#include "vision_cmd.h"
Motor_Ctrl_Node ext_motor,lift_motor;
ServoNode tray_servo,claw_servo,gimbal_servo;
float tray_tar,claw_tar,gimbal_tar,dbg_err=20,ext_k=1,lift_k=1,ext_dir=1,lift_dir=1;
volatile Action_Pose action_localization_pose;
volatile Action_Recovery_Record action_recovery;
volatile uint32_t gps_action_rx_count,gps_action_rx_us;
uint32_t screen_test_grab,screen_test_place;
void Screen_ReportGrabSuccess(void){screen_test_grab++;}
void Screen_ReportPlaceSuccess(void){screen_test_place++;}
void Screen_SetText(const char*a,const char*b){(void)a;(void)b;}
uint32_t clock_us=1000000U;
float last_move_yaw,last_turn_yaw;
int tx43,tx39,stops,align_calls,move_calls,turn_calls,checks,nav_reached=1,align_reached=1,turn_reached=1;
float ext_log[32],lift_log[32];int ext_n,lift_n;
uint32_t RTOS_Get_RealTime_Us(void){return clock_us;}
float gyro_test,rot_test;volatile float servo_hold_yaw;PID_Struct base_speed_pid[4];
static uint8_t place_confirm_blocked;
void Action_Approach_Reset(void){}
void Action_PlaceAlign_Reset(void){}
uint8_t Action_PlaceAlign_Confirm(uint8_t skipped){return skipped || (!place_confirm_blocked && align_reached);}
void Action_GrabServo_Reset(void){}
volatile uint8_t servo_dbg_state;
void AgvObserve_Update(void){}
float Get_Gyro_Z(void){return gyro_test;}
uint8_t Action_Localization_Ready(void)
{
 return action_recovery.state==ACTION_LOC_NORMAL&&gps_action_rx_count&&(uint32_t)(clock_us-gps_action_rx_us)<=ACTION_LOC_TIMEOUT_US;
}
float Action_Localization_GetYaw(void){return Action_Localization_Ready() ? action_localization_pose.yaw : NAN;}
void BaseMove_P2P(float x,float y,float z){rot_test=z;if(x==0&&y==0)stops++;}
uint32_t __get_PRIMASK(void){return 0;}
void __disable_irq(void){}void __enable_irq(void){}void __DMB(void){}
void delay_ms(int x){(void)x;}
void RCS_USART_Config(void*a,void*b,uint16_t c,uint16_t d,void(*f)(void),uint32_t g,int h){(void)a;(void)b;(void)c;(void)d;(void)f;(void)g;(void)h;}
void RCS_USART_Send_Data(void*a,uint8_t*b,uint8_t n){(void)a;if(n==4){if(b[0]==0x43)tx43++;if(b[0]==0x39)tx39++;}}

int tx_enabled,wire_n,tx24,tx25,packet_n,packet_size;uint8_t packet[10],last24[6],wire[65536];
void USART_ITConfig(void*a,int b,int c){(void)a;if(b==USART_IT_TXE)tx_enabled=c;}
int USART_GetITStatus(void*a,int b){(void)a;return b==USART_IT_TXE && tx_enabled;}
void USART_SendData(void*a,uint16_t b){
 (void)a;if(wire_n<(int)sizeof(wire))wire[wire_n++]=(uint8_t)b;
 packet[packet_n++]=(uint8_t)b;
 if(packet_n==2)packet_size=packet[1]==0xff?4:10;
 if(packet_n==packet_size){
  if(packet_size==4){if(packet[0]==0x39)tx39++;if(packet[0]==0x43)tx43++;}
  else if(packet[1]==0x24){tx24++;memcpy(last24,packet+2,6);}
  else if(packet[1]==0x25)tx25++;
  packet_n=packet_size=0;
 }
}
int RCS_USART_Accept_Char(void*a){(void)a;return 0;}
void USART_ClearITPendingBit(void*a,int b){(void)a;(void)b;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*m){return m->Now_Angle;}
void Tray_Move_Abs(float a){tray_tar=a;}void Claw_Move_Abs(float a){claw_tar=a;}void Gimbal_Move_Abs(float a){gimbal_tar=a;}
void Ext_Move_Dist(float d){if(ext_n<32)ext_log[ext_n++]=d;ext_motor.Out_Angle+=d;}
void Lift_Move_Dist(float d){if(lift_n<32)lift_log[lift_n++]=d;lift_motor.Out_Angle+=d;}
uint8_t Action_Localization_Move(float x,float y,float s,float h){(void)x;(void)y;(void)s;last_move_yaw=h;move_calls++;return nav_reached;}
uint8_t Action_Localization_MoveTo(float x,float y,float h,float s,float r){(void)r;return Action_Localization_Move(x,y,s,h);}
void Action_Localization_ResetArrival(void){}

uint8_t Action_Localization_Turn(float h,float s){last_turn_yaw=h;(void)s;turn_calls++;return nav_reached&&turn_reached;}
uint8_t Action_Vision_Servo(void){align_calls++;return align_reached;}
uint8_t Vision_Ring_Align(void){align_calls++;return align_reached;}
uint8_t Action_Back_Align(void){align_calls++;return align_reached;}
uint8_t Action_Stack_Align(void){align_calls++;return align_reached;}
#include "vision_comm.c"
#include "vision_cmd.c"

#include "agv_navigation.h"
volatile Action_Pose qr_point = {0.0f, 0.0f, 0.0f};
volatile AgvNav_Setting qr_point_route = {NAV_XY, 0U};


volatile Action_Pose material_1 = {0.0f, 0.0f, 0.0f};
volatile AgvNav_Setting material_1_route = {NAV_YX, 0U};


volatile Action_Pose raw_exit_1 = {0.0f, 0.0f, 180.0f};
volatile AgvNav_Setting raw_exit_1_route = {NAV_YX, 0U};
volatile Action_Pose process_1 = {0.0f, 0.0f, 180.0f};
volatile AgvNav_Setting process_1_route = {NAV_YX, 0U};


volatile Action_Pose storage_1 = {0.0f, 0.0f, 90.0f};
volatile AgvNav_Setting storage_1_route = {NAV_YX, 0U};


volatile Action_Pose material_2 = {0.0f, 0.0f, 0.0f};
volatile AgvNav_Setting material_2_route = {NAV_XY, 0U};


volatile Action_Pose raw_exit_2 = {0.0f, 0.0f, 180.0f};
volatile AgvNav_Setting raw_exit_2_route = {NAV_YX, 0U};
volatile Action_Pose process_2 = {0.0f, 0.0f, 180.0f};
volatile AgvNav_Setting process_2_route = {NAV_YX, 0U};


volatile Action_Pose storage_2 = {0.0f, 0.0f, 90.0f};
volatile AgvNav_Setting storage_2_route = {NAV_YX, 0U};


volatile Action_Pose to_start = {0.0f, 0.0f, 0.0f};
volatile AgvNav_Setting to_start_route = {NAV_YX, 0U};


volatile Action_Pose start_point = {0.0f, 0.0f, 0.0f};
volatile AgvNav_Setting start_point_route = {NAV_XY, 0U};

const AgvNav_Point nav_points[AGV_NAV_POINT_COUNT] = {
    {&qr_point, &qr_point_route},
    {&material_1, &material_1_route},
    {&raw_exit_1, &raw_exit_1_route},
    {&process_1, &process_1_route},
    {&storage_1, &storage_1_route},
    {&material_2, &material_2_route},
    {&raw_exit_2, &raw_exit_2_route},
    {&process_2, &process_2_route},
    {&storage_2, &storage_2_route},
    {&to_start, &to_start_route},
    {&start_point, &start_point_route},
};



volatile AgvField_Rect field_outer = {0, 0, 0, 0, 0};
volatile AgvField_Rect field_blocks[4] = {
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0},
    {0, 0, 0, 0, 0}
};
volatile float field_body_length_mm = 300.0f;
volatile float field_body_width_mm = 300.0f;
volatile float field_margin_mm = 20.0f;
volatile float field_edge_margin_mm = 0.0f;
volatile float field_lookahead_s = 0.3f;
volatile uint8_t field_axes_confirmed = 1U;
volatile uint8_t field_guard_enabled = 1U;
volatile uint8_t field_local_debug;
static uint8_t map_ready=1;
volatile uint8_t field_fault,field_warn_only;
volatile uint8_t field_hit;
volatile uint8_t field_clear_fault;


volatile uint8_t nav_edit_point = 1U;
volatile uint8_t nav_edit_kind;
volatile uint8_t nav_edit_cmd;
volatile uint8_t nav_edit_order;
volatile uint8_t nav_edit_ready;
volatile float nav_edit_x;
volatile float nav_edit_y;
volatile float nav_edit_yaw;
volatile uint8_t nav_edit_result;
volatile uint32_t nav_edit_seq;
volatile uint8_t field_edit_index = 1U;
volatile uint8_t field_edit_cmd;
volatile uint8_t field_edit_ready;
volatile float field_edit_x_min, field_edit_x_max, field_edit_y_min, field_edit_y_max;
volatile uint8_t field_edit_result;
volatile uint32_t field_edit_seq;


volatile uint8_t nav_phase;
volatile uint8_t nav_axis;
volatile uint8_t nav_stage;
volatile uint8_t nav_fault;


Action_Pose AgvNav_Get_Target(uint8_t point){return *nav_points[point-1].target;}
uint8_t AgvField_Ready(void){return map_ready;}
int path_ok=1;
uint8_t AgvField_PathSafe(float a,float b,float c,float d,float e,float f){(void)a;(void)b;(void)c;(void)d;(void)e;(void)f;return path_ok;}
uint8_t AgvField_AllowBodyMotion(float a,float b,float c){(void)a;(void)b;(void)c;return 1;}
void AgvNav_Edit(uint8_t busy){(void)busy;}
void AgvNav_Reset(void){nav_fault=0;}
uint8_t AgvNav_Run(uint8_t i,float s,float r){(void)i;(void)s;(void)r;move_calls++;return nav_reached;}

#include "agv_actions.c"
#include "agv_mission.c"
@MANUAL_SOURCE@
static void pump_tx(void){int n=2000;while(tx_enabled && n--)Vision_Comm_IRQHandler();}
#define CHECK(x) do{pump_tx();checks++;if(!(x)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
static void follow(void){
 pump_tx();
 ext_motor.Now_Angle=ext_motor.Out_Angle;lift_motor.Now_Angle=lift_motor.Out_Angle;
 tray_servo.Servo_angle=tray_tar;claw_servo.Servo_angle=claw_tar;gimbal_servo.Servo_angle=gimbal_tar;
 clock_us+=5000U;gps_action_rx_count++;gps_action_rx_us=clock_us;
}
static void reset(void){
 mis_skip_vision=0;map_ready=1;field_fault=0;mis_debug_grabback=0;mis_debug_visual_start=0;mis_reset=1;AgvMission_Update();follow();mis_auto_nav=0;mis_debug_start=0;mis_debug_enter=0;
 dbg_skip_align=0;dbg_hold_case=0;nav_reached=align_reached=turn_reached=1;
 obj_cnt=ring_cnt=0;ext_n=lift_n=0;
}
static void cmd(uint8_t code,uint8_t arg){uint8_t d[6]={arg,0,0,0,0,0};AgvMission_OnCommand(code,d);}
static void frame(uint8_t code,uint8_t *p,int len,int bad){
 uint8_t sum=code;Vision_Comm_Receive_Byte(0x39);Vision_Comm_Receive_Byte(code);
 for(int i=0;i<len;i++){sum^=p[i];Vision_Comm_Receive_Byte(p[i]);}
 Vision_Comm_Receive_Byte(sum^(bad?1:0));Vision_Comm_Receive_Byte(0xff);
}
static void vision(uint8_t code,uint8_t id){uint8_t d[10]={12,0,206,255,id,0,0,0,0,0};frame(code,d,10,0);VisCmd_Update();}
static void run_action(uint8_t kind){
 int before43=tx43,before39=tx39;uint32_t done=act_done_count;
 uint32_t before_grab=screen_test_grab,before_place=screen_test_place;
 CHECK(AgvAction_Start(kind,2));CHECK(!AgvAction_Start(AGV_ACT_BACK,1));
 for(int i=0;i<1000&&act_kind;i++){
  obj_target_index=act_slot;obj_cnt++;ring_cnt++;obj_us=ring_us=clock_us;
  AgvAction_Update();pump_tx();follow();
 }
 CHECK(act_kind==0);CHECK(act_done_count==done+1);CHECK(tx43==before43+1);CHECK(tx39==before39);
 AgvAction_Update();pump_tx();CHECK(tx43==before43+1);
 CHECK(screen_test_grab==before_grab+(kind==AGV_ACT_GRAB));
 CHECK(screen_test_place==before_place+(kind==AGV_ACT_PLACE||kind==AGV_ACT_STACK));
}
int main(void){
 CHECK(mis_nav_speed>0.0f&&mis_nav_turn_speed>=0.0f); /* Tuning values are not a protocol contract. */

 /* Each of the 11 points needs its own click in skip-vision mode. */
 reset();mis_skip_vision=1;mis_debug_station=1;mis_debug_enter=1;AgvMission_Update();
 int manual39=tx39,manual43=tx43;
 const uint8_t running_points[]={1,2,3,4,5,6,7,8,9,10,11};
 const size_t point_count=sizeof(running_points)/sizeof(running_points[0]);
 for(size_t i=0;i<point_count;i++){
  CHECK(mis_nav_point==running_points[i]&&mis_phase==1&&!mis_nav_running);
  mis_next=1;AgvMission_Update();follow();
  CHECK(!act_kind&&tx39==manual39&&tx43==manual43&&!mis_auto_nav);
  if(i+1<point_count)CHECK(mis_nav_point==running_points[i+1]&&mis_phase==1&&mis_wait==2);
  else CHECK(mis_nav_point==11&&mis_phase==3&&mis_wait==7);
  int calls=move_calls;AgvMission_Update();CHECK(move_calls==calls); /* no automatic movement */
 }
 uint32_t rejected=mis_reject_count;cmd(0x21,2);CHECK(mis_reject_count==rejected+1&&!mis_pending_station);
 /* An explicitly selected independent action still works with navigation-vision skip enabled. */
 reset();mis_skip_vision=1;back_test=1;AgvMission_Update();vision(0x33,3);AgvMission_Update();
 CHECK(act_kind==AGV_ACT_BACK&&act_slot==3);AgvMission_Stop();
 /* Enabling skip while waiting for QR recovers directly to the first material point. */
 reset();mis_debug_station=1;mis_debug_enter=1;AgvMission_Update();mis_next=1;AgvMission_Update();CHECK(mis_phase==2);
 mis_skip_vision=1;AgvMission_Update();CHECK(mis_phase==1&&mis_nav_point==2&&!act_kind);
 reset();

 /* Relative test: latched target, ownership, stale GPS, timeout, cancel and H. */
 reset();field_guard_enabled=1;action_localization_pose=(Action_Pose){10,20,170};
 base_rel_dx=30;base_rel_dy=-10;base_rel_dyaw=20;base_rel_speed=50;base_rel_turn_speed=.4f;
 base_rel_timeout_s=20;base_rel_unmapped=0;nav_reached=0;base_rel_cmd=1;AgvMission_Update();
 CHECK(base_rel_active&&base_rel_state==1&&base_rel_target_x==40&&base_rel_target_y==10&&base_rel_target_yaw==-170);
 CHECK(AgvMission_OwnsActuators());int saved39=tx39,saved43=tx43;
 base_rel_dx=100;action_localization_pose.x=15;follow();AgvMission_Update();CHECK(base_rel_target_x==40);
 cmd(0x21,1);CHECK(!mis_pending_station);
 gps_action_rx_us=clock_us-501000;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==5);
 CHECK(tx39==saved39&&tx43==saved43);follow();
 reset();nav_reached=0;base_rel_cmd=1;AgvMission_Update();CHECK(base_rel_active);
 base_rel_cmd=2;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==3);
 reset();nav_reached=0;base_rel_timeout_s=1;base_rel_cmd=1;AgvMission_Update();clock_us+=1000000;gps_action_rx_us=clock_us;
 AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==8);
 reset();nav_reached=0;base_rel_timeout_s=20;base_rel_cmd=1;AgvMission_Update();AgvMission_Stop();CHECK(!base_rel_active&&base_rel_state==9&&!base_rel_cmd);
 reset();nav_reached=1;base_rel_cmd=1;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==2);
 reset();map_ready=0;base_rel_unmapped=0;base_rel_cmd=1;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==6);
 base_rel_unmapped=1;base_rel_dx=201;base_rel_cmd=1;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==6);
 base_rel_dx=30;nav_reached=0;base_rel_cmd=1;AgvMission_Update();CHECK(base_rel_active&&field_local_debug);
 base_rel_cmd=2;AgvMission_Update();CHECK(!base_rel_active&&!field_local_debug);
 reset();mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();base_rel_cmd=1;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==4);
 reset();base_rel_dx=NAN;base_rel_cmd=1;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==7);
 base_rel_dx=0;base_rel_unmapped=0;
 /* Relative motion also ignores absent geometry/old faults when disabled; stale GPS and H still stop it. */
 reset();field_guard_enabled=0;field_fault=3;map_ready=0;base_rel_dx=300;nav_reached=0;
 base_rel_cmd=1;AgvMission_Update();CHECK(base_rel_active&&base_rel_state==1);
 follow();AgvMission_Update();CHECK(base_rel_active&&!mis_stop);
 clock_us+=501000;AgvMission_Update();CHECK(!base_rel_active&&base_rel_state==5);
 reset();field_guard_enabled=1;base_rel_dx=0;
 RCS_PIN_USART manual_port={(void*)1,0,0,0};Vision_Comm_Init(manual_port);
 uint32_t piece_count=act_done_count;test_send_resp=1;Manual_Response_Update();CHECK(tx39==1&&test_send_resp==0);Manual_Response_Update();CHECK(tx39==1);
 test_send_resp=3;Manual_Response_Update();CHECK(tx43==1&&test_send_resp==0&&act_done_count==piece_count);Manual_Response_Update();CHECK(tx43==1);tx39=tx43=0;
 RCS_PIN_USART port={(void*)1,0,0,0};Vision_Comm_Init(port);reset();
 /* Both target commands are exactly14 wire bytes; byte13 cannot publish a frame. */
 for(int code=0x31;code<=0x33;code+=2){
  Vision_Comm_Init(port);reset();
  union {uint32_t u;float f;} y;y.u=0x3f80ff00U; /* finite float containing0xff */
  uint8_t wire[14]={0x39,(uint8_t)code,0x85,0xff,0xc8,0,3,0,0,0xff,0x80,0x3f,0,0xff};
  for(int i=1;i<12;i++) wire[12]^=wire[i];
  uint32_t valid=vision_comm_rx.valid_frame_count;
  for(int i=0;i<13;i++) Vision_Comm_Receive_Byte(wire[i]);
  CHECK(vision_comm_rx.valid_frame_count==valid);
  Vision_Comm_Receive_Byte(wire[13]);CHECK(vision_comm_rx.valid_frame_count==valid+1);
  CHECK(vision_comm_rx.payload_len==10);VisCmd_Update();
  if(code==0x31){CHECK(ring_id==3&&ring_off.x==-123&&ring_off.y==200&&ring_yaw==y.f);}
  else {CHECK(obj_target_index==3&&obj_cam.x==-123&&obj_cam.y==200&&obj_yaw==y.f);}
  /* A legacy13-byte frame (one-byte ID) is not accepted; the next14-byte frame recovers. */
  valid=vision_comm_rx.valid_frame_count;
  uint8_t old[9]={12,0,206,255,2,0,0,0,0};frame((uint8_t)code,old,9,0);
  CHECK(vision_comm_rx.valid_frame_count==valid);
  vision((uint8_t)code,2);CHECK(vision_comm_rx.valid_frame_count==valid+1);
 }
 Vision_Comm_Init(port);reset();
 /* Diagnostic trace copies complete frames independently, without consuming business frames. */
 VisionTrace_Enable(1);uint32_t trace_valid=vision_comm_rx.valid_frame_count;
 vision(0x31,2);VisionTrace_Frame trace;
 VisionTrace_Enable(1);CHECK(VisionTrace_Pop(&trace));CHECK(trace.code==0x31&&trace.length==10&&trace.payload[4]==2);
 CHECK(trace.time_us==clock_us&&vision_comm_rx.valid_frame_count==trace_valid+1);
 for(int i=0;i<80;i++)vision(0x33,3);
 CHECK(vision_trace_drops>0);VisionTrace_Enable(0);CHECK(!VisionTrace_Pop(&trace));
 Vision_Comm_Init(port);reset();
 /* Real wire parser: ten identical nav frames are one visit. */
 uint8_t d[6]={1,0,0,0,0,0};uint32_t accepts=mis_nav_accept_count,dups=mis_duplicate_count;
 for(int i=0;i<10;i++){frame(0x21,d,6,0);}VisCmd_Update();
 CHECK(mis_pending_station==1);CHECK(mis_nav_accept_count==accepts+1);CHECK(mis_duplicate_count==dups+9);
 int before=move_calls;AgvMission_Update();CHECK(mis_station==1&&mis_phase==1);CHECK(move_calls==before);
 /* Early upper visual data cannot start an action during manual navigation. */
 vision(0x33,2);AgvMission_Update();CHECK(act_kind==0&&move_calls==before);
 mis_next=1;AgvMission_Update();CHECK(mis_phase==2&&tx39==1);CHECK(move_calls==before+1);
 AgvMission_Update();CHECK(tx39==1);
 cmd(0x21,2);AgvMission_Update();CHECK(mis_station==2&&mis_nav_point==2);
 before=move_calls;AgvMission_Update();CHECK(move_calls==before);
 mis_next=1;AgvMission_Update();CHECK(mis_phase==2&&mis_allowed==AGV_ACT_GRAB);
 CHECK(act_kind==0);AgvMission_Update();CHECK(act_kind==0); /* cached frame discarded */
 vision(0x33,0);AgvMission_Update();CHECK(act_kind==0&&mis_wait==8);
 vision(0x33,2);CHECK(obj_target_index==2&&obj_cam.z==0&&obj_cam.y==-50);AgvMission_Update();CHECK(act_kind==AGV_ACT_GRAB&&act_slot==2);
 AgvMission_Stop();CHECK(act_kind==0&&mis_phase==4);
 reset();d[0]=4;accepts=mis_nav_accept_count;frame(0x21,d,6,0);VisCmd_Update();CHECK(mis_nav_accept_count==accepts&&mis_wait==11);
 /* Stale coordinate and bad checksum/ID/yaw do not become motion input. */
 uint32_t frames=vision_comm_rx.valid_frame_count;d[0]=1;frame(0x21,d,6,1);CHECK(vision_comm_rx.valid_frame_count==frames);
 uint32_t objects=obj_cnt;vision(0x33,4);CHECK(obj_cnt==objects);
 uint8_t nanframe[10]={0,0,0,0,1,0,0,0,192,127};frame(0x33,nanframe,10,0);VisCmd_Update();CHECK(obj_cnt==objects);
 reset();mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();vision(0x33,1);clock_us+=501000;AgvMission_Update();CHECK(act_kind==0&&mis_wait==5);
 /* Queue loss is explicit, never a corrupted partial frame. */
 reset();uint32_t drops=vision_rx_queue_drops;for(int i=0;i<40;i++)frame(0x42,d,6,0);CHECK(vision_rx_queue_drops>drops);VisCmd_Update();CHECK(cmd_busy==0);
 /* All four real switches preserve their distinct tuned motions. */
 reset();run_action(AGV_ACT_GRAB);CHECK(ext_n==1&&ext_log[0]==100);CHECK(lift_log[0]==-60);
 reset();run_action(AGV_ACT_PLACE);CHECK(ext_n==2&&ext_log[0]==10&&ext_log[1]==10);CHECK(lift_log[0]==-10&&lift_log[1]==-140);
 reset();run_action(AGV_ACT_STACK);CHECK(ext_n==2&&ext_log[0]==10&&ext_log[1]==10);CHECK(lift_log[1]==-74);
 reset();run_action(AGV_ACT_BACK);CHECK(ext_log[0]==97&&lift_log[0]==-140);
 /* Grab opens30 during approach, then releases80 and times from that command. */
 reset();dbg_skip_align=1;CHECK(AgvAction_Start(AGV_ACT_GRAB,1));follow();AgvAction_Update();pump_tx();
 CHECK(claw_tar==grab_claw_open&&grab_test==2);
 grab_test=11;claw_servo.Servo_angle=0;uint32_t release_us=clock_us;AgvAction_Update();pump_tx();
 CHECK(claw_tar==grab_claw_release&&grab_test==13&&g_claw_t0==release_us);
 clock_us+=50000;AgvAction_Update();pump_tx();CHECK(grab_test==13); /* Time alone cannot release the arm. */
 claw_servo.Servo_angle=grab_claw_release;AgvAction_Update();pump_tx();CHECK(grab_test==14);
 /* Non-grab fallback heading follows the actual starting orientation, including180deg. */
 reset();gyro_test=-15;action_localization_pose.yaw=180;
 CHECK(AgvAction_Start(AGV_ACT_PLACE,1));CHECK(servo_hold_yaw==180);
 AgvAction_Cancel();action_localization_pose.yaw=0;
 CHECK(AgvAction_Start(AGV_ACT_BACK,1));CHECK(servo_hold_yaw==0);gyro_test=0;
 /* Stale approach stops without invoking alignment; no idle stop overrides a live approach. */
 reset();CHECK(AgvAction_Start(AGV_ACT_BACK,1));follow();AgvAction_Update();pump_tx();follow();
 obj_cnt=1;obj_us=clock_us-501000U;before=align_calls;AgvAction_Update();pump_tx();CHECK(align_calls==before&&act_kind==AGV_ACT_BACK);
 obj_us=clock_us;align_reached=0;before=stops;int before_align=align_calls;AgvAction_Update();pump_tx();CHECK(align_calls==before_align+1);CHECK(stops==before);
 /* Pause via stop cannot be undone by the old FSM in later cycles. */
 AgvMission_Stop();before=align_calls;AgvMission_Update();CHECK(align_calls==before&&act_kind==0);

 /* Arrival gate remains closed without fresh positioning, then resumes the same point. */
 reset();cmd(0x21,1);AgvMission_Update();gps_action_rx_count=0;mis_next=1;before=move_calls;
 AgvMission_Update();CHECK(mis_wait==12&&move_calls==before&&mis_phase==1);
 follow();AgvMission_Update();CHECK(move_calls==before+1&&mis_phase==2);
 /* Explicit no-vision bench mode works for all four actions, preserving distances. */
 for(int kind=1;kind<=4;kind++){
  reset();dbg_skip_align=1;int n=tx43;CHECK(AgvAction_Start((uint8_t)kind,1));
  for(int i=0;i<1000&&act_kind;i++){AgvAction_Update();pump_tx();follow();}
  CHECK(act_kind==0&&tx43==n+1);
 }
 /* Early 43 timing is retained, but the actuator owner is held until retraction. */
 reset();CHECK(AgvAction_Start(AGV_ACT_PLACE,2));int n=tx43,early=0;
 for(int i=0;i<1000&&act_kind;i++){
  obj_target_index=act_slot;obj_cnt++;ring_cnt++;obj_us=ring_us=clock_us;
  AgvAction_Update();pump_tx();
  if(tx43>n&&!early){early=1;CHECK(act_kind==AGV_ACT_PLACE);CHECK(ext_motor.Now_Angle!=ext_motor.Out_Angle);}
  follow();
 }
 CHECK(early&&act_kind==0&&tx43==n+1);
 /* Early next-station request is latched, cannot skip an unfinished region. */
 reset();mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();
 cmd(0x21,4);CHECK(mis_pending_station==4);AgvMission_Update();CHECK(mis_station==3&&mis_pending_station==4);
 /* QR and following navigation survive the same task interval. */
 reset();const char *qr="452+321+254+312";uint8_t checksum=0x81^15;
 Vision_Comm_Receive_Byte(0x3a);Vision_Comm_Receive_Byte(0x81);Vision_Comm_Receive_Byte(15);
 for(int i=0;i<15;i++){Vision_Comm_Receive_Byte((uint8_t)qr[i]);checksum^=(uint8_t)qr[i];}
 Vision_Comm_Receive_Byte(checksum);Vision_Comm_Receive_Byte(0xff);
 d[0]=1;frame(0x21,d,6,0);VisCmd_Update();CHECK(mis_qr_valid==1&&qr_colors[0][0]==4&&qr_positions[1][2]==2);CHECK(mis_pending_station==1);

 /* Complete two-batch tested station order, all24 pieces and both visits' coordinates. */
 reset();int route_tx_start=tx39,pieces_tx_start=tx43,total_pieces=0;
 uint8_t zones[9]={0,1,2,3,4,2,3,4,0};
 cmd(0x21,1);
 for(int station=1;station<=8;station++){
  AgvMission_Update();CHECK(mis_station==station);
  int guard=0;
  if(station==8){
   CHECK(mis_nav_point==10&&tx39==route_tx_start+7);
   mis_auto_nav=1;AgvMission_Update();follow();
   CHECK(mis_nav_point==11&&mis_phase==1&&tx39==route_tx_start+7);
   AgvMission_Update();follow();
   CHECK(mis_phase==3&&tx39==route_tx_start+8);
  }
  while(mis_phase==1&&guard++<50){mis_next=1;AgvMission_Update();follow();}
  CHECK(guard<50);CHECK(mis_phase==(station==8?3:2));
  if(station==8) break;
  if(station==1){for(int j=0;j<10;j++)cmd(0x21,2);continue;}
  int count=(station==3||station==6)?6:3;
  for(int piece=0;piece<count;piece++){
   int old_tx=tx43;uint8_t slot_order[3]={3,1,2};uint8_t id=slot_order[piece%3];
   uint8_t code=mis_allowed==AGV_ACT_PLACE?0x31:0x33;
   guard=0;
   while(tx43==old_tx&&guard++<1000){vision(code,id);AgvMission_Update();follow();}
   CHECK(guard<1000&&tx43==old_tx+1);total_pieces++;
   if(piece==count-1){
    for(int j=0;j<10;j++)cmd(0x21,zones[station+1]);
    CHECK(mis_pending_station==station+1&&mis_station==station);
   }
   guard=0;
   while(act_kind!=0&&guard++<1000){vision(code,id);AgvMission_Update();follow();}
   CHECK(guard<1000);
   AgvMission_Update();follow();
   if(piece<count-1){
    CHECK(mis_station==station&&mis_count==piece+1);
    /* Late repeated coordinate for the consumed slot cannot start another action. */
    if(!((station==3||station==6)&&piece==2)){
     vision(code,id);AgvMission_Update();CHECK(act_kind==0&&mis_wait==9);
    }
   }
  }
 }
 CHECK(total_pieces==24&&tx43==pieces_tx_start+24);CHECK(tx39==route_tx_start+8);
 CHECK(mis_station==8&&mis_phase==3);
 /* Direct pick-slot identity, both valid and unspecified, no QR remapping. */
 CHECK(Place_Slot(1)==1&&Place_Slot(2)==2&&Place_Slot(3)==3);CHECK(Place_Slot(0)==0&&Place_Slot(4)==0);
 /* A slot locked at action start cannot be changed by a later visual frame. */
 reset();CHECK(AgvAction_Start(AGV_ACT_STACK,2));vision(0x33,3);follow();AgvAction_Update();pump_tx();CHECK(act_slot==2&&tray_tar==tray_id2_deg);
 AgvAction_Cancel();
 /* QR relative search, duration interpreted in deciseconds, only in QR station. */
 reset();mis_debug_station=1;mis_debug_enter=2;AgvMission_Update();
 uint8_t relative[6]={50,0,0,0,30,0};int search_ack=tx39;
 AgvMission_OnCommand(0x22,relative);CHECK(fabsf(rel_speed-50.0f/3.0f)<0.001f);
 AgvMission_Update();CHECK(tx39==search_ack+1&&rel_active==0);
 /* Grab uses dedicated PID only during approach, restores other profiles. */
 reset();base_speed_pid[0]=(PID_Struct){9,2,3,4,5,6,123};
 CHECK(AgvAction_Start(AGV_ACT_GRAB,1));grab_test=2;
 AgvAction_ApplyBasePid();CHECK(base_speed_pid[0].P==grab_sp_P&&base_speed_pid[0].Integral==0);
 grab_test=3;AgvAction_ApplyBasePid();CHECK(base_speed_pid[0].P==9&&base_speed_pid[0].Limit_Output==123);
 gyro_test=-20;action_localization_pose.yaw=5;obj_yaw=99;
 AgvAction_GrabHeading(0,0);float first_rot=rot_test;
 CHECK(first_rot<0&&!AgvAction_GrabYawReady());
 obj_yaw=-99;gyro_test=20;AgvAction_GrabHeading(0,0);CHECK(rot_test==first_rot);
 gps_action_rx_us=clock_us-501000U;AgvAction_GrabHeading(10,10);CHECK(rot_test==0&&!AgvAction_GrabYawReady());
 follow();action_localization_pose.yaw=0;AgvAction_GrabHeading(0,0);CHECK(rot_test==0&&AgvAction_GrabYawReady());gyro_test=0;
 AgvAction_Cancel();
 /* All four debug entries wait for fresh IDs and finish exactly three distinct slots. */
 for(int kind=AGV_ACT_PLACE;kind<=AGV_ACT_BACK;kind+=2){
  reset();base_speed_pid[0]=(PID_Struct){9,2,3,4,5,6,123};
  place_sp_P=11;back_sp_P=22;CHECK(AgvAction_Start(kind,1));
  if(kind==AGV_ACT_PLACE)p_st=1;else back_st=2;
  AgvAction_ApplyBasePid();CHECK(base_speed_pid[0].P==(kind==AGV_ACT_PLACE?11:22));
  CHECK(base_speed_pid[0].Limit_Output==123);
  if(kind==AGV_ACT_PLACE)p_st=2;else back_st=3;
  AgvAction_ApplyBasePid();CHECK(base_speed_pid[0].P==9&&base_speed_pid[0].I==2);
  AgvAction_Cancel();place_sp_P=back_sp_P=8.3f;
 }
 for(int kind=1;kind<=4;kind++){
  reset();map_ready=0;mis_debug_action=kind;dbg_skip_align=1;mis_debug_visual_start=1;AgvMission_Update();
  CHECK(field_local_debug==1);
  CHECK(act_kind==0&&mis_count==0&&mis_allowed==kind&&dbg_skip_align==0);
  uint8_t code=(kind==AGV_ACT_PLACE)?0x31:0x33;
  vision(code==0x31?0x33:0x31,1);AgvMission_Update();CHECK(act_kind==0);
  if(kind!=AGV_ACT_BACK){vision(code,0);AgvMission_Update();CHECK(act_kind==0&&mis_wait==8);}
  int batch43=tx43;uint32_t batch_done=act_done_count;
  uint8_t slots[3]={3,1,2};
  for(int piece=0;piece<3;piece++){
   uint8_t id=slots[piece];vision(code,id);AgvMission_Update();
   CHECK(act_kind==kind&&act_slot==id);
   for(int i=0;i<1000&&act_kind;i++){
    back_loop=1;p_loop=1; /* Obsolete inner-loop flags cannot bypass per-piece completion. */
    vision(code,id);AgvMission_Update();follow();
   }
   CHECK(act_kind==0);AgvMission_Update();
   CHECK(mis_count==piece+1&&mis_allowed==kind);
   CHECK(tx43==batch43+piece+1&&act_done_count==batch_done+piece+1);
   vision(code,id);AgvMission_Update();
   CHECK(act_kind==0&&mis_wait==(piece==2?7:9));
  }
  CHECK(mis_count==3);vision(code,1);AgvMission_Update();CHECK(act_kind==0&&mis_wait==7);
  accepts=mis_nav_accept_count;cmd(0x21,1);CHECK(mis_nav_accept_count==accepts&&mis_pending_station==0);
 }
 /* Legacy test buttons start the same visual three-piece batch, never a manual/default slot. */
 for(int kind=1;kind<=4;kind++){
  reset();mis_debug_slot=1;
  if(kind==1)grab3_test=1;else if(kind==2)place_test=1;else if(kind==3)stack_test=1;else back_test=1;
  AgvMission_Update();CHECK(mis_allowed==kind&&act_kind==0);
  vision(kind==2?0x31:0x33,3);AgvMission_Update();CHECK(act_kind==kind&&act_slot==3);
 }
 reset();mis_debug_action=AGV_ACT_BACK;mis_debug_start=1;AgvMission_Update();
 CHECK(mis_allowed==AGV_ACT_BACK&&act_kind==0);vision(0x33,2);AgvMission_Update();CHECK(act_slot==2);
 /* User explicitly disabled all field constraints: old map faults cannot block valid visual actions. */
 reset();mis_debug_action=AGV_ACT_BACK;mis_debug_visual_start=1;AgvMission_Update();
 field_guard_enabled=0;map_ready=0;field_fault=3;vision(0x33,2);AgvMission_Update();CHECK(act_kind==AGV_ACT_BACK&&act_slot==2);
 AgvMission_Stop();field_guard_enabled=1;
 reset();map_ready=0;CHECK(!AgvAction_Start(AGV_ACT_PLACE,1)); /* Normal entry still requires a map. */
 mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();
 vision(0x31,1);AgvMission_Update();CHECK(field_local_debug&&act_kind==AGV_ACT_PLACE);
 AgvMission_Stop();CHECK(field_local_debug==0);
 reset();mis_debug_station=3;mis_debug_enter=1;AgvMission_Update();CHECK(field_local_debug==0);
 /* Switching from a waiting back batch to a material station cancels the old selected action. */
 reset();mis_debug_action=AGV_ACT_BACK;mis_debug_visual_start=1;AgvMission_Update();
 mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();vision(0x33,2);AgvMission_Update();
 CHECK(mis_station==2&&act_kind==AGV_ACT_GRAB&&act_slot==2);
 /* Stop cancels a batch, and later frames cannot restart it. */
 reset();mis_debug_action=AGV_ACT_BACK;mis_debug_visual_start=1;AgvMission_Update();
 CHECK(act_kind==0);vision(0x33,3);AgvMission_Update();CHECK(act_kind==AGV_ACT_BACK&&act_slot==3);
 AgvMission_Stop();vision(0x33,1);AgvMission_Update();CHECK(act_kind==0&&mis_wait==10);
 /* A next-slot frame received after early43 survives the previous action's tail. */
 reset();mis_debug_action=AGV_ACT_PLACE;mis_debug_visual_start=1;AgvMission_Update();
 vision(0x31,1);AgvMission_Update();int tail43=tx43;
 for(int i=0;i<1000&&tx43==tail43;i++){
  vision(0x31,1);AgvMission_Update();if(tx43==tail43)follow();
 }
 CHECK(tx43==tail43+1&&act_kind==AGV_ACT_PLACE&&mis_count==0);
 vision(0x31,2); /* Exactly one packet; no resending after the tail. */
 for(int i=0;i<20&&act_kind;i++){AgvMission_Update();follow();}
 AgvMission_Update();CHECK(mis_count==1&&act_kind==AGV_ACT_PLACE&&act_slot==2);
 /* Finishing a piece then entering another station cannot count it into that station. */
 reset();mis_debug_action=AGV_ACT_GRAB;mis_debug_visual_start=1;AgvMission_Update();
 vision(0x33,1);AgvMission_Update();
 for(int i=0;i<1000&&act_kind;i++){vision(0x33,1);AgvMission_Update();follow();}
 mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();
 CHECK(mis_station==3&&mis_count==0&&mis_allowed==AGV_ACT_PLACE);
 /* Explicit coarse grab-back debug does not require dummy place actions. */
 reset();mis_debug_station=3;mis_debug_grabback=1;mis_debug_enter=2;AgvMission_Update();
 CHECK(mis_count==3&&mis_allowed==AGV_ACT_BACK);
 reset();
 /* Next-slot preposition no longer holds the completed place; other mechanisms must settle first. */
 reset();dbg_skip_align=1;CHECK(AgvAction_Start(AGV_ACT_PLACE,1));int previous=tx43;
 for(int i=0;i<1000&&tx43==previous;i++){AgvAction_Update();pump_tx();if(tx43==previous)follow();}
 CHECK(tx43==previous+1&&act_kind==AGV_ACT_PLACE);
 for(int i=0;i<10;i++){
  ext_motor.Now_Angle=ext_motor.Out_Angle;lift_motor.Now_Angle=lift_motor.Out_Angle;
  claw_servo.Servo_angle=claw_tar;gimbal_servo.Servo_angle=gimbal_tar;clock_us+=5000;
  AgvAction_Update();pump_tx();
 }
 CHECK(act_kind==0&&tx43==previous+1);
 CHECK(fabsf(tray_servo.Servo_angle-tray_tar)>.15f);
 CHECK(AgvAction_Start(AGV_ACT_PLACE,3));CHECK(p_st==1&&act_wait==0);
 AgvAction_Cancel();tray_servo.Servo_angle=tray_tar;
 /* Actual debug handover: active place -> reset -> back request -> ID0 frame. */
 reset();place_test=1;AgvMission_Update();vision(0x31,3);AgvMission_Update();
 CHECK(act_kind==AGV_ACT_PLACE);
 mis_reset=1;AgvMission_Update();CHECK(mis_reset==0&&mis_stop==0&&act_kind==0);
 back_test=1;AgvMission_Update();CHECK(mis_allowed==AGV_ACT_BACK&&act_kind==0);
 vision(0x33,0);AgvMission_Update();CHECK(act_kind==AGV_ACT_BACK&&act_slot==1);
 follow();AgvMission_Update();CHECK(back_st==2&&act_wait==0);
 /* Grab-back ID0 uses each free tray slot once; raw visual ID stays0. */
 reset();back_test=1;AgvMission_Update();
 CHECK(mis_allowed==AGV_ACT_BACK&&act_kind==0&&mis_wait==4);
 vision(0x33,0);clock_us+=501000;AgvMission_Update();
 CHECK(act_kind==0&&mis_wait==5); /* ID0 does not bypass freshness. */
 int zero43=tx43;
 for(int piece=0;piece<3;piece++){
  vision(0x33,0);AgvMission_Update();
  CHECK(act_kind==AGV_ACT_BACK&&act_slot==piece+1&&obj_target_index==0&&mis_rx_slot==0);
  /* No new target frame is allowed to change this piece's selected slot. */
  uint8_t locked_slot=act_slot;
  for(int i=0;i<1000&&act_kind;i++){
   vision(0x33,0);AgvMission_Update();CHECK(act_slot==locked_slot);follow();
  }
  CHECK(act_kind==0);AgvMission_Update();
  CHECK(mis_count==piece+1&&tx43==zero43+piece+1);
  /* Frames cached in the previous tail cannot immediately start another piece. */
  CHECK(act_kind==0&&mis_wait==(piece==2?7:4));
 }
 vision(0x33,0);AgvMission_Update();CHECK(act_kind==0&&mis_count==3&&mis_wait==7);
 /* Mixed explicit/unspecified IDs skip occupied slots; stop/reset still work. */
 reset();back_test=1;AgvMission_Update();vision(0x33,3);AgvMission_Update();
 for(int i=0;i<1000&&act_kind;i++){vision(0x33,3);AgvMission_Update();follow();}
 AgvMission_Update();CHECK(mis_count==1&&act_kind==0);
 vision(0x33,0);AgvMission_Update();CHECK(act_kind==AGV_ACT_BACK&&act_slot==1);
 AgvMission_Stop();vision(0x33,0);AgvMission_Update();CHECK(act_kind==0&&mis_wait==10);
 mis_reset=1;AgvMission_Update();back_test=1;AgvMission_Update();
 vision(0x33,0);AgvMission_Update();CHECK(act_kind==AGV_ACT_BACK&&act_slot==1);
 /* New raw-material MOVE_REL searches are exclusive, bounded and acknowledge only arrival. */
 reset();mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();
 action_localization_pose=(Action_Pose){10,20,15};nav_reached=0;
 uint8_t search[6]={50,0,0,0,30,0};int search39=tx39;
 frame(0x22,search,6,0);VisCmd_Update();
 CHECK(rel_active&&mis_search_state==1&&rel_x==60&&rel_y==20&&rel_yaw==15);
 uint32_t rejected_search=mis_reject_count;
 frame(0x22,search,6,0);VisCmd_Update();CHECK(mis_reject_count==rejected_search+1);
 vision(0x33,2);AgvMission_Update();CHECK(act_kind==0&&mis_wait==14&&tx39==search39);
 nav_reached=1;AgvMission_Update();CHECK(!rel_active&&mis_search_state==2&&tx39==search39+1);
 AgvMission_Update();CHECK(act_kind==0&&mis_wait==4); /* No cached mid-search frame. */
 vision(0x33,2);AgvMission_Update();CHECK(act_kind==AGV_ACT_GRAB&&act_slot==2);
 rejected_search=mis_reject_count;cmd(0x22,50);CHECK(mis_reject_count==rejected_search+1&&!rel_active);
 /* A changed slot or ID0 must stop the existing grab, without changing the selected tray. */
 follow();align_reached=0;AgvMission_Update();CHECK(grab_test==2);
 vision(0x33,3);int search_align=align_calls;AgvMission_Update();
 CHECK(align_calls==search_align&&act_slot==2&&grab_test==2&&servo_dbg_state==4);
 vision(0x33,0);AgvMission_Update();CHECK(align_calls==search_align&&act_slot==2);
 vision(0x33,2);AgvMission_Update();CHECK(align_calls==search_align+1);
 /* Timeout/position loss stop without producing a success39. */
 reset();mis_debug_station=5;mis_debug_enter=2;AgvMission_Update();nav_reached=0;
 frame(0x22,search,6,0);VisCmd_Update();CHECK(rel_active);
 search39=tx39;clock_us+=4000000U;gps_action_rx_us=clock_us;
 AgvMission_Update();CHECK(!rel_active&&mis_search_state==3&&tx39==search39);
 frame(0x22,search,6,0);VisCmd_Update();CHECK(rel_active);
 clock_us+=501000U;AgvMission_Update();CHECK(!rel_active&&mis_search_state==5&&tx39==search39);
 /* Standalone grab batches also support searching, despite the navigation skip flag. */
 reset();mis_skip_vision=1;grab3_test=1;AgvMission_Update();follow();
 frame(0x22,search,6,0);VisCmd_Update();CHECK(rel_active&&mis_search_state==1);
 AgvMission_Stop();CHECK(!rel_active&&mis_search_state==0);AgvMission_Update();CHECK(tx39==search39);
 reset();mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();follow();
 search[0]=101;frame(0x22,search,6,0);VisCmd_Update();CHECK(!rel_active&&mis_search_state==4);
 search[0]=0;frame(0x22,search,6,0);VisCmd_Update();CHECK(!rel_active&&mis_search_state==4);
 search[0]=50;clock_us+=501000U;frame(0x22,search,6,0);VisCmd_Update();
 CHECK(!rel_active&&mis_search_state==5);
 follow();mis_count=3;frame(0x22,search,6,0);VisCmd_Update();CHECK(!rel_active);
 reset();mis_skip_vision=1;mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();
 frame(0x22,search,6,0);VisCmd_Update();CHECK(!rel_active); /* Manual navigation stays isolated. */

 /* New ordinary frames remain atomic alongside old responses, including FF payloads. */
 Vision_Comm_Init(port);wire_n=0;packet_n=packet_size=0;
 uint8_t hb[6]={1,1,0xff,0xff,0xff,0xff};
 Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);
 CHECK(Vision_Comm_Send_Command(0x25,hb));Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);pump_tx();
 CHECK(wire_n==18 && wire[0]==0x43 && wire[4]==0x39 && wire[5]==0x25 && wire[14]==0x39);
 uint8_t sum=0;for(int i=5;i<12;i++)sum^=wire[i];CHECK(sum==wire[12]&&wire[13]==0xff);
 Vision_Comm_Init(port);int accepted_frames=0;
 while(Vision_Comm_Send_Command(0x25,hb))accepted_frames++;
 uint32_t full_drops=vision_tx_queue_drops;int old_complete=tx43;
 for(int i=0;i<50;i++)Vision_Comm_Send_Response(VISION_COMM_RESPONSE_CRANE_DONE);
 CHECK(accepted_frames>=32 && full_drops==1 && vision_tx_queue_drops==full_drops && tx43==old_complete+50);

 /* READY requires actual full-flow mode; no default startup/mode change. */
 reset();mis_auto_nav=0;CHECK(AgvMission_HeartbeatState()==MCU_INIT);
 mis_auto_nav=1;CHECK(AgvMission_HeartbeatState()==MCU_READY);mis_skip_vision=1;CHECK(AgvMission_HeartbeatState()==MCU_INIT);
 mis_skip_vision=0;mis_phase=2;CHECK(AgvMission_HeartbeatState()==MCU_BUSY);
 field_fault=3;field_warn_only=1;CHECK(AgvMission_HeartbeatState()==MCU_BUSY);field_fault=0;
 clock_us+=501000;CHECK(AgvMission_HeartbeatState()==MCU_FAULT);follow();reset();

 /* Out-of-zone rejects still echo the requested zone, so NX can consume the reason. */
 reset();uint8_t wrong_zone_req[6]={0,0,50,0,30,200};
 frame(0x23,wrong_zone_req,6,0);VisCmd_Update();pump_tx();
 CHECK(last24[0]==200&&last24[1]==4&&last24[2]==1&&last24[3]==3&&!Ring_Shift_Active());
 wrong_zone_req[0]=50;wrong_zone_req[2]=0;wrong_zone_req[5]=199;
 frame(0x23,wrong_zone_req,6,0);VisCmd_Update();pump_tx();
 CHECK(last24[0]==199&&last24[1]==4&&last24[2]==1&&last24[3]==4&&!Ring_Shift_Active());
 /* Full ring transfer: goal locks once; repeated requests cannot accumulate displacement. */
 Vision_Comm_Init(port);reset();path_ok=1;mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();follow();
 action_localization_pose=(Action_Pose){-1900,1200,180};
 uint8_t shift[6]={0,0,0xd4,0xfe,30,101};
 int old39=tx39,old43=tx43;uint8_t oldcount=mis_count;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_state==1&&ring_shift_id==101);
 AgvMission_Update();CHECK(ring_shift_state==2&&ring_shift_target_y==900&&ring_shift_target_x==-1900);
 action_localization_pose.y=1150;frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_target_y==900);
 uint8_t conflict[6];memcpy(conflict,shift,6);conflict[2]++;
 frame(0x23,conflict,6,0);VisCmd_Update();CHECK(last24[1]==4&&last24[2]==7&&ring_shift_state==2);
 vision(0x31,2);AgvMission_Update();CHECK(!act_kind&&mis_count==oldcount);
 action_localization_pose.y=900;
 for(int i=0;i<31;i++){clock_us+=5000;AgvMission_Update();}
 CHECK(ring_shift_state==2); /* Reusing one localization sample must not confirm arrival. */
 for(int i=0;i<21;i++){follow();AgvMission_Update();}
 CHECK(ring_shift_state==3&&!act_kind&&mis_count==oldcount&&tx39==old39&&tx43==old43);
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(last24[1]==3&&ring_shift_target_y==900);
 AgvMission_Update();CHECK(!act_kind); /* Frame received while moving was discarded. */
 vision(0x31,2);AgvMission_Update();CHECK(act_kind==AGV_ACT_PLACE&&act_slot==2);

 /* Early 43 tail queues the shift and still finishes normal actuator/accounting work. */
 reset();mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();follow();
 CHECK(AgvAction_Start(AGV_ACT_PLACE,1));act_wait=0;p_st=11;s_announced=1;action_is_mission=1;
 ext_motor.Out_Angle=100;ext_motor.Now_Angle=0;shift[5]=102;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_state==1);
 AgvMission_Update();CHECK(ring_shift_state==1&&act_kind==AGV_ACT_PLACE&&mis_wait==17);
 follow();AgvMission_Update();follow();AgvMission_Update();
 CHECK(ring_shift_state==2&&mis_count==1); /* Count belongs to original placement only. */
 AgvMission_Stop();CHECK(ring_shift_state==6&&ring_shift_reason==9);
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(last24[1]==6);

 /* Wrong station/axis, zero ID, invalid checksum, map failure, timeout, stale GPS. */
 reset();mis_debug_station=2;mis_debug_enter=2;AgvMission_Update();shift[5]=103;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(last24[1]==4&&last24[2]==1);
 reset();mis_debug_station=4;mis_debug_enter=2;AgvMission_Update();shift[5]=104;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(last24[1]==4&&last24[2]==3);
 shift[0]=50;shift[2]=shift[3]=0;shift[5]=0;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(last24[1]==4&&last24[2]==3);
 shift[5]=105;uint8_t priorid=ring_shift_id;frame(0x23,shift,6,1);VisCmd_Update();CHECK(ring_shift_id==priorid);
 frame(0x23,shift,6,0);VisCmd_Update();field_guard_enabled=1;field_warn_only=0;path_ok=0;AgvMission_Update();CHECK(ring_shift_state==5&&ring_shift_reason==5);
 path_ok=1;vision(0x31,1);AgvMission_Update();CHECK(!act_kind&&mis_wait==19);
 reset();mis_debug_station=4;mis_debug_enter=2;AgvMission_Update();follow();shift[5]=106;
 frame(0x23,shift,6,0);VisCmd_Update();AgvMission_Update();CHECK(ring_shift_state==2);
 clock_us+=shift_limit_us;gps_action_rx_us=clock_us;AgvMission_Update();CHECK(ring_shift_state==5&&ring_shift_reason==6);
 reset();mis_debug_station=4;mis_debug_enter=2;AgvMission_Update();follow();shift[5]=107;
 frame(0x23,shift,6,0);VisCmd_Update();AgvMission_Update();clock_us+=501000;AgvMission_Update();
 CHECK(ring_shift_state==5&&ring_shift_reason==4);

 /* Last terminal is still idempotent while another request is active. */
 reset();mis_debug_station=4;mis_debug_enter=2;AgvMission_Update();follow();shift[5]=108;
 frame(0x23,shift,6,0);VisCmd_Update();AgvMission_Update();CHECK(ring_shift_state==2);
 int c24=tx24;uint8_t previous_shift[6];memcpy(previous_shift,shift,6);previous_shift[5]=107;
 frame(0x23,previous_shift,6,0);VisCmd_Update();CHECK(last24[1]==5&&last24[2]==4&&ring_shift_id==108&&tx24==c24+1);
 uint8_t other[6];memcpy(other,shift,6);other[5]=109;
 frame(0x23,other,6,0);VisCmd_Update();CHECK(last24[1]==4&&last24[2]==2&&ring_shift_id==108);
 mis_reset=1;AgvMission_Update();CHECK(ring_shift_state==6&&!Ring_Shift_Active()&&!shift_failed);

 /* Save the shift throughout the action and start it after the original Case11 tail. */
 reset();mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();follow();
 CHECK(AgvAction_Start(AGV_ACT_PLACE,1));shift[0]=0;shift[2]=50;shift[5]=110;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(last24[1]==1&&ring_shift_state==1);
 act_wait=0;p_st=11;s_announced=1;action_is_mission=1;ext_motor.Out_Angle=0;ext_motor.Now_Angle=100;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_state==1);
 clock_us+=ring_shift_queue_ms*1000;gps_action_rx_us=clock_us;AgvMission_Update();
 CHECK(ring_shift_state==1&&!shift_failed&&act_kind==AGV_ACT_PLACE);
 follow();AgvMission_Update();CHECK(!act_kind);AgvMission_Update();CHECK(ring_shift_state==2);
 CHECK(AgvMission_HeartbeatState()==MCU_BUSY);

 /* Case3 revalidation runs before any lift/ext/claw/gimbal command. */
 reset();act_kind=AGV_ACT_PLACE;p_st=3;place_confirm_blocked=1;
 lift_motor.Out_Angle=123;ext_motor.Out_Angle=456;claw_tar=11;gimbal_tar=22;
 AgvAction_Place();CHECK(p_st==1&&lift_motor.Out_Angle==123&&ext_motor.Out_Angle==456&&claw_tar==11&&gimbal_tar==22);
 place_confirm_blocked=0;dbg_skip_align=1;p_st=3;AgvAction_Place();
 CHECK(p_st==4&&claw_tar==80&&gimbal_tar==place_pick_gim);
 printf("PASS: %d controller/action/wire checks\n",checks);return 0;
}
''')
test_source=(T/'test.c').read_text(encoding='utf-8').replace('@MANUAL_SOURCE@',manual_source)
(T/'test.c').write_text(test_source,encoding='utf-8')
exe=T/'test.exe'
result=subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra',str(T/'test.c'),'-lm','-o',str(exe)],capture_output=True,text=True,encoding='utf-8',errors='replace')
print(result.stdout,result.stderr)
if result.returncode: raise SystemExit(result.returncode)
result=subprocess.run([str(exe)],capture_output=True,text=True)
print(result.stdout,result.stderr)
(T/'results.txt').write_text(result.stdout+result.stderr,encoding='utf-8')
raise SystemExit(result.returncode)
