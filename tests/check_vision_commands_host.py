"""New wire commands and four action regressions; independent of site-specific legacy routes."""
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
# Compile the actual panel and screen startup dispatchers, not a second implementation.
upctrl=(D/'USER/UpctrlTask.c').read_text(encoding='utf-8')
def source_function(name):
    start=upctrl.index('static void '+name+'(void)')
    pos=upctrl.index('{',start)+1;depth=1
    while depth:
        depth+=(upctrl[pos]=='{')-(upctrl[pos]=='}');pos+=1
    return upctrl[start:pos]
manual_source=upctrl[upctrl.index('volatile uint8_t test_send_resp;'):upctrl.index('static void Manual_Response_Update(void)')]
manual_source += 'volatile uint32_t mcu_boot_id=1;uint8_t McuHeartbeat_SendNow(uint8_t state){(void)state;return 1;}\n'
manual_source += source_function('Manual_Response_Update')
manual_source += "\ntypedef struct {uint8_t type,id;} Screen_Event;\n#define SCREEN_EVENT_BUTTON 1\n#define SCREEN_BTN_START 1\nstatic uint8_t screen_button_pending;\nuint8_t Screen_PopEvent(Screen_Event *e){if(!screen_button_pending)return 0;e->type=1;e->id=screen_button_pending;screen_button_pending=0;return 1;}\n"
manual_source += '\nstatic uint8_t screen_handled_id,screen_handled_result;static unsigned screen_handled_count;void Screen_Trace_Handled(uint8_t id,uint8_t result){screen_handled_id=id;screen_handled_result=result;screen_handled_count++;}\n'
manual_source += source_function('Screen_HandleButtons')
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
static void place_release_ready(void){
 gimbal_tar=gimbal_servo.Servo_angle=place_place_gim;
 claw_tar=claw_servo.Servo_angle=place_claw_release;
}
static void run_action(uint8_t kind){
 int before43=tx43,before39=tx39;uint32_t done=act_done_count;
 uint32_t before_grab=screen_test_grab,before_place=screen_test_place;
 CHECK(AgvAction_Start(kind,2));CHECK(!AgvAction_Start(AGV_ACT_BACK,1));
 /* Cover three gimbal dwells with the panel setting up to 2000 ms. */
 for(int i=0;i<1500&&act_kind;i++){
  obj_target_index=act_slot;obj_cnt++;ring_cnt++;obj_us=ring_us=clock_us;
  AgvAction_Update();pump_tx();follow();
 }
 CHECK(act_kind==0);CHECK(act_done_count==done+1);CHECK(tx43==before43+1);CHECK(tx39==before39);
 AgvAction_Update();pump_tx();CHECK(tx43==before43+1);
 CHECK(screen_test_grab==before_grab+(kind==AGV_ACT_GRAB));
 CHECK(screen_test_place==before_place+(kind==AGV_ACT_PLACE||kind==AGV_ACT_STACK));
}
int main(void){
 RCS_PIN_USART port={(void*)1,0,0,0};Vision_Comm_Init(port);reset();
 for(uint8_t kind=1;kind<=4;kind++){reset();run_action(kind);}

 /* Gimbal stays at boot zero until an accepted QR station entry. */
 reset();gimbal_tar=0;gimbal_servo.Servo_angle=0;
 CHECK(AgvMission_StartVisionFlow());CHECK(gimbal_tar==0);
 cmd(0x21,4);AgvMission_Update();CHECK(gimbal_tar==0&&!mis_station);
 AgvMission_Stop();cmd(0x21,1);AgvMission_Update();CHECK(gimbal_tar==0&&!mis_station);
 reset();gimbal_tar=0;gimbal_servo.Servo_angle=0;nav_reached=0;
 CHECK(AgvMission_StartVisionFlow());cmd(0x21,1);AgvMission_Update();
 CHECK(mis_station==1&&mis_phase==1&&gimbal_tar==170&&gimbal_servo.Servo_angle==0);
 gimbal_tar=123;cmd(0x21,1);AgvMission_Update();CHECK(gimbal_tar==123); /* duplicate is not a new entry */
 reset();gimbal_tar=0;Begin_Station(1,1);CHECK(gimbal_tar==170); /* QR station debug uses same entry */
 reset();gimbal_tar=0;Begin_Station(3,1);CHECK(gimbal_tar==0); /* other stations keep their own action targets */

 /* 45 prepares the complete flow before NX can send its first 21; no panel pre-arm. */
 reset();mis_skip_vision=1;mis_auto_nav=0;dbg_skip_align=1;dbg_hold_case=9;
 float held_lift=lift_motor.Out_Angle,held_ext=ext_motor.Out_Angle;
 uint32_t before45=manual_tx45_count;int before_wire=wire_n;
 test_send_resp=4;Manual_Response_Update();pump_tx();
 CHECK(manual_send_state==1&&manual_tx45_count==before45+1&&wire_n==before_wire+4);
 CHECK(!mis_skip_vision&&mis_auto_nav&&mis_phase==0&&mis_wait==1&&!mis_station&&next_station==1);
 CHECK(!dbg_skip_align&&!dbg_hold_case&&lift_motor.Out_Angle==held_lift&&ext_motor.Out_Angle==held_ext);
 nav_reached=0;cmd(0x21,1);AgvMission_Update();
 CHECK(mis_station==1&&mis_phase==1&&mis_nav_running);
 before45=manual_tx45_count;uint32_t progress_stop=agv_stop_cnt;
 test_send_resp=4;Manual_Response_Update();pump_tx();
 CHECK(manual_send_state==6&&manual_tx45_count==before45&&agv_stop_cnt==progress_stop&&mis_station==1&&mis_nav_running);
 /* Waiting at a normal station also must not silently reset the complete flow. */
 mis_nav_running=0;mis_phase=2;mis_station=3;mis_count=2;mis_allowed=AGV_ACT_PLACE;
 CHECK(!AgvMission_StartVisionFlow()&&mis_count==2&&mis_station==3);
 /* H stays latched; operator reset remains explicit. */
 reset();AgvMission_Stop();before45=manual_tx45_count;
 test_send_resp=4;Manual_Response_Update();CHECK(mis_stop&&mis_phase==4&&manual_send_state==6&&manual_tx45_count==before45);
 mis_reset=1;AgvMission_Update();test_send_resp=4;Manual_Response_Update();CHECK(!mis_stop&&manual_send_state==1&&!mis_skip_vision&&mis_auto_nav);
 /* Starting without GPS still arms reception; navigation waits instead of moving. */
 reset();gps_action_rx_count=0;CHECK(AgvMission_StartVisionFlow());cmd(0x21,1);AgvMission_Update();
 CHECK(mis_station==1&&mis_wait==12&&mis_phase==1);follow();
 /* Completed/idle independent debug can return to full flow without pre-arming. */
 reset();Begin_Debug_Batch(AGV_ACT_BACK);CHECK(AgvMission_StartVisionFlow());
 CHECK(!debug_batch&&!mis_allowed&&!mis_station&&mis_auto_nav&&!mis_skip_vision);
 /* Physical UART4 button uses the same production handler and does not count as panel TX. */
 reset();mis_skip_vision=1;mis_auto_nav=0;before45=manual_tx45_count;before_wire=wire_n;
 screen_button_pending=SCREEN_BTN_START;Screen_HandleButtons();pump_tx();
 CHECK(!mis_skip_vision&&mis_auto_nav&&mis_phase==0&&wire_n==before_wire+4&&manual_tx45_count==before45);
 CHECK(screen_handled_id==1&&screen_handled_result==1);
 CHECK(wire[before_wire]==0x45&&wire[before_wire+1]==0xff&&wire[before_wire+2]==0xff&&wire[before_wire+3]==0x45);
 nav_reached=0;cmd(0x21,1);AgvMission_Update();progress_stop=agv_stop_cnt;before_wire=wire_n;
 screen_button_pending=SCREEN_BTN_START;Screen_HandleButtons();pump_tx();
 CHECK(wire_n==before_wire&&agv_stop_cnt==progress_stop&&mis_station==1);
 CHECK(screen_handled_id==1&&screen_handled_result==2);
 before_wire=wire_n;screen_button_pending=9;Screen_HandleButtons();pump_tx();
 CHECK(screen_handled_id==9&&screen_handled_result==4&&wire_n==before_wire);
 /* A real full vision TX FIFO reports notification failure instead of success. */
 reset();Vision_Comm_Init(port);
 for(int i=0;i<96;i++)Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
 screen_button_pending=1;Screen_HandleButtons();
 CHECK(screen_handled_result==3&&!mis_skip_vision&&mis_auto_nav);
 Vision_Comm_Init(port);
 unsigned handled_before=screen_handled_count;reset();test_send_resp=4;Manual_Response_Update();
 CHECK(screen_handled_count==handled_before); /* PC45 is not a UART4 RX record. */
 reset();follow();
 int manual_before=tx43;test_send_resp=3;Manual_Response_Update();CHECK(tx43==manual_before+1&&!test_send_resp);
 Vision_Comm_Init(port);wire_n=0;
 Vision_Comm_Send_Response(VISION_COMM_RESPONSE_SCREEN_START);pump_tx();
 CHECK(wire_n==4 && wire[0]==0x45 && wire[1]==0xff && wire[2]==0xff && wire[3]==0x45);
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
 uint32_t accepts_before=mis_nav_accept_count;cmd(0x21,4);CHECK(mis_nav_accept_count==accepts_before&&!mis_pending_station);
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
 CHECK(AgvAction_Start(AGV_ACT_PLACE,1));act_wait=0;p_st=10;action_is_mission=1;place_release_ready();
 claw_servo.Servo_angle=claw_tar;ext_motor.Out_Angle=ext_motor.Now_Angle=100;
 lift_motor.Out_Angle=lift_motor.Now_Angle=100;
 int release43=tx43;AgvAction_Update();pump_tx();
 CHECK(tx43==release43+1&&p_st==11&&AgvAction_TailPending()&&!AgvAction_Settled());
 shift[5]=102;int before_tail_moves=move_calls;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_state==1);
 AgvMission_Update();CHECK(ring_shift_state==1&&act_kind==AGV_ACT_PLACE&&mis_wait==17);
 CHECK(move_calls==before_tail_moves&&tx43==release43+1); /* No navigation during the real announced tail. */
 for(int i=0;i<6&&ring_shift_state!=2;i++){follow();AgvMission_Update();}
 CHECK(ring_shift_state==2&&mis_count==1&&tx43==release43+1); /* No duplicate 43; count belongs to original placement only. */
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
 frame(0x23,shift,6,0);VisCmd_Update();path_ok=0;field_warn_only=0;AgvMission_Update();CHECK(ring_shift_state==5&&ring_shift_reason==5);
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

 /* A busy arm now saves one shift; neither the body nor tail has a queue timeout. */
 reset();mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();follow();
 CHECK(AgvAction_Start(AGV_ACT_PLACE,1));shift[0]=0;shift[2]=50;shift[5]=110;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_state==1&&last24[1]==1);
 act_wait=0;p_st=11;place_release_ready();s_announced=1;action_is_mission=1;ext_motor.Out_Angle=0;ext_motor.Now_Angle=100;
 frame(0x23,shift,6,0);VisCmd_Update();CHECK(ring_shift_state==1);
 clock_us+=ring_shift_queue_ms*1000;gps_action_rx_us=clock_us;AgvMission_Update();
 CHECK(ring_shift_state==1&&!shift_failed&&act_kind==AGV_ACT_PLACE);
 follow();AgvMission_Update();CHECK(!act_kind);AgvMission_Update();CHECK(ring_shift_state==2);
 CHECK(AgvMission_HeartbeatState()==MCU_BUSY);


 /* Localization pause belongs to the same route. Fresh UART alone may not resume
    or emit 0x39; wait for the pose check, and H still cancels the original point. */
 reset();nav_reached=0;CHECK(AgvMission_StartVisionFlow());cmd(0x21,1);AgvMission_Update();
 CHECK(mis_nav_running&&mis_nav_point==1&&mis_phase==1);
 int prev_move=move_calls,prev_stop=stops;uint32_t prev_39=mis_tx39_count;
 nav_axis=1;nav_phase=2;nav_stage=1;
 clock_us+=ACTION_LOC_TIMEOUT_US+1U;AgvMission_Update();
 CHECK(mis_wait==12&&stops>prev_stop&&move_calls==prev_move&&AgvMission_HeartbeatState()==MCU_BUSY);
 action_recovery.state=ACTION_LOC_WAIT_RX;AgvMission_Update();
 CHECK(action_recovery.point==1&&action_recovery.nav_axis==1&&action_recovery.nav_phase==2&&action_recovery.nav_stage==1);
 action_recovery.state=ACTION_LOC_VERIFY;follow();AgvMission_Update();
 CHECK(mis_wait==12&&move_calls==prev_move&&mis_tx39_count==prev_39);
 action_recovery.state=ACTION_LOC_NORMAL;AgvMission_Update();
 CHECK(mis_wait==3&&move_calls==prev_move+1&&mis_nav_running&&mis_nav_point==1&&mis_tx39_count==prev_39);
 action_recovery.state=ACTION_LOC_HOLD;AgvMission_Update();CHECK(mis_wait==12);
 AgvMission_Stop();action_recovery.state=ACTION_LOC_NORMAL;AgvMission_Update();
 CHECK(mis_stop&&!mis_nav_running&&mis_tx39_count==prev_39&&AgvMission_HeartbeatState()==MCU_FAULT);
 reset();nav_reached=0;CHECK(AgvMission_StartVisionFlow());cmd(0x21,1);AgvMission_Update();prev_39=mis_tx39_count;
 action_recovery.state=ACTION_LOC_WAIT_RX;AgvMission_Update();CHECK(mis_wait==12);
 action_recovery.state=ACTION_LOC_NORMAL;nav_reached=1;follow();AgvMission_Update();
 CHECK(mis_tx39_count==prev_39+1&&!mis_nav_running&&mis_phase==2);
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
