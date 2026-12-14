"""实际CAN2反馈解析、节点绑定、底盘空闲刷新；不连接硬件。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
motor = (ROOT / 'RCSLIB/RCS_MOTOR.c').read_text(encoding='utf-8')
control = (ROOT / 'RCSLIB/RCS_Motor_Upctrl.c').read_text(encoding='gb18030')
base = (ROOT / 'RCSLIB/RCS_BaseMove.c').read_text(encoding='utf-8')


def function(source, name):
    pattern = r'^(?:(?:static|inline)\s+)*(?:void|float|int16_t)\s+' + name + r'\([^;]*?\)\s*\{'
    match = re.search(pattern, source, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]


HEAD = r'''
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#define CAN_GROUP_1 0
#define CAN_GROUP_2 1
#include "motor_bus.h"
#define CTRL_LIST_MAX_LEN 30
#define TELEPORT_RMESC 0
#define CTRL_TYPE_CUR 0
#define ESC_C610 0
#define C610_MAX_CURRENT 10000
#define CAN_Id_Standard 0
#define CAN_RTR_Data 0
#define ENCODER2ANGLE (360.0f/8192.0f)
#define MAX_RMESC_ON_CAN 13
#define pi 3.14159265358979323846f
#define BASE_LENGTH 210.0f
#define BASE_WIDTH 260.0f
#define MM_S2R_MIN (60.f/(2.f*30.0f*pi*.70710678f))
#define SLOWDOWN_RATE_2006 36.f
#define MAX_2006_SPEED 20000.f
#define BASEMOVE_SLEW_RATE 60.f
typedef struct {float P,I,D;} PID_Struct;
typedef struct {
 uint8_t CAN_ID,Teleport_Type,Ctrl_Type,ESC_Type,Use_Mech_PID;
 int16_t Out_Spd,Now_Speed,Current;float Max_Current;
 PID_Struct *Motor_Speed_PID;
 int16_t (*Get_Node_Speed)(uint8_t);float (*Get_Node_Angle)(uint8_t);
} Motor_Ctrl_Node;
typedef struct {Motor_Ctrl_Node*Node_Ctrl[30];uint8_t List_Len;} Motor_Ctrl_List;
typedef struct {uint32_t StdId;uint8_t IDE,RTR,DLC,Data[8];} RCS_CAN2B_DATA_FM_RX;
Motor_Ctrl_List CtrlList[2];
volatile uint32_t rm2_rx_us[9],rm2_rx_count[9];
volatile int16_t rm2_feedback_current[9];volatile uint8_t rm2_feedback_aux[9];
static float g_encoder_start_angle2[13];
static uint16_t g_encoder_oringin_angle2[13],g_encoder_last_angle2[13];
static int16_t g_encoder_cycles2[13],g_encoder_oringin_speed2[13];
volatile float g_encoder_float_angle2[13];volatile int32_t g_encoder_int_angle2[13];
volatile int16_t g_encoder_speed2[13];
uint32_t RTOS_Get_RealTime_Us(void){return 10000;}
static float g_encoder_start_angle[13];
static uint16_t g_encoder_oringin_angle[13],g_encoder_last_angle[13];
static int16_t g_encoder_cycles[13],g_encoder_oringin_speed[13];
volatile float g_encoder_float_angle[13];volatile int32_t g_encoder_int_angle[13];
volatile int16_t g_encoder_speed[13];
volatile uint32_t rm1_rx_us[9],rm1_rx_count[9];
volatile int16_t rm1_feedback_current[9];volatile uint8_t rm1_feedback_aux[9];
volatile float base_body_vx,base_body_vy,base_body_w;
static float wheel_dir[4],wheel_distance,wheel_w_dir[4],last_wheel_speed[4];
static uint8_t base_commanded,field_limit;
PID_Struct base_speed_pid[4];Motor_Ctrl_Node base_move_node[4];
static int frames;static uint8_t last_group,last_first;
void BaseMove_P2P(float,float,float);
static void Wheel_Init(void);
PID_Struct PID_Get_RM2006_Speed_Pid(void){return (PID_Struct){1};}
void MotorNode_Add_SpeedPid(Motor_Ctrl_Node*n,PID_Struct*p){n->Motor_Speed_PID=p;}
uint8_t AgvField_FilterBodyMotion(float*x,float*y,float*z){(void)x;(void)y;(void)z;return 1;}
void MotorNode_Update_Spd(int16_t speed,Motor_Ctrl_Node*n){
 n->Out_Spd=speed;n->Now_Speed=n->Get_Node_Speed(n->CAN_ID);n->Current=speed-n->Now_Speed;
}
void MotorList_Excute_RM_Group(uint8_t group,uint8_t first){frames++;last_group=group;last_first=first;}
'''

MAIN = r'''
int main(void){
 M_BaseMove_Init();assert(CtrlList[MOTOR_BUS_GROUP].List_Len==4&&CtrlList[1-MOTOR_BUS_GROUP].List_Len==0);
 for(int i=0;i<4;i++){
  const uint8_t ids[4]={1,2,3,4};assert(base_move_node[i].CAN_ID==ids[i]);
  assert(base_move_node[i].Get_Node_Speed==(MOTOR_CAN_BUS==1?Get_Motor_Speed:Get_Motor_Speed2));
  assert(base_move_node[i].Get_Node_Angle==(MOTOR_CAN_BUS==1?Get_Motor_Float_Angle:Get_Motor_Float_Angle2));
 }
 for(int id=1;id<=7;id++){
  RCS_CAN2B_DATA_FM_RX frame={.StdId=0x200+id,.DLC=8,.Data={3,232,0,120,0xfe,0xbf,77,0}};
  if(MOTOR_CAN_BUS==1)RM_Motor_Data_Filter1(frame);else RM_Motor_Data_Filter2(frame);
  assert(motor_rx_count[id]==1&&motor_rx_us[id]==10000&&motor_feedback_current[id]==-321);
  assert(motor_feedback_aux[id]==77&&(MOTOR_CAN_BUS==1?Get_Motor_Speed(id):Get_Motor_Speed2(id))==120);
 }
 BaseMove_BeginCycle();BaseMove_KeepIdle();assert(frames==1&&last_group==MOTOR_BUS_GROUP&&last_first==1);
 for(int i=0;i<4;i++)assert(base_move_node[i].Out_Spd==0&&base_move_node[i].Current==-120);
 BaseMove_BeginCycle();BaseMove_P2P(100,0,0);int count=frames;
 assert(base_move_node[0].Out_Spd!=0);BaseMove_KeepIdle();assert(frames==count);
 BaseMove_BeginCycle();BaseMove_KeepIdle();assert(frames==count+1);
 for(int i=0;i<4;i++)assert(base_move_node[i].Out_Spd==0);
 puts("PASS actual selected CAN1/CAN2: ID1..7 feedback/current, CAN2 node getter binding, idle zero-speed refresh, owner command not overwritten");
}
'''

parts = [function(motor, n) for n in ('RM_Motor_Data_Filter1','Get_Motor_Speed','Get_Motor_Float_Angle','RM_Motor_Data_Filter2', 'Get_Motor_Speed2', 'Get_Motor_Float_Angle2')]
parts += [function(control, n) for n in ('MotorNode_Init_C610', 'MotorNode_Add')]
parts += [function(base, n) for n in ('BaseMove_BeginCycle', 'BaseMove_KeepIdle', 'M_BaseMove_Init', 'BaseMove_Output', 'BaseMove_P2P', 'BaseMove_BackRight', 'Wheel_Init')]
with tempfile.TemporaryDirectory(prefix='agv_can2_base_') as directory:
    path = Path(directory)
    (path / 'motor_bus.h').write_bytes((ROOT/'USER/motor_bus.h').read_bytes())
    (path / 'test.c').write_text(HEAD + '\n'.join(parts) + MAIN, encoding='utf-8')
    for bus in (1, 2):
        subprocess.run(['gcc', '-DMOTOR_CAN_BUS='+str(bus), '-std=c11', '-Wall', '-Werror', str(path / 'test.c'), '-lm', '-o', str(path / 'test.exe')], check=True)
        subprocess.run([str(path / 'test.exe')], check=True)
