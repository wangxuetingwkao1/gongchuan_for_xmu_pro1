"""Exercise actual USART2 provider selection and G431 byte parser in host C."""
from pathlib import Path
import tempfile,subprocess,shutil
ROOT=Path(__file__).resolve().parents[2]
HEAD=r'''
#ifndef LOC_HOST_H
#define LOC_HOST_H
#include <stdint.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "loc_source.h"
#define DEG2RAD .01745329252f
#define RAD2DEG 57.29577951f
#define ACTION_PRI 1
#define G431_GPS_BAUD 115200
#define USART_SR_RXNE 1
#define USART_SR_ORE 2
#define USART_SR_FE 4
#define USART_SR_NE 8
#define USART_SR_PE 16
typedef struct {uint32_t SR,DR;} USART_TypeDef;
typedef struct {USART_TypeDef*USARTx;int GPIOx,GPIO_Pin_Tx,GPIO_Pin_Rx;} RCS_PIN_USART;
typedef int Uart_Cmd;
typedef struct {float x,y,yaw;} Action_Pose;
extern RCS_PIN_USART USART2_MAP;
extern Action_Pose action_localization_pose;
extern volatile uint8_t route_busy;
extern volatile uint8_t mis_nav_running,mis_stop,act_kind,base_rel_active,ring_shift_state;
extern volatile uint32_t gps_action_rx_count,gps_action_rx_us;
uint8_t EyeStation_Owns(void);uint32_t RTOS_Get_RealTime_Us(void);
void Action_Localization_ClearAlignment(void);
void GPS_Action_Init(RCS_PIN_USART);
void G431GPS_Init(RCS_PIN_USART,uint8_t);
void RCS_USART_Config(USART_TypeDef*,int,int,int,void(*)(void),uint32_t,uint8_t);
void RCS_USART_Send_Char(USART_TypeDef*,uint8_t);
void BaseMove_P2P(float,float,float);
float G431GPS_Get_X(void);float G431GPS_Get_Y(void);float G431GPS_Get_Z(void);
extern volatile uint32_t g431_rx_count,g431_rx_us;
extern volatile uint8_t g431_status;
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __enable_irq(void){}
#endif
'''
MAIN=r'''
#include "host.h"
#include <assert.h>
#include <stdio.h>
#include "G431_GPS.c"
#include "loc_source.c"
static USART_TypeDef uart;
RCS_PIN_USART USART2_MAP={&uart,1,5,6};
Action_Pose action_localization_pose,raw;
volatile uint8_t mis_nav_running,mis_stop,act_kind,base_rel_active,ring_shift_state;
volatile uint32_t gps_action_rx_count,gps_action_rx_us;
volatile uint8_t route_busy;
static uint32_t now=1000;static uint8_t owns,source_hold;static int action_inits,g431_inits;
uint32_t RTOS_Get_RealTime_Us(void){return now;}
uint8_t EyeStation_Owns(void){return owns;}
void BaseMove_P2P(float a,float b,float c){(void)a;(void)b;(void)c;}
void Action_Localization_ClearAlignment(void){}
void Action_Source_Update(uint8_t running){(void)running;if(!source_hold)action_localization_pose=raw;}
uint8_t Action_Source_Ready(void){return gps_action_rx_count&&(uint32_t)(now-gps_action_rx_us)<=500000;}
void GPS_Action_Init(RCS_PIN_USART map){assert(map.USARTx==&uart);action_inits++;gps_action_rx_count=0;}
void RCS_USART_Config(USART_TypeDef*u,int gpio,int tx,int rx,void(*f)(void),uint32_t baud,uint8_t pri){(void)gpio;(void)f;(void)pri;assert(u==&uart&&tx==5&&rx==6&&baud==115200);g431_inits++;}
void RCS_USART_Send_Char(USART_TypeDef*u,uint8_t b){(void)u;(void)b;}
static void action(float a,float b,float c){raw=(Action_Pose){a,b,c};gps_action_rx_count++;gps_action_rx_us=now;Loc_Update();}
static void packet(uint8_t seq,float a,float b,float c,uint8_t status,uint8_t corrupt){
 uint8_t d[17]={0xef,seq};memcpy(d+2,&a,4);memcpy(d+6,&b,4);memcpy(d+10,&c,4);d[14]=status;
 for(int i=1;i<15;i++)d[15]^=d[i];d[15]^=corrupt;d[16]=0xff;
 for(int i=0;i<17;i++)Byte(d[i]);
}
int main(void){
 Loc_Init();assert(action_inits==1&&g431_inits==0&&!Loc_Ready());
 action(0,0,0);assert(field_rot_deg==45&&fabsf(loc_yaw)<.001);
 action(100,200,10);assert(!Loc_Ready()&&fabsf(loc_yaw-10)<.001);
 assert(fabsf(loc_x-(100-200)*cosf(45*DEG2RAD))<.001);
 assert(fabsf(loc_y-(100+200)*cosf(45*DEG2RAD))<.001);
 Loc_Zero(1);Loc_Update();assert(Loc_Ready()&&fabsf(Loc_Get().x)<.001);
 now+=5000;action(110,220,20);assert(fabsf(Loc_Get().yaw-10)<.001);
 float expected=cosf(35*DEG2RAD)*10-sinf(35*DEG2RAD)*20;assert(fabsf(Loc_Get().x-expected)<.001);
 expected=sinf(35*DEG2RAD)*10+cosf(35*DEG2RAD)*20;assert(fabsf(Loc_Get().y-expected)<.001);
 // Backend hold/recovery must not re-rotate already transformed XY on each update.
 Loc_Pose held=Loc_Get();source_hold=1;
 for(int i=0;i<20;i++){Loc_Update();assert(fabsf(loc_x-held.x)<.001&&fabsf(loc_y-held.y)<.001&&fabsf(loc_yaw-held.yaw)<.001);}
 source_hold=0;
 owns=1;assert(!Loc_Select(1)&&g431_inits==0);owns=0;
 g431_rx_format=1;assert(Loc_Select(1)&&g431_inits==1&&action_inits==1&&!loc_zeroed);
 packet(254,0,0,0,8,0);Loc_Update();assert(fabsf(loc_yaw)<.001);
 packet(255,12,34,45,8,0);Loc_Update();Loc_Zero(1);Loc_Update();assert(Loc_Ready());
 uint32_t count=g431_rx_count;packet(255,99,99,99,8,0);assert(g431_rx_count==count);
 now+=5000;packet(0,22,34,45,8,0);Loc_Update();assert(g431_rx_count==count+1);assert(fabsf(loc_yaw)<.001&&fabsf(loc_x-10)<.001&&fabsf(loc_y)<.001);
 packet(1,999,999,999,8,1);assert(g431_rx_count==count+1&&g431_bad_frames==1);
 packet(1,NAN,0,0,8,0);assert(g431_rx_count==count+1);
 packet(1,23,34,45,1,0);Loc_Update();assert(!Loc_Ready());
 now+=600000;Loc_Update();assert(!Loc_Ready());
 // Switching resets alignment and clears any stale pose readiness.
 g431_rx_format=0;assert(Loc_Select(1)&&!loc_zeroed);float f[3]={9,-10,1.57079632679f};uint8_t d[14]={0xef};
 for(int j=0;j<3;j++){uint8_t b[4];memcpy(b,&f[j],4);for(int i=0;i<4;i++)d[1+j*4+i]=b[3-i];}
 for(int i=0;i<13;i++)d[13]+=d[i];for(int i=0;i<14;i++)Byte(d[i]);
 assert(g431_rx_count==1&&fabsf(G431GPS_Get_Z()-90)<.01);
 puts("PASS: exclusive USART2 initialization, XY-only 45deg rotation, zero yaw, held pose without repeated rotation, busy switching, G431 endian/checksum/sequence/status/freshness");
}
'''
with tempfile.TemporaryDirectory(prefix='eye_loc_test_') as directory:
 t=Path(directory)
 for name,base in [('loc_source.c','USER'),('loc_source.h','USER'),('G431_GPS.c','RCSLIB')]:shutil.copy2(ROOT/base/name,t/name)
 (t/'host.h').write_text(HEAD,'utf-8')
 for name in ['action_localization.h','G431_GPS.h','GPS_Action.h','agv_mission.h','agv_actions.h','eye_station.h','rcs.h','route_exec.h']:(t/name).write_text('#include "host.h"\n','utf-8')
 (t/'test.c').write_text(MAIN,'utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-misleading-indentation','-I',str(t),str(t/'test.c'),'-lm','-o',str(t/'test.exe')],check=True)
 subprocess.run([str(t/'test.exe')],check=True)
