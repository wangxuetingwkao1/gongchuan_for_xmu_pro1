"""Run the production debug sender with a stalled UART and a paced simulated UART."""
from pathlib import Path
import shutil,subprocess,tempfile,re,json
D=Path(__file__).resolve().parents[1]
T=Path(tempfile.mkdtemp(prefix='agv-bt04-host-'))
for n in ['dbg_link.h','dbg_tx.h','agv_navigation.h','action_localization.h','agv_observe.h','vision_comm.h','screen_hmi.h']:
    shutil.copy2(D/'USER'/n,T/n)
(T/'RCS_Pin_Mapping.h').write_text('''#pragma once
typedef struct {volatile unsigned SR,DR,CR1;} USART_TypeDef;
typedef struct {USART_TypeDef *USARTx;void *GPIOx;unsigned GPIO_Pin_Tx,GPIO_Pin_Rx;} RCS_PIN_USART;
''')
source=(D/'USER/dbg_link.c').read_text(encoding='utf-8')
body=source.split('/* ============================ 串口/命令 ============================ */')[1]
stubs=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "dbg_link.h"
#include "agv_navigation.h"
#include "agv_observe.h"
#include "vision_comm.h"
#include "screen_hmi.h"
#include "action_localization.h"
volatile uint32_t place_arrival_drops;
static unsigned place_fixture_pending;static PlaceArrival_Record place_fixture;
uint8_t PlaceArrival_Pop(PlaceArrival_Record *r){if(!place_fixture_pending)return 0;*r=place_fixture;place_fixture_pending=0;return 1;}
static Screen_Trace_Record screen_fixture;
static Screen_Trace_Stats screen_fixture_stats;
static unsigned screen_fixture_pending;
void Screen_Trace_Service(uint32_t now){(void)now;}
uint8_t Screen_Trace_Pop(Screen_Trace_Record *r){if(!screen_fixture_pending)return 0;*r=screen_fixture;screen_fixture_pending=0;return 1;}
void Screen_Trace_GetStats(Screen_Trace_Stats *s){*s=screen_fixture_stats;}
#define USART_IT_TXE 1
#define USART_SR_TXE 128U
#define USART_CR1_TXEIE 128U
#define USART_SR_RXNE 32U
#define USART_SR_ORE 8U
#define USART_SR_FE 2U
#define USART_SR_NE 4U
#define USART_SR_PE 1U
#define ENABLE 1
#define DISABLE 0
#define CAN_GROUP_1 0
#define MOTOR_BUS_GROUP CAN_GROUP_1
/* Current eye-hand board. Calibration is idle in the UART transport fixture. */
#define MECH_CAL_FIELDS 18U
static float ext_dir=1, lift_dir=1, arm_yaw_dir=1, ext_k=1, lift_k=1;
static uint8_t mech_cal_state,mech_cal_axis,mech_cal_stream,mech_cal_mode;
static uint32_t mech_cal_trial,mech_cal_settle_ms;
static uint8_t MechCal_Enable(uint8_t e){return 1;}
static uint8_t MechCal_Zero(uint8_t a){return 1;}
static uint8_t MechCal_RecordWork(void){return 1;}
static uint8_t MechCal_Request(uint8_t a,uint8_t rel,float v){return 1;}
static uint8_t MechCal_RequestSpeed(uint8_t a,float v,uint32_t t){return 1;}
static uint8_t MechCal_RequestSpeedMask(uint8_t mask,float v,uint32_t t){return 1;}
static void MechCal_Keepalive(void){}
static void MechCal_Snapshot(float *p){memset(p,0,MECH_CAL_FIELDS*sizeof(*p));}
static uint32_t clock_us=1000000U,irq_mask;
static uint8_t wire[2000000];static unsigned wire_size;
uint32_t RTOS_Get_RealTime_Us(void){return clock_us;}
uint32_t __get_PRIMASK(void){return irq_mask;}void __disable_irq(void){irq_mask=1;}void __enable_irq(void){irq_mask=0;}
void __DMB(void){}
void USART_ITConfig(USART_TypeDef *u,int i,int on){(void)i;if(on)u->CR1|=128;else u->CR1&=~128U;}
void USART_SendData(USART_TypeDef*u,unsigned d){u->DR=d;wire[wire_size++]=(uint8_t)d;}
void RCS_USART_Config(USART_TypeDef*u,void*g,unsigned a,unsigned b,void(*irq)(void),unsigned baud,unsigned pri)
{(void)u;(void)g;(void)a;(void)b;(void)irq;(void)baud;(void)pri;}
#include "dbg_tx.h"
typedef struct {float Out_Angle,Now_Angle,Out_Current;int16_t Now_Speed,Out_Spd;} Motor;
typedef struct {float Integral,Last_Error,Last_Diff;} PID;
typedef struct {float Servo_angle;} Servo;
Motor ext_motor,lift_motor,base_move_node[4];PID ext_ang_pid,ext_spd_pid,lift_ang_pid,lift_spd_pid;
Servo gimbal_servo,tray_servo,claw_servo;
float gimbal_tar,tray_tar,claw_tar,dbg_ff_vel[2],dbg_ext_deg,dbg_lift_deg,dbg_gim_deg,dbg_tray_deg,dbg_claw_deg;
float dbg_ext_dist,dbg_lift_dist,dbg_ramp_ms;volatile float servo_target_x,servo_target_y;
volatile float vis_manual_x,vis_manual_y,vis_manual_z;volatile uint8_t vis_manual_en;
uint8_t dbg_ext_cmd,dbg_lift_cmd,dbg_gim_cmd,dbg_tray_cmd,dbg_claw_cmd,dbg_ext_dist_cmd,dbg_lift_dist_cmd;
volatile uint8_t dbg_step_on,dbg_step_phase;uint8_t mis_stop,s_step_prev;volatile uint16_t dbg_step_period_ms=1000;
float s_step_base_x,s_step_base_y;volatile float dbg_step_amp;
float s_ext_spd,s_lift_spd,s_ext_cur,s_lift_cur,s_ext_can_cur,s_lift_can_cur,s_wh_t[4],s_wh_a[4];
float s_sys_yaw,s_sys_yawspd,s_gps_x,s_gps_y,s_gps_z;uint32_t s_sys_tick;volatile uint32_t dbg_step_cnt;
float RMESC_Current[1][8];unsigned holds,busy=1,control_ticks,observe_index,event_index;
void AgvMission_Stop(void){holds++;}void Mech_Dbg_Cancel(void){}
int AgvMission_OwnsActuators(void){return busy;}
float MotorNode_Get_Angle(Motor*m){return m->Now_Angle;}
void BaseMove_P2P(float a,float b,float c){(void)a;(void)b;(void)c;}
void Gimbal_Move_Abs(float a){gimbal_tar=a;}void Claw_Move_Abs(float a){claw_tar=a;}void Tray_Move_Rel(float a){tray_tar+=a;}
uint8_t Action_Vision_Servo(void){return 0;}
float Get_Gyro_Z(void){return 0;}float Get_Gyro_Z_AngleSpeed(void){return 0;}
float Get_GPS_X(void){return 0;}float Get_GPS_Y(void){return 0;}float Get_GPS_Z(void){return 0;}
volatile uint32_t observe_queue_drops,vision_trace_drops,vision_rx_queue_drops;
void AgvObserve_Enable(uint8_t a){(void)a;}void VisionTrace_Enable(uint8_t a){(void)a;}
uint8_t AgvObserve_Pop(AgvObserve_State *s){if(!observe_index)return 0;memset(s,0,sizeof(*s));s->seq=observe_index--;s->kind=2;s->step=4;return 1;}
uint8_t VisionTrace_Pop(VisionTrace_Frame*f){if(!event_index)return 0;memset(f,0,sizeof(*f));f->seq=event_index--;f->code=0x33;return 1;}
void Vision_Comm_Send_Response(Vision_Comm_Response a){(void)a;}
static float writable=5;
static const DbgItem g_dbg_tab[]={{.id=7,.name="test",.type=DBG_T_F32,.ptr=&writable,.unit="mm",.min=.1f,.max=3.402823466e38f,.rw=1,.scope='S',.desc="test max"},
                                {.id=8,.name="next",.type=DBG_T_F32,.ptr=&writable,.unit="",.min=0,.max=100,.rw=1,.scope='S',.desc="next"}};
#define DBG_TAB_LEN 2U
static Action_Pose poses[AGV_NAV_POINT_COUNT];static AgvNav_Setting settings[AGV_NAV_POINT_COUNT];
const AgvNav_Point nav_points[AGV_NAV_POINT_COUNT]={@POINTS@};
Action_Pose AgvNav_Get_Target(uint8_t point){return poses[point-1];}
volatile AgvField_Rect field_outer,field_blocks[4];
volatile float field_body_length_mm=300,field_body_width_mm=300,field_margin_mm,field_edge_margin_mm,field_lookahead_s=.3f,field_edge_tolerance_mm=5;
volatile uint8_t field_reverse_x,field_reverse_y,field_axes_confirmed=1,field_guard_enabled=1,field_fault,field_hit,nav_fault,field_warn_only=1,nav_start_area=1;
'''.replace('@POINTS@',','.join('{&poses[%d],&settings[%d]}'%(i,i) for i in range(11)))
main=r'''
#define CHECK(c) do{if(!(c)){fprintf(stderr,"FAIL line%d %s\n",__LINE__,#c);exit(1);}}while(0)
static int has(const char *s){unsigned n=(unsigned)strlen(s);for(unsigned i=0;i+n<=wire_size;i++)if(!memcmp(wire+i,s,n))return 1;return 0;}
static USART_TypeDef uart;
static void init(void){memset(&uart,0,sizeof(uart));uart.SR=USART_SR_TXE;wire_size=0;clock_us=1000000U;DbgLink_Init((RCS_PIN_USART){&uart,0,0,0});}
static void drain(void){unsigned guard=0;while(uart.CR1&USART_CR1_TXEIE){Irq();CHECK(++guard<400);}}
static void tick(int forward){clock_us+=5000;control_ticks++;DbgLink_Update();if(forward)drain();}
static void command(const char*s){for(;*s;s++)Rx_Byte((uint8_t)*s);Rx_Byte('\n');}
int main(void){
 /* Real passive sender emits exact UART4 wire lines without P/Q or diagnostic enable. */
 init();
 screen_fixture=(Screen_Trace_Record){.seq=42,.time_us=1000000,.kind=1,.length=3,.data={0xa5,1,0x5a}};
 screen_fixture_stats=(Screen_Trace_Stats){.rx_bytes=3,.frames=1,.last_id=1,.last_result=1};
 screen_fixture_pending=1;
 for(int i=0;i<150;i++)tick(1);
 CHECK(has("US4 42 1000000 1 0 0 3 A5015A 3 0 0 \n"));
 CHECK(has("US4S 1 ")&&!s_screen_dirty&&!screen_fixture_pending);
 /* A stalled debug UART retains the popped screen record for a later successful enqueue. */
 init();uint8_t filled[768];memset(filled,'X',sizeof(filled));
 while(DbgTx_CanPush(DBG_TX_LIVE))CHECK(DbgTx_Push(DBG_TX_LIVE,filled,sizeof(filled)));
 screen_fixture.seq=43;screen_fixture_pending=1;
 ScreenTrace_Send(clock_us);CHECK(s_screen_dirty&&!screen_fixture_pending);
 for(int i=0;i<500;i++)tick(1);
 CHECK(!s_screen_dirty&&has("US4 43 1000000 1 0 0 3 A5015A 3 0 0 \n"));
 /* Exact Case3 release snapshots bypass visual-event coalescing and survive debug backpressure. */
 init();place_fixture=(PlaceArrival_Record){.seq=9,.time_us=123,.frame_seq=22,.frame_us=120,.slot=2,.stable=3,.required=3,.use_yaw=1,.raw_x=1,.raw_y=2,.distance=2.236f,.xy_limit=3,.yaw_limit=.3f};place_fixture_pending=1;
 for(int i=0;i<100;i++)tick(1);
 CHECK(has("PA 9 123 22 120 2 3 3 0 1 ")&&!s_place_dirty&&!place_fixture_pending);
 init();while(DbgTx_CanPush(DBG_TX_LIVE))CHECK(DbgTx_Push(DBG_TX_LIVE,filled,sizeof(filled)));
 place_fixture.seq=10;place_fixture_pending=1;PlaceArrival_Send();CHECK(s_place_dirty&&!place_fixture_pending);
 for(int i=0;i<500;i++)tick(1);
 CHECK(!s_place_dirty&&has("PA 10 123 22 120 2 3 3 0 1 "));

 /* Oversized/unknown subscriptions cannot partly replace the old channel mapping. */
 init();char good[]="R 7,8";Tx_Begin(DBG_TX_REPLY);Apply(good);Tx_End();CHECK(s_sel_n==2&&s_sel[1]==8);
 char invalid[200]="R ";for(unsigned i=0;i<DBG_FAST_MAX+1;i++)strcat(invalid,"7,");
 Tx_Begin(DBG_TX_REPLY);Apply(invalid);Tx_End();CHECK(s_sel_n==2&&s_sel[1]==8);
 char unknown[]="R 65535";Tx_Begin(DBG_TX_REPLY);Apply(unknown);Tx_End();CHECK(s_sel_n==2&&s_sel[1]==8);
 /* With TXE never progressing, actual DbgLink_Update must return on every cycle. */
 init();ext_motor.Out_Angle=123;lift_motor.Out_Angle=-321;control_ticks=holds=0;
 for(int i=0;i<3000;i++){
  if(i==1)command("Q");
  if(i%100==0)command("P");
  observe_index=2;event_index=3;tick(0);
 }
 CHECK(control_ticks==3000&&dbg_loop_count==3000&&wire_size==0&&dbg_tx_skipped>0);
 CHECK(ext_motor.Out_Angle==123&&lift_motor.Out_Angle==-321&&holds==0);
 CHECK(s_table_active); /* bulk row sender pauses rather than losing the last rows. */
 command("H");tick(0);CHECK(holds==1); /* H executes even if all reply slots are full. */
 init();control_ticks=holds=0;
 command("Q");
 for(int i=0;i<4000;i++)tick(1);
 CHECK(has("BEGIN Q 200\n"));
 CHECK(has("#7,test,")&&has("#8,next,")&&has("#297,bulk,"));
 CHECK(has("e38,")&&has("OK Q\n"));
 /* Successful background values and immutable route snapshot share the same pacing. */
 command("B 7,8");for(int i=0;i<100;i++)tick(1);
 command("N");for(int i=0;i<600;i++)tick(1);
 CHECK(has("VF 7 ")&&has("BEGIN N 5 "));
 CHECK(has("NP 11 ")&&has("OK N "));
 /* Complete records cannot be interleaved by higher priority replies. */
 init();memset((void*)tx_head,0,sizeof(tx_head));memset((void*)tx_tail,0,sizeof(tx_tail));
 CHECK(DbgTx_Push(DBG_TX_LIVE,"LIVE\n",5));clock_us+=5000;DbgTx_Service(clock_us);DbgTx_Irq();
 CHECK(DbgTx_Push(DBG_TX_REPLY,"ACK\n",4));drain();wire[wire_size]=0;
 CHECK(!strcmp((char*)wire,"LIVE\nACK\n"));
 /* Flood producer: total actual bytes, not just wave bytes, are rate limited. */
 init();uint8_t data[500];memset(data,'A',sizeof(data));unsigned accepted=0;
 for(int i=0;i<2000;i++){
  if(DbgTx_Push(DBG_TX_LIVE,data,sizeof(data)))accepted++;
  clock_us+=5000;DbgTx_Service(clock_us);drain();
 }
 CHECK(wire_size<=DBG_TX_BYTES_PER_SEC*10U+32U&&wire_size>DBG_TX_BYTES_PER_SEC*9U);
 CHECK(accepted>50&&dbg_tx_skipped>0);
 unsigned flood_bytes=wire_size;
 /* A cancelled table cannot inject old rows behind a new BEGIN. */
 init();memset((void*)tx_head,0,sizeof(tx_head));memset((void*)tx_tail,0,sizeof(tx_tail));
 DbgTx_Push(DBG_TX_BULK,"OLD1\n",5);DbgTx_Push(DBG_TX_BULK,"OLD2\n",5);
 clock_us+=5000;DbgTx_Service(clock_us);DbgTx_Irq();DbgTx_CancelBulk();
 DbgTx_Push(DBG_TX_REPLY,"BEGIN\n",6);drain();wire[wire_size]=0;
 CHECK(!strcmp((char*)wire,"OLD1\nBEGIN\n"));
 printf("PASS: profile%d; 3000 blocked-UART control cycles; motor targets retained; H priority; reliable Q/N; float range; atomic frames; VF; %uB/10s flood limit\n",DBG_LINK_BT04,flood_bytes);
 return 0;
}
'''
extra=','.join('{.id=%d,.name="bulk",.type=DBG_T_F32,.ptr=&writable,.unit="",.min=0,.max=100,.rw=1,.scope=\'S\',.desc="bulk row with enough bytes"}'%i for i in range(100,298))
stubs=stubs.replace('.desc="next"}};', '.desc="next"},'+extra+'};').replace('#define DBG_TAB_LEN 2U','#define DBG_TAB_LEN 200U')
for profile in (1,0):
    (T/'test.c').write_text(stubs+body+main,encoding='utf-8')
    exe=T/('bt%d.exe'%profile)
    r=subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-O1','-Wall','-Wextra','-Wno-unused-function','-Wno-unused-variable','-DDBG_LINK_BT04=%d'%profile,str(T/'test.c'),'-lm','-o',str(exe)],capture_output=True,text=True,encoding='utf-8',errors='replace')
    if r.returncode:print(r.stderr);raise SystemExit(r.returncode)
    r=subprocess.run([str(exe)],capture_output=True,text=True,timeout=15)
    print(r.stdout,r.stderr)
    if r.returncode:raise SystemExit(r.returncode)
