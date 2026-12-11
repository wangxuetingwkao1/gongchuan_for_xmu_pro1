"""Build the production navigation + localization C on the host and simulate motion."""
from pathlib import Path
import shutil, subprocess, tempfile

D = Path(__file__).resolve().parents[1]
T = Path(tempfile.mkdtemp(prefix='agv-field-host-'))
for name in ['agv_navigation.c','agv_navigation.h','action_localization.c','action_localization.h','agv_actions.h']:
    shutil.copy2(D/'USER'/name,T/name)
def put(name,text): (T/name).write_text(text,encoding='utf-8')
put('rcs.h','''#include <stdint.h>
#include <math.h>
#define USART2_MAP 0
#define DEG2RAD 0.01745329252f
uint32_t RTOS_Get_RealTime_Us(void);
uint32_t __get_PRIMASK(void);void __disable_irq(void);void __enable_irq(void);
void BaseMove_P2P(float,float,float);
void BaseMove_self_adjust(float,float,float);
void BaseMove_self_adjust_gyro(float,float,float);
float Get_Gyro_Z(void);
void GPS_Action_Init(int);float Get_GPS_Action_X(void);float Get_GPS_Action_Y(void);float Get_GPS_Action_Z(void);
''')
put('GPS_Action.h','''#include <stdint.h>
extern volatile uint32_t gps_action_rx_count,gps_action_rx_us;
''')
put('vision_cmd.h','''#include <stdint.h>
typedef struct {float x,y,z;} Vec3;
Vec3 Cam_Vec_To_Base(Vec3);
Vec3 Cam_Grab_Error_To_Base(Vec3,Vec3,float,float);
extern volatile float obj_gimbal_angle;
extern volatile Vec3 obj_cam,ring_off;
extern volatile uint32_t obj_cnt,obj_us,obj_yaw_us,ring_yaw_us,ring_cnt,ring_us;
extern volatile uint16_t ring_id;
extern volatile float obj_yaw,ring_yaw;
extern volatile uint8_t obj_yaw_ok,ring_yaw_ok;
''')
put('test.c',r'''
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "rcs.h"
#include "agv_navigation.h"
volatile uint32_t gps_action_rx_count=1,gps_action_rx_us=1000000;
uint32_t now_us=1000000;float vx,vy,w;int checks,overlap;
uint32_t RTOS_Get_RealTime_Us(void){return now_us;}
void BaseMove_P2P(float a,float b,float c){vx=a;vy=b;w=c;}
#include "action_localization.c"
#include "agv_navigation.c"
volatile Vec3 obj_cam,ring_off;
volatile float grab_home_gim=170,obj_gimbal_angle=170;
volatile uint32_t obj_cnt,obj_us,obj_yaw_us,ring_yaw_us,ring_cnt=1,ring_us=1000000;
volatile uint16_t ring_id=2;volatile uint8_t act_slot=2;
volatile float obj_yaw,ring_yaw;
volatile uint8_t obj_yaw_ok,ring_yaw_ok;
volatile float stack_tx,stack_ty,stack_dead,stk_err,back_tx,back_ty,back_dead,back_yaw_dead;
uint32_t __get_PRIMASK(void){return 0;}void __disable_irq(void){}void __enable_irq(void){}
void GPS_Action_Init(int p){(void)p;gps_action_rx_count=gps_action_rx_us=0;}
static Action_Pose action_input;
float Get_GPS_Action_X(void){return action_input.x;}
float Get_GPS_Action_Y(void){return action_input.y;}
float Get_GPS_Action_Z(void){return action_input.yaw;}
float Get_Gyro_Z(void){return action_localization_pose.yaw;}
Vec3 Cam_Vec_To_Base(Vec3 v){return v;}
Vec3 Cam_Grab_Error_To_Base(Vec3 v,Vec3 goal,float a,float h){(void)a;(void)h;return (Vec3){v.x-goal.x,v.y-goal.y,v.z-goal.z};}
uint8_t AgvAction_GrabYawReady(void){return 1;}
void AgvAction_GrabHeading(float a,float b){BaseMove_P2P(a,b,0);}
void BaseMove_self_adjust(float a,float b,float c){(void)c;BaseMove_P2P(a,b,0);}
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}}while(0)
/* Independent measured fixture: body +X/+Y produces localization -X/-Y at yaw0. */
static uint8_t Fixture_FilterBodyMotion(float *x,float *y,float *z){
 *x=-*x;*y=-*y;uint8_t result=AgvField_FilterBodyMotion(x,y,z);*x=-*x;*y=-*y;return result;
}
/* Other tests inject directly into the already accepted field pose. */
static void fresh(void){now_us+=5000;gps_action_rx_count++;gps_action_rx_us=now_us;
 action_seen_frame=gps_action_rx_count;action_seen_rx_us=gps_action_rx_us;}
static void map(void){
 field_axes_confirmed=1;field_guard_enabled=1;field_warn_only=0;field_fault=0;field_hit=0;
 field_outer=(AgvField_Rect){-1000,5000,-1000,5000,1};
 for(int i=0;i<4;i++)field_blocks[i]=(AgvField_Rect){3000+i*100,3050+i*100,3000,3050,1};
 field_body_length_mm=field_body_width_mm=300;field_margin_mm=20;field_edge_margin_mm=0;
 fresh();
}

/* Reproduce Action poses at the navigation entry using the 19:49 field log. */
static void sample_action(Action_Pose pose, uint32_t elapsed_us){
 action_input=pose;now_us+=elapsed_us;gps_action_rx_count++;gps_action_rx_us=now_us;
 Action_Localization_Update(1);
}
static void wait_missing(uint32_t elapsed_us){
 now_us+=elapsed_us;Action_Localization_Update(1);
}
static void action_recovery_test(void){
 const Action_Pose lost={1921.9819336f,607.4653320f,0.65002441f};
 const Action_Pose reset_pose={1.8117790f,0.0301124f,-0.48614615f};
 Action_Localization_Init();map();nav_turn_first=0;
 field_reverse_x=field_reverse_y=0;field_warn_only=1;
 material_1=(Action_Pose){1958.821f,966.522f,0};
 material_1_route=(AgvNav_Setting){NAV_XY,1};AgvNav_Reset();
 sample_action((Action_Pose){1958.821f,0,lost.yaw},5000U);
 CHECK(!AgvNav_Run(2,500,2)&&nav_axis==1&&fabsf(nav_command_y-966.522f)<.001f);
 sample_action(lost,5000U);
 CHECK(!AgvNav_Run(2,500,2)&&nav_axis==1);
 uint32_t lost_frame=gps_action_rx_count,lost_time=gps_action_rx_us;
 wait_missing(500000U);CHECK(Action_Localization_Ready()&&!action_recovery.count);
 wait_missing(1U);
 CHECK(!Action_Localization_Ready()&&action_recovery.state==ACTION_LOC_WAIT_RX&&action_recovery.count==1);
 CHECK(action_recovery.lost.x==lost.x&&action_recovery.lost.y==lost.y&&action_recovery.lost.yaw==lost.yaw);
 CHECK(action_recovery.lost_frame==lost_frame&&action_recovery.lost_rx_us==lost_time);
 wait_missing(13000000U);
 sample_action(reset_pose,5000U);
 CHECK(action_recovery.state==ACTION_LOC_VERIFY&&!Action_Localization_Ready());
 for(int i=0;i<10;i++)wait_missing(5000U);
 CHECK(!Action_Localization_Ready()&&action_recovery.count==1&&action_localization_pose.x==lost.x);
 sample_action(reset_pose,5000U);
 CHECK(!Action_Localization_Ready());
 sample_action(reset_pose,5000U);
 CHECK(Action_Localization_Ready()&&action_recovery.result==ACTION_LOC_RESUME_REBASED);
 CHECK(action_recovery.received.x==reset_pose.x&&action_recovery.resumed.x==lost.x);
 CHECK(fabsf(action_localization_pose.yaw-lost.yaw)<.001f&&action_recovery.gap_ms==13505U);
 CHECK(!AgvNav_Run(2,500,2)&&nav_axis==1&&fabsf(nav_command_x-1958.821f)<.001f&&fabsf(nav_command_y-966.522f)<.001f);

 /* Second recorded drop did not happen at the origin either. No intervening
    scheduler call is required to notice the gap before publishing a new pose. */
 Action_Localization_Init();
 sample_action((Action_Pose){30.889862f,-189.77942f,-5.9336863f},5000U);
 const Action_Pose near_zero={-3.1232865f,0.8492017f,-3.4370050f};
 now_us+=13430000U;gps_action_rx_count++;gps_action_rx_us=now_us;action_input=near_zero;
 CHECK(!Action_Localization_Ready()); /* ISR may finish before the task samples the pose. */
 Action_Localization_Update(1);
 CHECK(action_recovery.state==ACTION_LOC_VERIFY&&!Action_Localization_Ready());
 sample_action(near_zero,5000U);
 sample_action(near_zero,5000U);
 CHECK(Action_Localization_Ready()&&action_recovery.result==ACTION_LOC_RESUME_REBASED);
 CHECK(fabsf(action_localization_pose.y+189.77942f)<.001f);

 /* Repeated reboots at 90 degrees. X deltas in the rebooted frame still map
    onto field Y, including when a field axis is reversed. */
 Action_Localization_Init();field_reverse_y=1;
 sample_action((Action_Pose){800,250,90},5000U);
 for(int outage=1;outage<=2;outage++){
  const Action_Pose before=action_localization_pose;
  wait_missing(505000U);
  for(int i=0;i<3;i++)sample_action((Action_Pose){0},5000U);
  CHECK(Action_Localization_Ready()&&action_recovery.count==(uint32_t)outage);
  CHECK(action_localization_pose.x==before.x&&action_localization_pose.y==before.y);
  sample_action((Action_Pose){120,0,10},5000U);
  CHECK(fabsf(action_localization_pose.x-before.x)<.001f);
  CHECK(fabsf(action_localization_pose.y-before.y+120)<.001f&&fabsf(action_localization_pose.yaw-100)<.001f);
  if(outage==1)sample_action((Action_Pose){120,0,0},5000U);
 }
 /* Resume the original coordinate frame without adding a second offset. */
 wait_missing(505000U);
 for(int i=0;i<3;i++)sample_action((Action_Pose){125,0,11},5000U);
 CHECK(Action_Localization_Ready()&&action_recovery.result==ACTION_LOC_RESUME_CONTINUOUS);
 CHECK(fabsf(action_localization_pose.y+495)<.001f&&fabsf(action_localization_pose.yaw-101)<.001f);

 /* Bad return data stay held. Reconnect again mid-check requires three fresh
    local samples, rather than accumulating across outages. */
 Action_Localization_Init();field_reverse_y=0;
 sample_action((Action_Pose){800,250,179},5000U);
 wait_missing(505000U);
 sample_action((Action_Pose){500,300,40},5000U);
 sample_action((Action_Pose){500,300,40},5000U);
 wait_missing(505000U);
 sample_action((Action_Pose){500,300,40},5000U);
 CHECK(action_recovery.state==ACTION_LOC_VERIFY);
 sample_action((Action_Pose){500,300,40},5000U);
 CHECK(!Action_Localization_Ready());
 sample_action((Action_Pose){500,300,40},5000U);
 CHECK(action_recovery.state==ACTION_LOC_HOLD&&action_recovery.result==ACTION_LOC_RESUME_UNKNOWN);
 CHECK(action_localization_pose.x==800&&isnan(Action_Localization_GetYaw()));
 for(int i=0;i<3;i++)sample_action((Action_Pose){0},5000U);
 CHECK(!Action_Localization_Ready()&&action_recovery.count==1);
 Action_Localization_ClearAlignment();Action_Localization_Update(0);
 CHECK(Action_Localization_Ready()&&action_localization_pose.x==0&&action_recovery.lost.x==800);
}

int main(void){
 nav_turn_first=0; /* Explicitly exercise the retained simultaneous mode. */
 place_tx=place_ty=0; /* Zero-offset fixture; keep onsite calibrated source targets independent. */
 /* Short/zero first axes must not wait for the final yaw before the long leg. */
 map();qr_point=(Action_Pose){0,1000,180};qr_point_route=(AgvNav_Setting){NAV_XY,1};
 action_localization_pose=(Action_Pose){0,0,0};AgvNav_Reset();
 CHECK(!AgvNav_Run(1,500,1.5f));
 CHECK(nav_axis==1&&nav_command_x==0&&nav_command_y==1000&&fabsf(vy)>1&&fabsf(w)>1);
 /* An ordinary point in simultaneous mode can translate and turn on its last leg. */
 process_1=(Action_Pose){-1843,1265,180};process_1_route=(AgvNav_Setting){NAV_YX,1};
 raw_exit_1_route.ready=0;action_localization_pose=(Action_Pose){-90,1265,30};AgvNav_Reset();
 field_warn_only=1;CHECK(!AgvNav_Run(4,500,1.5f));
 CHECK(nav_command_x==-1843&&nav_command_y==1265&&fabsf(vx)+fabsf(vy)>1&&fabsf(w)>1);
 /* End XY alone never completes navigation; final yaw and fresh localization remain required. */
 action_localization_pose=(Action_Pose){-1843,1265,30};
 for(int i=0;i<30;i++){fresh();CHECK(!AgvNav_Run(4,500,1.5f));CHECK(vx==0&&vy==0&&fabsf(w)>1);}
 action_localization_pose.yaw=180;int finished=0;
 for(int i=0;i<35&&!finished;i++){fresh();finished=AgvNav_Run(4,500,1.5f);}
 CHECK(finished&&nav_phase==4);
 /* A real first leg still runs first, rather than cutting diagonally across a corner. */
 map();qr_point=(Action_Pose){100,1000,180};qr_point_route=(AgvNav_Setting){NAV_XY,1};
 action_localization_pose=(Action_Pose){0,0,0};AgvNav_Reset();CHECK(!AgvNav_Run(1,500,1.5f));
 CHECK(nav_axis==0&&nav_command_x==100&&nav_command_y==0&&fabsf(vx)>1&&vy==0);
 AgvNav_Reset();map();
 /* Place: real0x31 samples, final Case3 review and persistent, bounded release snapshots. */
 PlaceArrival_Record pa;ring_id=act_slot=2;ring_cnt=1;ring_us=ring_yaw_us=now_us;ring_yaw_ok=1;ring_yaw=0;
 ring_off=(Vec3){0,0,0};ring_sv_stable=3;Action_Approach_Reset();
 for(int i=0;i<20;i++)CHECK(!Vision_Ring_Align());CHECK(place_align_count==1);
 ring_cnt++;ring_off.x=30;CHECK(!Vision_Ring_Align()&&!place_align_count);
 ring_off.x=0;ring_cnt++;CHECK(!Vision_Ring_Align());ring_cnt++;CHECK(!Vision_Ring_Align());
 ring_cnt++;CHECK(Vision_Ring_Align()&&place_align_count==3);
 CHECK(Action_PlaceAlign_Confirm(0));CHECK(PlaceArrival_Pop(&pa)&&pa.frame_seq==ring_cnt&&pa.stable==3&&!pa.skipped&&pa.slot==2);
 CHECK(!PlaceArrival_Pop(&pa));
 /* One late bad frame must invalidate the mechanical transition, even after three good frames. */
 ring_off.x=20;ring_cnt++;CHECK(!Action_PlaceAlign_Confirm(0));CHECK(!PlaceArrival_Pop(&pa));
 CHECK(!Vision_Ring_Align()&&!place_align_count);ring_off.x=0;
 for(int i=0;i<3;i++){ring_cnt++;Vision_Ring_Align();}CHECK(place_align_ready);
 now_us+=500001;CHECK(!Action_PlaceAlign_Confirm(0));CHECK(!Vision_Ring_Align()&&!place_align_count);
 ring_us=ring_yaw_us=now_us;ring_cnt++;CHECK(!Vision_Ring_Align());
 ring_id=1;CHECK(!Vision_Ring_Align()&&!place_align_count);ring_id=2;
 ring_cnt++;ring_off.x=NAN;CHECK(!Vision_Ring_Align()&&vx==0&&vy==0);ring_off.x=0;
 /* Valid yaw outside its deadzone resets confirmation. */
 ring_yaw=1;ring_cnt++;CHECK(!Vision_Ring_Align()&&!place_align_count);ring_yaw=0;
 for(int i=0;i<3;i++){ring_cnt++;Vision_Ring_Align();}CHECK(place_align_ready);
 ring_sv_stable=5;CHECK(!Action_PlaceAlign_Confirm(0));ring_sv_stable=3;
 CHECK(Action_PlaceAlign_Confirm(0)&&PlaceArrival_Pop(&pa));
 /* Explicit debug skip remains possible, and is visible in the exact release record. */
 Action_PlaceAlign_Reset();ring_off.x=100;CHECK(Action_PlaceAlign_Confirm(1));
 CHECK(PlaceArrival_Pop(&pa)&&pa.skipped&&pa.raw_x==100);
 for(int i=0;i<9;i++)CHECK(Action_PlaceAlign_Confirm(1));
 CHECK(place_arrival_drops==2);while(PlaceArrival_Pop(&pa)){}CHECK(!PlaceArrival_Pop(0));
 Action_Approach_Reset();ring_off=(Vec3){0};
 /* Grab confirmation counts new camera frames, never repeated5ms reads of one frame. */
 servo_stable=5;vis_manual_en=0;obj_cnt=1;obj_us=now_us;
 obj_cam=(Vec3){servo_target_x,servo_target_y,0};Action_GrabServo_Reset();
 for(int j=0;j<100;j++)CHECK(!Action_Vision_Servo());
 for(int i=0;i<4;i++){
  obj_cnt++;obj_us=now_us;CHECK(!Action_Vision_Servo());
  for(int j=0;j<20;j++)CHECK(!Action_Vision_Servo());
 }
 obj_cnt++;obj_us=now_us;CHECK(Action_Vision_Servo());
 /* Lost frames reset confirmation; recovering needs five fresh samples again. */
 Action_GrabServo_Reset();
 for(int i=0;i<4;i++){obj_cnt++;obj_us=now_us;CHECK(!Action_Vision_Servo());}
 obj_us=now_us-501000U;CHECK(!Action_Vision_Servo()&&servo_dbg_state==5&&vx==0&&vy==0);
 obj_us=now_us;for(int j=0;j<20;j++)CHECK(!Action_Vision_Servo());
 for(int i=0;i<4;i++){obj_cnt++;CHECK(!Action_Vision_Servo());}
 obj_cnt++;CHECK(Action_Vision_Servo());
 Action_GrabServo_Reset();
 field_guard_enabled=1;field_warn_only=0;field_axes_confirmed=0; /* Explicit unconfigured-map fixture; onsite defaults may already be confirmed. */
 /* Unmeasured, NaN, stale localization and disabled-map navigation fail closed. */
 CHECK(!AgvField_Ready());CHECK(!AgvField_AllowBodyMotion(1,0,0));CHECK(field_fault==1);
 CHECK(AgvField_AllowBodyMotion(0,0,0));map();CHECK(AgvField_Ready());
 /* Local visual debug works without a map/GPS, while navigation still rejects unmeasured routes. */
 field_outer.ready=0;gps_action_rx_count=0;field_local_debug=1;
 CHECK(AgvField_AllowBodyMotion(20,0,0)&&field_fault==0);
 CHECK(!AgvField_AllowBodyMotion(NAN,0,0));CHECK(field_fault==2);field_fault=0;
 CHECK(!AgvNav_Run(1,50,1)&&nav_fault!=0);
 field_local_debug=0;CHECK(!AgvField_AllowBodyMotion(20,0,0));map();
 /* Valid relative yaw needs no180deg absolute heading; fallback holds the latched orientation. */
 ring_us=now_us;ring_cnt++;ring_off=(Vec3){10,0,0};ring_yaw_ok=1;ring_yaw_us=now_us;ring_yaw=0;
 action_localization_pose.yaw=0;Vision_Ring_Align();CHECK(w==0&&vx>0);
 ring_yaw_ok=0;servo_hold_yaw=180;action_localization_pose.yaw=175;
 Vision_Ring_Align();CHECK(vx>0&&fabsf(w-6*5*DEG2RAD)<.001f);
 action_seen_rx_us=gps_action_rx_us=now_us-501000U;Vision_Ring_Align();CHECK(vx==0&&vy==0&&w==0);
 fresh();servo_hold_yaw=NAN;Vision_Ring_Align();CHECK(servo_hold_yaw==175&&vx>0&&w==0);
 action_localization_pose.yaw=0;
 servo_hold_yaw=0;map();
 /* Independent place/back outer loops preserve old default P response and isolate edits. */
 Action_Approach_Reset();ring_off=(Vec3){10,0,0};ring_yaw_ok=1;ring_yaw_us=now_us;ring_yaw=5;
 obj_cam=(Vec3){10,0,0};obj_cnt=1;obj_us=obj_yaw_us=now_us;obj_yaw_ok=1;obj_yaw=5;
 Vision_Ring_Align();CHECK(fabsf(vx-20)<.001f&&fabsf(w+5*5*.017453293f)<.001f);
 Action_Back_Align();CHECK(fabsf(vx-20)<.001f);
 place_xy_P=3;back_xy_P=4;place_yaw_P=7;
 Vision_Ring_Align();CHECK(fabsf(vx-30)<.001f&&fabsf(w+7*5*.017453293f)<.001f);
 Action_Back_Align();CHECK(fabsf(vx-40)<.001f&&fabsf(w+5*5*.017453293f)<.001f);
 Action_Approach_Reset();place_xy_P=0;place_xy_I=2;Vision_Ring_Align();CHECK(fabsf(vx-.1f)<.001f);
 fresh();Vision_Ring_Align();CHECK(fabsf(vx-.2f)<.001f);
 Action_Approach_Reset();place_xy_I=0;place_xy_D=1;Vision_Ring_Align();CHECK(vx==0);
 fresh();ring_off.x=20;Vision_Ring_Align();CHECK(vx==place_vmax);
 now_us+=200000;Vision_Ring_Align();CHECK(vx==0); /* A stream pause cannot retain a derivative spike. */
 Action_Approach_Reset();place_xy_P=back_xy_P=2;place_xy_D=0;place_yaw_P=5;map();
 /* Dedicated place target is applied before camera-to-body conversion. */
 place_tx=20;place_ty=-30;ring_off=(Vec3){20,-30,0};ring_yaw_ok=1;ring_yaw_us=now_us;ring_yaw=0;
 ring_us=now_us;for(int i=0;i<3;i++){ring_cnt++;Vision_Ring_Align();}
 CHECK(Vision_Ring_Align()&&vx==0&&vy==0);
 ring_off.x=30;CHECK(!Vision_Ring_Align()&&fabsf(vx-20)<.001f&&fabsf(vy)<.001f);
 CHECK(place_tx==20&&back_tx==0&&servo_target_x!=place_tx);place_tx=place_ty=0;Action_Approach_Reset();
 field_blocks[0].x_min=NAN;CHECK(!AgvField_Ready());map();
 field_blocks[0].x_min=6000;field_blocks[0].x_max=5900;CHECK(!AgvField_Ready());map();
 CHECK(!AgvField_AllowBodyMotion(NAN,0,0));CHECK(field_fault==2);map();
 action_seen_rx_us=gps_action_rx_us=now_us-500001;CHECK(!AgvField_AllowBodyMotion(10,0,0));CHECK(field_fault==5);map();
 /* Both endpoints clear, but the whole line crosses a block. */
 field_blocks[0]=(AgvField_Rect){500,700,-100,100,1};
 CHECK(!AgvField_PathSafe(0,0,1000,0,0,0));CHECK(field_hit==2);map();

 /* Center-line contract: origin is valid at any yaw; no second body expansion. */
 map();field_outer=(AgvField_Rect){0,2100,-2100,0,1};
 for(int j=0;j<4;j++)field_blocks[j]=(AgvField_Rect){1000,1100,-1200,-1100,1};
 field_body_length_mm=field_body_width_mm=999;field_margin_mm=100;
 CHECK(AgvField_PathSafe(0,0,100,0,.3f,90));
 CHECK(AgvField_PathSafe(0,0,100,0,0,180));
 CHECK(!AgvField_PathSafe(0,0,-20,0,0,0)&&field_hit==1);
 field_edge_tolerance_mm=0;CHECK(AgvField_PathSafe(0,0,100,0,0,90));
 action_localization_pose=(Action_Pose){0,0,0};
 float fx=100,fy=0,fw=.4f;CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fabsf(fx-100)<.001f&&fabsf(fw-.4f)<.001f);
 fx=-100;fy=0;CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fabsf(fx)<.001f&&field_limit==2&&fabsf(fw-.4f)<.001f);
 action_localization_pose=(Action_Pose){-10,0,0};fx=50;fy=0;
 CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fx==50);
 fx=-50;CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fx==0);
 action_localization_pose=(Action_Pose){2090,-100,0};fx=100;fy=0;
 CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fx>0&&fx<34&&field_limit==1&&field_hit==1);
 field_edge_tolerance_mm=11;CHECK(!AgvField_Ready());field_edge_tolerance_mm=5;map();
 /* Already inside a forbidden area: permit nearest exit, block deeper motion. */
 field_blocks[0]=(AgvField_Rect){500,700,-100,100,1};action_localization_pose=(Action_Pose){510,0,0};
 fx=-50;fy=0;fw=0;CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fx==-50&&field_hit==2);
 fx=50;CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));CHECK(fx==0&&field_limit==2);
 CHECK(AgvField_PathSafe(510,0,400,0,0,0));CHECK(!AgvField_PathSafe(510,0,800,0,0,0));
 /* Random lookahead checks at arbitrary yaw: filtered speeds cannot enter the rectangle. */
 for(int j=0;j<2000;j++){
  float x=(j*137)%1000,y=(j*173)%600-300,r=(j*31)*.01745329252f;
  if(Inside(x,y,&field_blocks[0]))continue;
  action_localization_pose=(Action_Pose){x,y,(float)(j*31)};
  fx=(j*71)%600-300;fy=(j*79)%600-300;fw=.5f;
  CHECK(Fixture_FilterBodyMotion(&fx,&fy,&fw));
  float ex=x+(cosf(r)*fx-sinf(r)*fy)*field_lookahead_s;
  float ey=y+(sinf(r)*fx+cosf(r)*fy)*field_lookahead_s;
  CHECK(!Inside(ex,ey,&field_blocks[0]));
 }
 map();
 /* Pure rotation at exactXY target used to produce0/0; production function stays finite. */
 action_localization_pose=(Action_Pose){1000,1000,0};
 Action_Localization_ResetArrival();CHECK(!Action_Localization_MoveTo(1000,1000,90,200,1.5));
 CHECK(vx==0&&vy==0&&isfinite(w)&&w>0);
 CHECK(!Action_Localization_MoveTo(NAN,1000,90,200,1.5));CHECK(vx==0&&vy==0&&w==0);
 /* Speeds above200 reach both production controllers, while caller cap still applies. */
 action_localization_pose=(Action_Pose){0,0,0};
 CHECK(!Action_Localization_MoveTo(2000,0,0,500,1.5));CHECK(vx < -499&&vx>=-500.01f&&vy==0);
 CHECK(!Action_Localization_Move(2000,0,500,0));CHECK(vx < -499&&vx>=-500.01f&&vy==0);
 CHECK(!Action_Localization_MoveTo(2000,0,0,80,1.5));CHECK(vx < -79&&vx>=-80.01f);
 CHECK(!Action_Localization_MoveTo(2000,0,0,0,1.5));CHECK(vx==0&&vy==0&&w==0);
 CHECK(!Action_Localization_MoveTo(0,0,90,1000,0));CHECK(w>5.0f);
 /* Confirm all three values again after the second axis, with a new localization frame. */
 field_guard_enabled=0;qr_point=(Action_Pose){100,60,0};qr_point_route=(AgvNav_Setting){NAV_XY,1};
 AgvNav_Reset();CHECK(!AgvNav_Run(1,1000,0)&&nav_command_x==100&&nav_command_y==0);
 action_localization_pose.x=100;
 for(int i=0;i<ACTION_ARRIVE_CNT;i++)CHECK(!AgvNav_Run(1,1000,0));
 action_localization_pose.y=60;
 for(int i=0;i<ACTION_ARRIVE_CNT;i++)CHECK(!AgvNav_Run(1,1000,0));
 for(int i=0;i<ACTION_ARRIVE_CNT;i++)CHECK(!AgvNav_Run(1,1000,0)&&nav_phase==3);
 action_localization_pose.x=80;fresh();
 CHECK(!AgvNav_Run(1,1000,0)&&nav_phase==3&&vx<0);
 action_localization_pose.x=100;fresh();
 for(int i=1;i<ACTION_ARRIVE_CNT;i++)CHECK(!AgvNav_Run(1,1000,0));
 CHECK(AgvNav_Run(1,1000,0)&&nav_phase==4);
 CHECK(AgvNav_Run(1,1000,0)); /* Repeated completion reads remain in range. */
 AgvNav_Reset();qr_point=(Action_Pose){4000,0,0};action_localization_pose=(Action_Pose){0,0,0};
 /* A configured 1200 mm/s must reach the controller without a fixed 1000 cap. */
 CHECK(!AgvNav_Run(1,1200,0)&&vx < -1199&&vx>=-1200.01f);
 map();
 /* Actual measured capture refuses busy/stale input and keeps repeated visits independent. */
 /* Start this fixture unmeasured, independently of persisted onsite defaults. */
 material_1_route.ready=material_2_route.ready=0;material_1.x=0;
 nav_edit_point=6;nav_edit_kind=0;nav_edit_order=0;nav_edit_yaw=0;nav_edit_ready=0;
 action_localization_pose=(Action_Pose){12,34,0};nav_edit_cmd=3;AgvNav_Edit(1);CHECK(nav_edit_result==2&&material_2_route.ready==0);
 action_seen_rx_us=gps_action_rx_us=now_us-500001;nav_edit_cmd=3;AgvNav_Edit(0);CHECK(nav_edit_result==4);fresh();
 nav_edit_cmd=3;AgvNav_Edit(0);CHECK(nav_edit_result==1&&material_2.x==12&&material_2.y==34);
 CHECK(material_1_route.ready==0&&material_1.x==0);
 nav_edit_ready=0;nav_edit_cmd=5;AgvNav_Edit(0);CHECK(material_2_route.ready==0);
 field_edit_index=2;field_edit_x_min=3;field_edit_x_max=2;field_edit_y_min=0;field_edit_y_max=1;
 field_edit_ready=1;field_edit_cmd=2;AgvNav_Edit(0);CHECK(field_edit_result==3);
 /* Explicitly clear failure; doing so never creates a movement command. */
 field_fault=4;field_clear_fault=1;vx=vy=w=0;AgvNav_Edit(0);CHECK(field_fault==0&&vx==0&&w==0);
 /* User-disabled limits bypass map readiness, old field faults and geometric paths. */
 map();field_guard_enabled=0;field_axes_confirmed=0;field_outer.ready=0;field_fault=3;
 qr_point=(Action_Pose){100,50,0};qr_point_route=(AgvNav_Setting){NAV_XY,1};
 action_localization_pose=(Action_Pose){0,0,0};AgvNav_Reset();
 CHECK(!AgvNav_Run(1,50,.4f)&&nav_fault==0&&fabsf(vx)+fabsf(vy)>0);
 CHECK(AgvField_PathSafe(0,0,10000,10000,0,90));CHECK(AgvField_AllowBodyMotion(50,0,0));
 CHECK(!AgvField_PathSafe(NAN,0,100,0,0,0));CHECK(!AgvField_AllowBodyMotion(NAN,0,0));
 /* Actual two-axis controller, simultaneous heading correction and final pose. */
 map();AgvNav_Reset();qr_point=(Action_Pose){1400,1600,90};
 qr_point_route=(AgvNav_Setting){NAV_YX,1};
 action_localization_pose=(Action_Pose){1000,1000,0};
 int done=0,iterations=0,first_move=0;float first_x=0;
 while(!done&&iterations++<10000){
  fresh();done=AgvNav_Run(1,200,1.5);CHECK(!nav_fault);CHECK(isfinite(vx)&&isfinite(vy)&&isfinite(w));
  if(nav_phase==1&&fabsf(vx)+fabsf(vy)>0.01){if(!first_move){first_move=1;first_x=action_localization_pose.x;CHECK(w>0);}}
  if(fabsf(w)>0.01&&fabsf(vx)+fabsf(vy)>1)overlap++;
  CHECK(AgvField_AllowBodyMotion(vx,vy,w));
  float r=action_localization_pose.yaw*0.01745329252f,c=cosf(r),s=sinf(r);
  action_localization_pose.x-=(c*vx-s*vy)*0.005f;
  action_localization_pose.y-=(s*vx+c*vy)*0.005f;
  action_localization_pose.yaw+=w*0.005f*57.2957795f;
 }
 CHECK(done&&iterations<10000&&overlap>0&&first_x>=999.5);
 CHECK(fabsf(action_localization_pose.x-1400)<0.6&&fabsf(action_localization_pose.y-1600)<0.6);
 CHECK(fabsf(action_localization_pose.yaw-90)<0.6);
 /* Display frame reflection and motor frame reflection must agree. */
 AgvNav_Reset();field_reverse_y=1;action_localization_pose=(Action_Pose){1000,1000,0};
 Action_Localization_MoveTo(1000,1200,0,200,1.5);CHECK(vy>0&&fabsf(vx)<0.001);
 CHECK(AgvField_AllowBodyMotion(vx,vy,w));
 AgvNav_CheckAxes();field_reverse_y=0;CHECK(AgvNav_CheckAxes());
 CHECK(field_axes_confirmed==0&&qr_point_route.ready==0&&field_outer.ready==0&&field_fault==6);
 map();

 /* Heading disturbance on second raw-material visit must be corrected while moving. */
 map();AgvNav_Reset();material_2=(Action_Pose){1000,1000,0};material_2_route=(AgvNav_Setting){NAV_YX,1};
 action_localization_pose=(Action_Pose){800,800,17};
 done=0;iterations=0;
 while(!done&&iterations++<10000){
  fresh();done=AgvNav_Run(6,200,1.5);CHECK(!nav_fault);
  if(iterations==1)CHECK(w<0&&fabsf(vx)+fabsf(vy)>1);
  float r=action_localization_pose.yaw*.01745329252f;
  action_localization_pose.x-=(cosf(r)*vx-sinf(r)*vy)*.005f;
  action_localization_pose.y-=(sinf(r)*vx+cosf(r)*vy)*.005f;
  action_localization_pose.yaw+=w*.005f*57.2957795f;
 }
 CHECK(done&&fabsf(action_localization_pose.yaw)<.5f);
 /* Missing legacy anchors cannot block a turn; ready=1 suffices. */
 AgvNav_Reset();qr_point_route.ready=1;CHECK(!AgvNav_Run(1,200,1.5)&&nav_fault==0);
 /* Actual requested sign contract: negative scanner target must converge and stop, not run away. */
 field_guard_enabled=0;
 const float yaw_cases[]={0,90,180,-90};
 for(int h=0;h<4;h++){
  AgvNav_Reset();qr_point=(Action_Pose){-1100,0,yaw_cases[h]};qr_point_route=(AgvNav_Setting){NAV_XY,1};
  action_localization_pose=(Action_Pose){0,0,yaw_cases[h]};done=0;iterations=0;
  while(!done&&iterations++<10000){
   fresh();done=AgvNav_Run(1,200,1.5);CHECK(!nav_fault);
   float r=action_localization_pose.yaw*DEG2RAD;
   float measured_dx=-(cosf(r)*vx-sinf(r)*vy)*.005f;
   if(iterations==1)CHECK(measured_dx<0);
   action_localization_pose.x+=measured_dx;
   action_localization_pose.y-=(sinf(r)*vx+cosf(r)*vy)*.005f;
   action_localization_pose.yaw+=w*.005f*57.2957795f;
  }
  CHECK(done&&fabsf(action_localization_pose.x+1100)<.5f&&fabsf(action_localization_pose.y)<.5f);
  CHECK(vx==0&&vy==0&&w==0);
 }
 action_recovery_test();
 printf("PASS: %d measured-navigation/geometry/controller checks; rotation overlaps translation\n",checks);
 return 0;
}
''')
exe=T/'test.exe'
build=subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra','-ffunction-sections','-fdata-sections',str(T/'test.c'),'-Wl,--gc-sections','-lm','-o',str(exe)],capture_output=True,text=True,encoding='utf-8',errors='replace')
print(build.stdout,build.stderr)
if build.returncode: raise SystemExit(build.returncode)
result=subprocess.run([str(exe)],capture_output=True,text=True)
print(result.stdout,result.stderr)
raise SystemExit(result.returncode)
