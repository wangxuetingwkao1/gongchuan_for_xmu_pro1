"""Compile actual current station/preset/link C with lagged feedback, no hardware."""
from pathlib import Path
import shutil, subprocess, tempfile
ROOT = Path(__file__).resolve().parents[2]
HEAD = r'''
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
Vec3 Cam_Vec_To_Base(Vec3);
void RouteExec_Status(uint8_t*);
void Action_PlaceAlign_Reset(void);
void Screen_ReportGrabSuccess(void);void Screen_ReportPlaceSuccess(void);
void Vision_Comm_Send_Response(int);
uint8_t Vision_Comm_Send_Command(uint8_t,const uint8_t*);
uint8_t Vision_Comm_Send_Data(uint8_t,const uint8_t*,uint8_t);
#endif
'''
MAIN = r'''
#include "rcs.h"
#include "eye_station.h"
#include "eye_link.h"
#include "arm_preset.h"
#include <assert.h>
#include <stdio.h>
Motor_Ctrl_Node ext_motor,lift_motor,gimbal_motor;
PWM_Device_t claw_servo,tray_servo,gimbal_servo;
float ext_k=1,lift_k=1,ext_dir=1,lift_dir=1,gimbal_tar,claw_tar,tray_tar;
volatile float arm_yaw_now,arm_ext_now,arm_lift_now,arm_ext_zero,arm_lift_zero;
volatile float arm_work_yaw=-155.909f;
volatile uint8_t arm_zeroed=1,arm_feedback_ok=1,loc_zeroed=1;
volatile uint8_t act_kind,act_step,act_slot,mis_nav_running,mis_stop,mis_qr_valid,base_rel_active,ring_shift_state,field_reverse_x,field_reverse_y;
volatile uint32_t obj_cnt,ring_cnt,obj_us,ring_us;
volatile Vec3 obj_cam,ring_off;
volatile float obj_yaw,ring_yaw;
volatile uint8_t obj_yaw_ok,ring_yaw_ok;
float tray_id1_deg=30,tray_id2_deg=147,tray_id3_deg=268;
static uint32_t us;static Loc_Pose pos={0,0,0,0,1,0};
static float vx,vy,wz;static int done43,close_calls,status29;static uint8_t seq;
uint32_t RTOS_Get_RealTime_Us(void){return us;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*m){return m->Now_Angle;}
int MotorNode_Get_Speed(Motor_Ctrl_Node*m){return m->Speed;}
void Claw_Move_Abs(float x){
 claw_tar=x;
 // Releasing a held block must be gated by actual three-axis arrival as well.
 if(arm_holding&&x!=eye_close_deg){
  assert(fabsf(arm_ext_now-(ext_motor.Out_Angle-arm_ext_zero)*ext_k/ext_dir)<1.5f);
  assert(fabsf(arm_lift_now-(lift_motor.Out_Angle-arm_lift_zero)*lift_k/lift_dir)<1.5f);
  assert(fabsf(arm_yaw_now-gimbal_tar)<.6f);
 }
 if(x==eye_close_deg){
  assert(fabsf(arm_yaw_now-gimbal_tar)<.6f);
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
void BaseMove_BackRight(float back,float right,float z){vx=-back;vy=-right;wz=z;}
Vec3 Cam_Vec_To_Base(Vec3 v){return v;}
void RouteExec_Status(uint8_t*d){(void)d;}
void Action_PlaceAlign_Reset(void){}
void Screen_ReportGrabSuccess(void){}void Screen_ReportPlaceSuccess(void){}
void Vision_Comm_Send_Response(int code){assert(code==0x43);done43++;}
uint8_t Vision_Comm_Send_Command(uint8_t c,const uint8_t*p){(void)c;(void)p;return 1;}
uint8_t Vision_Comm_Send_Data(uint8_t c,const uint8_t*p,uint8_t n){assert(c==0x29&&n==10);(void)p;status29++;return 1;}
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
 volatile EyeSetting*p=Setting();float f=0;
 if(eye_station==1&&fabsf(p->contact_lift-p->approach_lift)>.1f)f=fmaxf(0,fminf(1,(arm_lift_now-p->approach_lift)/(p->contact_lift-p->approach_lift)));
 int x=lroundf(p->target_v+(p->contact_v-p->target_v)*f),y=lroundf(p->target_u+(p->contact_u-p->target_u)*f);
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
// Exercise the shared tray pickup with delayed actual mechanism feedback.
static void tray_pick_order(uint8_t slot,uint8_t pickup){
 ArmPreset_Cancel();eye_active=0;eye_slot=slot;
 arm_yaw_now=arm_ext_now=arm_lift_now=0;
 gimbal_tar=0;ext_motor.Out_Angle=lift_motor.Out_Angle=0;
 gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 float initial=slot==1?30:slot==2?147:268;
 Tray_Move_Abs(initial);tray_servo.Servo_angle=initial;
 claw_tar=claw_servo.Servo_angle=eye_release_deg;
 int old=close_calls,changed=0,n=5000;uint32_t started=us;
 // Even a stale legacy delay must not hold this new flow for three seconds.
 eye_tray_ms=3000;
 ArmPreset_Start((ArmPose){0,10,20},pickup,0,1);
 if(pickup)assert(claw_tar==eye_tray_open_deg);
 if(pickup&&slot==2){assert(tray_tar==117&&arm_lift_now==0);changed=1;}
 while(arm_preset_busy&&--n){
  plant();ArmPreset_Update();
  if(fabsf(tray_tar-initial)>.01f&&!changed){
   changed=1;
   assert(pickup&&slot==1);
   assert(fabsf(arm_lift_now-20)<1.5f&&fabsf(tray_tar)<.01f);
  }
  if(pickup&&slot==2&&fabsf(tray_servo.Servo_angle-117)>1)
   assert(fabsf(arm_lift_now)<1.5f&&close_calls==old);
  if(pickup&&close_calls==old)assert(claw_tar==eye_tray_open_deg);
 }
 assert(n>0&&close_calls==old+pickup);
 assert(changed==(pickup&&slot!=3));
 assert((uint32_t)(us-started)<3000000);
 if(pickup)assert(claw_tar==eye_close_deg);else assert(claw_tar==eye_tray_open_deg);
 if(!pickup||slot==3)assert(fabsf(tray_tar-initial)<.01f);
 eye_tray_ms=0;
}
int main(void){
 assert(fabsf(eye_ext_max-139.98f)<.001f&&fabsf(eye_lift_max-168.45f)<.001f);
 assert(eye_open_deg==140&&eye_close_deg==10&&eye_release_deg==140&&eye_tray_open_deg==160);
 // Coordinate regression uses a known fixture; field-written source calibration remains untouched.
 assert(isfinite(eye_grab.target_u)&&isfinite(eye_grab.target_v)&&isfinite(eye_grab.contact_u)&&isfinite(eye_grab.contact_v));
 eye_grab.target_u=eye_grab.contact_u=4;eye_grab.target_v=eye_grab.contact_v=8;
 assert(eye_grab.target_u==4&&eye_grab.contact_u==4&&eye_grab.target_v==8&&eye_grab.contact_v==8);
 assert(fabsf(eye_grab.approach_lift-26.29f)<.001f&&eye_grab.contact_lift==89);
 assert(fabsf(eye_grab_lateral_max*2-240.5f)<.001f);
 const float pe[3]={102.31f,40.35f,104.72f},py[3]={-112.94f,-155.04f,-196.57f};
 for(int i=0;i<3;i++){assert(fabsf(eye_place.ring_ext[i]-pe[i])<.001f);assert(fabsf(-155+eye_place.ring_yaw[i]-py[i])<.001f);}
 assert(fabsf(eye_place.contact_lift-166.33f)<.001f);
 assert(eye_temp.contact_lift==eye_place.contact_lift);
 for(int i=0;i<3;i++){assert(eye_temp.ring_ext[i]==eye_place.ring_ext[i]);assert(eye_temp.ring_yaw[i]==eye_place.ring_yaw[i]);}
 eye_active=0;frame(6,1,123,-45,0,1,1);
 assert(eye_circle_wire.u==123&&eye_circle_wire.v==-45&&eye_circle_wire.count);
 assert(eye_circle.count==0&&!eye_active);

 for(uint8_t slot=1;slot<=3;slot++){tray_pick_order(slot,1);tray_pick_order(slot,0);}

 EyeStation_OnQr("412+321+214+312",15);assert(eye_task_valid&&eye_qr_result==1&&eye_colors[0][0]==4);
 EyeStation_OnQr("412+321+215+312",15);assert(eye_qr_result==2&&eye_colors[1][2]==4);
 uint8_t c,s,r;assert(EyeStation_ResolveObservation(1,1,&c,&s,&r)&&c==4&&s==1&&r==3);
 assert(!EyeStation_ResolveObservation(1,4,&c,&s,&r));
 eye_batch=2;assert(EyeStation_ResolveObservation(4,2,&c,&s,&r)&&c==1&&s==2&&r==2);eye_batch=1;
 seq=1;frame(1,1,100,50,1,1,1);assert(eye_rx_reason==1&&eye_wire.u==100&&eye_wire.v==50);
 reset(1);seq=255;frame(1,1,100,50,1,1,1);assert(eye_rx_reason==0&&eye_object.label==1&&eye_wire_color==4);
 frame(1,1,100,50,1,1,1);assert(eye_rx_reason==8);seq=0;frame(1,1,100,50,1,1,1);assert(eye_rx_reason==0);
 seq++;frame(1,1,100,50,1,2,1);assert(eye_rx_reason==4);
 frame(1,1,100,50,1,1,2);assert(eye_rx_reason==5);
 frame(1,1,100,50,2,1,1);assert(eye_rx_reason==7);
 EyeStation_OnQr("412+321+214+312",15);assert(eye_qr_result==4);
 EyeStation_OnQr("123+123+321+321",15);assert(eye_qr_result==3&&run_colors[0][0]==4);
 eye_colors[0][0]=6;seq++;frame(1,1,100,50,1,1,1);assert(eye_wire_color==4);eye_colors[0][0]=4;
 home_x=home_y=home_yaw=0;circle_ready=1;forward_limit=10;base_forward=10;pos.x=pos.y=0;
 assert(!BaseAtFront());pos.x=-10;assert(BaseAtFront());forward_limit=0;pos.x=0;assert(BaseAtFront());
 home_yaw=90;forward_limit=10;pos.y=-10;assert(BaseAtFront());home_yaw=180;pos.x=10;pos.y=0;assert(BaseAtFront());pos.x=pos.y=pos.yaw=0;
 // G1: both circle axes own chassis output; object visibility cannot bypass circle alignment.
 reset(1);eye_home_done=1;Enter(1);home_yaw=pos.yaw=0;eye_circle_stop_u=17;
 us+=5000;seq++;frame(1,1,eye_grab.target_v,eye_grab.target_u,1,1,1);
 frame(6,1,lroundf(eye_circle_stop_v),50,0,1,1);EyeStation_Grab();
 assert(!circle_ready&&eye_step==1&&fabsf(vy)>0&&fabsf(vx)<.01f);
 us+=5000;seq++;frame(6,1,lroundf(eye_circle_stop_v)+30,17,0,1,1);EyeStation_Grab();
 assert(!circle_ready&&fabsf(vx)>0&&fabsf(vy)<.01f);
 us+=200000;EyeStation_Grab();assert(vx==0&&vy==0&&!circle_ready);
 us+=5000;seq++;frame(6,1,lroundf(eye_circle_stop_v),17,0,1,1);EyeStation_Grab();
 int stable=eye_stable;for(int i=0;i<5;i++)EyeStation_Grab();assert(eye_stable==stable&&!circle_ready);
 pos.x=37;pos.y=-19;
 for(int i=1;i<eye_min_frames;i++){us+=5000;seq++;frame(6,1,lroundf(eye_circle_stop_v),17,0,1,1);EyeStation_Grab();}
 assert(circle_ready&&eye_front_valid&&eye_front_x==37&&eye_front_y==-19);
 assert(forward_limit==0&&base_forward==0&&base_right==0&&BaseAtFront());
 pos.x+=10;assert(!BaseAtFront());pos.x=37;
 eye_circle_stop_u=0;
 // No image at actual fixed extension/contact height must not close the claw.
 reset(1);eye_home_done=1;Enter(2);eye_grab_fixed_mode=1;arm_ext_now=eye_grab_extend_mm;arm_lift_now=eye_grab.contact_lift;arm_yaw_now=arm_work_yaw;ArmMotor_Hold();ext_motor.Speed=lift_motor.Speed=0;
 int old=close_calls;for(int i=0;i<10;i++)tick(0);assert(close_calls==old);eye_grab_fixed_mode=0;
 // An explicitly invalid test input must not start; real placement defaults are valid.
 eye_cmd=3;EyeStation_Update();float saved_temp=eye_temp.ring_ext[0];eye_temp.ring_ext[0]=eye_ext_max+1;
 eye_station=4;eye_cmd=1;EyeStation_Update();assert(!eye_active&&eye_error==35);eye_temp.ring_ext[0]=saved_temp;
 // These are simulated valid measurements, not substituted real-world defaults.
 for(int i=0;i<3;i++){eye_stack.ring_ext[i]=999;eye_stack.ring_yaw[i]=999;}
 for(uint8_t station=1;station<=5;station++)finish(station);
 // Stack starts from current feedback, independent of any obsolete fixed ring table.
 reset(5);eye_home_done=1;Enter(1);arm_yaw_now=-123;arm_ext_now=21;arm_lift_now=eye_stack.approach_lift;ArmMotor_Hold();
 EyeStation_Stack();assert(eye_substep==1&&gimbal_tar==-123&&ext_motor.Out_Angle==21);
 // Stack must complete each physical placement before acknowledging and teaching next.
 reset(5);old=done43;int stack_wait=10000;
 while(!(eye_teach_mask&1)&&eye_step<250&&--stack_wait)tick(1);
 assert(stack_wait>0&&eye_teach_mask==1&&done43==old&&eye_item==0&&eye_step==2);
 while(eye_item==0&&eye_step<250&&--stack_wait)tick(1);
 assert(stack_wait>0&&done43==old+1&&eye_item==1&&eye_step==1&&teach_index==1&&eye_teach_mask==1);
 assert(EyeStation_VisionJob()==2);
 EyeStation_CoarseDone();assert(eye_step==1&&teach_index==1&&EyeStation_VisionJob()==2);
 // A drift before placement may return the held block to its slot, but is not a completed item.
 reset(5);old=done43;stack_wait=16000;
 while(!(eye_step==2&&arm_holding)&&eye_step<250&&--stack_wait)tick(1);
 assert(stack_wait>0&&eye_step==2);pos.x+=10;
 tick(1);assert(recovering);
 while(recovering&&eye_step<250&&--stack_wait)tick(1);
 assert(stack_wait>0&&eye_step==1&&!recovering&&eye_item==0&&done43==old);
 assert(!arm_holding&&fabsf(pos.x-home_x)<=eye_base_dead);
 // No empty-claw servo software angle or long delay blocks a preparation step.
 reset(1);opening=0;claw_servo.Servo_angle=0;eye_claw_open_ms=10000;
 assert(PrepOpen()&&claw_tar==eye_open_deg&&claw_servo.Servo_angle==0);eye_claw_open_ms=250;
 // Once aligned, low-height vision is no longer needed during descent.
 reset(3);int low_wait=8000;while(eye_step!=2&&eye_step<250&&--low_wait)tick(1);
 assert(low_wait>0&&eye_step==2&&!EyeStation_CanCoarse());
 float locked_yaw=back_pick.yaw,locked_ext=back_pick.ext;old=close_calls;
 eye_object.flags=0;
 while(eye_step<5&&eye_step<250&&--low_wait){tick(0);assert(gimbal_tar==locked_yaw&&ext_motor.Out_Angle==locked_ext);}
 assert(low_wait>0&&eye_step==5&&close_calls==old+1);
 reset(5);low_wait=8000;while(!(eye_step==1&&eye_substep==2)&&eye_step<250&&--low_wait)tick(1);
 assert(low_wait>0&&eye_step==1&&!EyeStation_CanCoarse());eye_object.flags=0;
 while(!(eye_teach_mask&1)&&eye_step<250&&--low_wait)tick(0);
 assert(low_wait>0&&(eye_teach_mask&1)&&fabsf(eye_taught[0].lift-eye_stack.contact_lift)<1.5f);
 // Claw closure can hide the target; stop tracking and finish the existing close wait.
 reset(1);int wait=6000;while(eye_step!=5&&eye_step<250&&--wait)tick(1);assert(wait>0&&eye_step==5);
 eye_object.flags=0;for(int i=0;i<40&&eye_step==5;i++)tick(0);assert(eye_step==6&&arm_holding);
 // Place must not start tray pickup while actual base has drifted away.
 reset(2);int n=6000;while(eye_step!=2&&eye_step<250&&--n)tick(1);assert(n>0&&eye_step==2);
 old=close_calls;pos.x+=10;for(int i=0;i<10;i++)tick(0);assert(close_calls==old&&eye_step==2);
 // Grab must keep waiting past the configured deadline; a fresh G3 object still drives tracking.
 reset(1);eye_home_done=1;Enter(1);eye_circle.flags=0;eye_timeout_ms=20;
 for(int i=0;i<100;i++)tick(0);
 assert(eye_step==1&&eye_wait==102&&eye_error==0);
 Enter(3);circle_ready=1;arm_lift_now=eye_grab.approach_lift;ArmMotor_Hold();us+=13000000;seq++;
 frame(1,1,lroundf(eye_grab.target_v+20),lroundf(eye_grab.target_u+20),1,1,1);
 float before_ext=ext_motor.Out_Angle;EyeStation_Update();
 assert(eye_step==3&&eye_error==0&&ext_motor.Out_Angle!=before_ext);
 // Circle frames cannot replace a fresh usable object for G3 tracking.
 eye_object.flags=0;seq++;frame(6,1,0,0,0,1,1);EyeStation_Update();
 assert(eye_step!=251&&eye_wait==105&&vx==0&&vy==0);
 eye_timeout_ms=12000;
 // Current field version removed step timeouts for all stations: missing targets
 // keep waiting, never advance the item or emit success on elapsed time alone.
 reset(3);eye_timeout_ms=200;old=done43;for(int i=0;i<100;i++)tick(0);
 assert(eye_step<250&&eye_error==0&&eye_item==0&&done43==old);eye_timeout_ms=12000;
 // State publication has a 200ms refresh even if unchanged.
 int st=status29;EyeLink_Status();int after=status29;us+=200000;EyeLink_Status();assert(status29==after+1&&after>=st);
 reset(1);pos.valid=0;tick(0);assert(eye_step==251&&eye_error==2);pos.valid=1;
 puts("PASS actual C: QR/slot mapping, task latch, 16B35 XY, reject reasons, actual base front, no blind fixed close, all five stations, real-height teaching, place base gate, no unilateral missing-job advance, periodic29");
 return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='eye_station_current_') as directory:
    tmp = Path(directory)
    for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:
        shutil.copy2(ROOT/'USER'/name, tmp/name)
    (tmp/'host.h').write_text(HEAD, encoding='utf-8')
    for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:
        (tmp/name).write_text('#include "host.h"\n', encoding='utf-8')
    (tmp/'test.c').write_text(MAIN, encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','-I',str(tmp),str(tmp/'test.c'),'-lm','-o',str(tmp/'test.exe')], check=True)
    subprocess.run([str(tmp/'test.exe')], check=True)
