"""Compile the production observer with read-only hardware stubs."""
from pathlib import Path
import shutil, subprocess, tempfile
D=Path(__file__).resolve().parents[1]
T=Path(tempfile.mkdtemp(prefix='agv-observe-host-'))
for n in ['agv_observe.c','agv_observe.h','agv_actions.h','action_localization.h','vision_cmd.h','vision_comm.h']:
    shutil.copy2(D/'USER'/n,T/n)
def put(name,text): (T/name).write_text(text,encoding='utf-8')
put('RCS_Pin_Mapping.h','#include <stdint.h>\ntypedef struct {void *USARTx,*GPIOx;unsigned Tx,Rx;} RCS_PIN_USART;\n')
put('coord_tf.h','''#ifndef COORD_H
#define COORD_H
typedef struct {float x,y,z;} Vec3;
Vec3 Cam_Vec_To_Base(Vec3);
#endif
''')
put('rcs.h','''#include <math.h>
#include <stdint.h>
float Get_Gyro_Z(void);
uint32_t RTOS_Get_RealTime_Us(void);
''')
put('mechanism_control.h','''#ifndef MECH_H
#define MECH_H
typedef struct {float Out_Angle,Now_Angle;} Motor_Ctrl_Node;
typedef struct {float Servo_angle;} ServoNode;
extern Motor_Ctrl_Node ext_motor,lift_motor;
extern ServoNode tray_servo,claw_servo,gimbal_servo;
extern float tray_tar,claw_tar,gimbal_tar,dbg_err;
float MotorNode_Get_Angle(Motor_Ctrl_Node*);
#endif
''')
put('test.c',r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "agv_observe.c"
volatile uint8_t act_kind,act_wait,act_tray_next,grab_test,p_st,st_st,back_st,dbg_hold_case,dbg_skip_align;
volatile float grab_yaw_dead=.1f,stack_dead=2,back_dead=2,back_yaw_dead=.3f,stack_tx,stack_ty,back_tx,back_ty;
volatile uint8_t place_align_count,place_align_ready=1;
volatile uint8_t vis_manual_en;
volatile float vis_manual_x,vis_manual_y,vis_manual_z,servo_target_x,servo_target_y;
volatile float servo_dead=5,servo_dir_x=1,servo_dir_y=1,ring_dir_x=1,ring_dir_y=1;
volatile float ring_sv_dead=3,yaw_limit=45,yaw_dead=.3f;
volatile float place_tx,place_ty;
volatile float place_yaw_limit=45,place_yaw_dead=.3f,back_yaw_limit=45;
volatile Vec3 obj_cam,ring_off;
volatile uint32_t obj_cnt,ring_cnt,obj_us,ring_us;
volatile float obj_yaw,ring_yaw;
volatile uint8_t obj_yaw_ok,ring_yaw_ok;
volatile uint16_t obj_target_index,ring_id;
Motor_Ctrl_Node ext_motor,lift_motor;
ServoNode tray_servo,claw_servo,gimbal_servo;
float tray_tar,claw_tar,gimbal_tar,dbg_err=20,loc_yaw;
volatile float servo_hold_yaw;
uint32_t clock_us=1000000,delay_left;
uint32_t RTOS_Get_RealTime_Us(void){return clock_us;}
float Action_Localization_GetYaw(void){return loc_yaw;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*m){return m->Now_Angle;}
uint32_t AgvAction_DelayLeftMs(void){return delay_left;}
Vec3 Cam_Vec_To_Base(Vec3 v){return v;}
float Action_Vision_Error(void){return hypotf((obj_cam.x-servo_target_x)*servo_dir_x,(obj_cam.y-servo_target_y)*servo_dir_y);}
int checks;
#define CHECK(v) do{checks++;if(!(v)){fprintf(stderr,"line%d: %s\n",__LINE__,#v);exit(1);}}while(0)
AgvObserve_State sample(void){AgvObserve_State s,last={0};int n=0;AgvObserve_Update();while(AgvObserve_Pop(&s)){last=s;n++;}CHECK(n);return last;}
int main(void){
 AgvObserve_State s;
 AgvObserve_Enable(1);s=sample();CHECK(s.kind==0&&s.stage==0);
 act_kind=AGV_ACT_PLACE;p_st=1;ring_cnt=1;ring_us=clock_us;ring_id=2;ring_yaw_ok=1;
 ring_off=(Vec3){4,0,0};ring_yaw=.6f;s=sample();
 CHECK(s.kind==2&&s.step==1&&s.stage==2);CHECK(s.reason==(OBS_XY|OBS_YAW));CHECK(fabsf(s.xy_mm-4)<.001f&&fabsf(s.yaw_deg-.6f)<.001f);
 clock_us+=1500000;ring_us=clock_us;s=sample();CHECK(s.step_ms==1500&&s.wait_ms==1500);
 clock_us+=100000;ring_us=clock_us;ring_off.x=0;s=sample();CHECK(s.reason==OBS_YAW&&s.wait_ms==0&&s.step_ms==1600);
 clock_us+=50000;ring_us=clock_us;ring_yaw=0;s=sample();CHECK(!s.reason&&s.yaw_mode==1);
 clock_us+=50000;ring_us=clock_us;place_yaw_dead=.8f;ring_yaw=.6f;s=sample();CHECK(!(s.reason&OBS_YAW)&&s.yaw_limit==place_yaw_dead);
 place_yaw_dead=.3f;ring_yaw=0;
 place_tx=4;place_ty=-8;ring_off=(Vec3){4,-8,0};clock_us+=50000;ring_us=clock_us;s=sample();CHECK(!(s.reason&OBS_XY)&&s.xy_mm==0);
 ring_off.x=8;clock_us+=50000;ring_us=clock_us;s=sample();CHECK((s.reason&OBS_XY)&&fabsf(s.xy_mm-4)<.001f);
 place_tx=place_ty=0;ring_off=(Vec3){0,0,0};
 clock_us+=50000;ring_us=clock_us;place_align_ready=0;s=sample();CHECK(s.reason&OBS_STABLE);place_align_ready=1;
 p_st=4;gimbal_tar=155;s=sample();CHECK(s.reason==OBS_GIMBAL&&s.step_ms==0);
 gimbal_servo.Servo_angle=155;clock_us+=50000;delay_left=1000;s=sample();
 CHECK(s.reason==OBS_DELAY&&s.delay_left_ms==1000);
 delay_left=0;clock_us+=50000;s=sample();CHECK(!s.reason);
 p_st=7;AgvObserve_Update();p_st=8;AgvObserve_Update();CHECK(AgvObserve_Pop(&s)&&s.step==7);CHECK(AgvObserve_Pop(&s)&&s.step==8);
 act_kind=AGV_ACT_GRAB;grab_test=2;obj_cnt=1;obj_us=clock_us;obj_cam=(Vec3){0,0,0};loc_yaw=.2f;
 s=sample();CHECK(s.reason==OBS_YAW&&s.yaw_mode==3&&s.yaw_deg<0);
 loc_yaw=NAN;clock_us+=50000;obj_us=clock_us;s=sample();CHECK(s.reason==OBS_LOC_YAW);
 loc_yaw=0;clock_us+=50000;obj_us=clock_us;s=sample();CHECK(s.reason==OBS_STABLE);
 act_kind=AGV_ACT_BACK;back_st=2;clock_us+=500001;s=sample();CHECK(s.reason&OBS_VISION);
 obj_us=clock_us;obj_cam.x=10;servo_dir_x=0;clock_us+=50000;s=sample();CHECK(s.xy_mm==0);servo_dir_x=1;
 /* Grab return does not report gimbal as a blocker, even when the axes are still settling. */
 act_kind=AGV_ACT_GRAB;grab_test=15;gimbal_tar=170;gimbal_servo.Servo_angle=33;
 s=sample();CHECK(s.reason==0);
 grab_test=0;ext_motor.Out_Angle=100;ext_motor.Now_Angle=0;s=sample();CHECK(s.reason==OBS_EXT);
 gimbal_servo.Servo_angle=gimbal_tar;
 /* Back Case14 turns during retraction. The common tail still waits for both axes. */
 act_kind=AGV_ACT_BACK;back_st=14;ext_motor.Out_Angle=100;lift_motor.Out_Angle=100;
 ext_motor.Now_Angle=0;lift_motor.Now_Angle=0;s=sample();CHECK(s.reason==0);
 back_st=0;s=sample();CHECK(s.stage==3&&s.reason==(OBS_EXT|OBS_LIFT));
 ext_motor.Now_Angle=100;clock_us+=50000;s=sample();CHECK(s.reason==OBS_LIFT);
 ext_motor.Out_Angle=ext_motor.Now_Angle=0;
 act_kind=AGV_ACT_PLACE;p_st=0;tray_tar=40;lift_motor.Out_Angle=100;s=sample();CHECK(s.stage==3&&s.reason==(OBS_TRAY|OBS_LIFT));
 act_wait=1;s=sample();CHECK(s.stage==1&&s.reason==OBS_TRAY);
 act_wait=0;p_st=9;lift_motor.Now_Angle=100;tray_servo.Servo_angle=40;delay_left=50;s=sample();CHECK(s.reason==OBS_DELAY&&s.delay_left_ms==50);
 dbg_hold_case=9;clock_us+=50000;s=sample();CHECK(s.reason&OBS_FREEZE);dbg_hold_case=0;
 float before_ext=ext_motor.Out_Angle,before_lift=lift_motor.Out_Angle,before_tray=tray_tar;
 for(int i=0;i<80;i++){p_st=(uint8_t)(i%11+1);AgvObserve_Update();}
 CHECK(observe_queue_drops>0);CHECK(ext_motor.Out_Angle==before_ext&&lift_motor.Out_Angle==before_lift&&tray_tar==before_tray);
 AgvObserve_Enable(0);AgvObserve_Update();CHECK(!AgvObserve_Pop(&s));
 AgvObserve_Enable(1);sample();AgvObserve_Update();CHECK(!AgvObserve_Pop(&s));
 clock_us+=100000;AgvObserve_Enable(1);s=sample();CHECK(s.step_ms==100);
 printf("PASS: %d observer checks: four FSMs, XY/yaw, stale vision, mechanical waits, delays, tail, step timers, queue overflow, no actuator mutation\n",checks);
}
''')
exe=T/'test.exe'
build=subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra',str(T/'test.c'),'-lm','-o',str(exe)],capture_output=True,text=True,encoding='utf-8',errors='replace')
print(build.stdout,build.stderr)
if build.returncode:raise SystemExit(build.returncode)
run=subprocess.run([str(exe)],capture_output=True,text=True)
print(run.stdout,run.stderr)
raise SystemExit(run.returncode)
