"""Verify the production gimbal wait gates and the full four action sequences."""
from pathlib import Path
import ast
root=Path(__file__).resolve().parents[1];path=root/'tests/check_vision_commands_host.py'
source=path.read_text(encoding='utf-8')
gyro=(root/'USER/action_heading.h').exists()
if gyro:source=source.replace("['mcu_heartbeat.h','agv_observe.h'", "['action_heading.h','mcu_heartbeat.h','agv_observe.h'")
tree=ast.parse(source)
main=r'''
enum { EXPECTED_GIMBAL_WAIT_MS = 650 };
static volatile uint8_t *prepare(uint8_t kind,uint8_t step,float target)
{
 reset();CHECK(AgvAction_Start(kind,1));follow();
 volatile uint8_t *state=kind==AGV_ACT_GRAB?&grab_test:kind==AGV_ACT_BACK?&back_st:kind==AGV_ACT_PLACE?&p_st:&st_st;
 *state=step;
 gimbal_tar=target;
 gimbal_servo.Servo_angle=target+10;
 ext_motor.Now_Angle=ext_motor.Out_Angle=70;
 lift_motor.Now_Angle=lift_motor.Out_Angle=20;
 return state;
}
static void check_wait(uint8_t kind,uint8_t step,uint8_t next,float target)
{
 volatile uint8_t *state=prepare(kind,step,target);
 int before43=tx43;
 clock_us+=2000000;AgvAction_Update();
 CHECK(*state==step&&lift_motor.Out_Angle==20&&AgvAction_DelayLeftMs()==0&&tx43==before43);
 gimbal_servo.Servo_angle=target;AgvAction_Update();CHECK(AgvAction_DelayLeftMs()==EXPECTED_GIMBAL_WAIT_MS);
 clock_us+=(EXPECTED_GIMBAL_WAIT_MS-1)*1000U;AgvAction_Update();
 CHECK(*state==step&&AgvAction_DelayLeftMs()==1&&tx43==before43);
 CHECK(ext_motor.Out_Angle==70&&lift_motor.Out_Angle==20);
 gimbal_servo.Servo_angle=target+0.5f;AgvAction_Update();
 CHECK(*state==step&&AgvAction_DelayLeftMs()==0);
 gimbal_servo.Servo_angle=target;AgvAction_Update();CHECK(AgvAction_DelayLeftMs()==EXPECTED_GIMBAL_WAIT_MS);
 clock_us+=EXPECTED_GIMBAL_WAIT_MS*1000U;AgvAction_Update();
 CHECK(*state==next&&AgvAction_DelayLeftMs()==0);
 if(next)CHECK(lift_motor.Out_Angle!=20&&tx43==before43);
 else CHECK(tx43==before43+1);
}
static void check_grab_return(void)
{
 reset();mis_debug_action=AGV_ACT_GRAB;mis_debug_visual_start=1;AgvMission_Update();
 vision(0x33,1);AgvMission_Update();CHECK(act_kind==AGV_ACT_GRAB&&act_slot==1);
 grab_test=14;claw_tar=claw_servo.Servo_angle=grab_claw_release;
 gimbal_tar=gimbal_servo.Servo_angle=33;
 ext_motor.Out_Angle=70;ext_motor.Now_Angle=0;
 int before43=tx43;
 AgvMission_Update();CHECK(grab_test==14&&gimbal_tar==33&&tx43==before43);
 ext_motor.Now_Angle=ext_motor.Out_Angle;lift_motor.Now_Angle=lift_motor.Out_Angle;
 AgvMission_Update();CHECK(grab_test==15&&gimbal_tar==grab_home_gim&&gimbal_servo.Servo_angle==33);
 lift_motor.Now_Angle=lift_motor.Out_Angle-dbg_err-1;
 AgvMission_Update();CHECK(grab_test==0&&act_kind==AGV_ACT_GRAB&&tx43==before43);
 lift_motor.Now_Angle=lift_motor.Out_Angle;
 AgvMission_Update();CHECK(act_kind==0&&tx43==before43+1&&!AgvAction_Settled());
 AgvMission_Update();CHECK(mis_count==1&&act_kind==0);
 vision(0x33,1);AgvMission_Update();CHECK(!act_kind&&mis_wait==9);
 gimbal_servo.Servo_angle=100;vision(0x33,2);
 CHECK(obj_gimbal_angle==100);
 gimbal_servo.Servo_angle=120;
 AgvMission_Update();CHECK(act_kind==AGV_ACT_GRAB&&act_slot==2&&obj_gimbal_angle==100);
 lift_motor.Now_Angle=lift_motor.Out_Angle-dbg_err-1;
 AgvMission_Update();CHECK(grab_test==1&&claw_tar==grab_claw_release);
 lift_motor.Now_Angle=lift_motor.Out_Angle;AgvMission_Update();CHECK(grab_test==2);
 align_reached=0;int before_align=align_calls;AgvMission_Update();
 CHECK(grab_test==2&&align_calls==before_align+1&&gimbal_servo.Servo_angle==120&&tx43==before43+1);
 grab_test=5;ext_motor.Now_Angle=ext_motor.Out_Angle-dbg_err-1;
 AgvMission_Update();CHECK(grab_test==5&&claw_tar==grab_claw_open);
 ext_motor.Now_Angle=ext_motor.Out_Angle;
 AgvMission_Update();CHECK(grab_test==6&&claw_tar==grab_claw_close);
}
int main(void)
{
 RCS_PIN_USART port={(void*)1,0,0,0};Vision_Comm_Init(port);
 CHECK(grab_home_gim==170&&gimbal_soft_wait_ms==EXPECTED_GIMBAL_WAIT_MS);
 CHECK(grab_claw_open==30&&grab_claw_close==5&&grab_claw_release==80);
 CHECK(place_claw_open==80&&place_claw_close==5&&place_claw_release==80);
 CHECK(stack_claw_open==80&&stack_claw_close==5&&stack_claw_release==80);
 CHECK(back_claw_open==30&&back_claw_close==5&&back_claw_release==80);
 check_wait(AGV_ACT_GRAB,9,10,grab_place_gim);
 check_grab_return();
 check_wait(AGV_ACT_BACK,9,10,back_place_gim);
 check_wait(AGV_ACT_BACK,15,0,back_home_gim);
 check_wait(AGV_ACT_PLACE,4,5,place_pick_gim);
 check_wait(AGV_ACT_PLACE,8,9,place_place_gim);
 reset();CHECK(AgvAction_Start(AGV_ACT_STACK,1));follow();
 st_st=3;claw_tar=30;gimbal_tar=stack_place_gim;
 AgvAction_Stack();CHECK(st_st==4&&claw_tar==80&&gimbal_tar==stack_pick_gim);
 check_wait(AGV_ACT_STACK,4,5,stack_pick_gim);
 check_wait(AGV_ACT_STACK,8,9,stack_place_gim);

 /* When the gimbal wait has elapsed, the tray-pick step still waits for the axes. */
 prepare(AGV_ACT_PLACE,4,place_pick_gim);
 lift_motor.Now_Angle=lift_motor.Out_Angle-dbg_err-1;
 gimbal_servo.Servo_angle=gimbal_tar;AgvAction_Update();
 clock_us+=EXPECTED_GIMBAL_WAIT_MS*1000U;AgvAction_Update();CHECK(p_st==4&&AgvAction_DelayLeftMs()==0);
 lift_motor.Now_Angle=lift_motor.Out_Angle;AgvAction_Update();CHECK(p_st==5);

 /* Adjusting the target restarts the wait, including across the microsecond-counter wrap. */
 prepare(AGV_ACT_GRAB,9,grab_place_gim);clock_us=UINT32_MAX-10000U;
 gimbal_servo.Servo_angle=gimbal_tar;AgvAction_Update();
 clock_us+=100000;AgvAction_Update();CHECK(grab_test==9&&AgvAction_DelayLeftMs()==EXPECTED_GIMBAL_WAIT_MS-100);
 gimbal_tar+=1;gimbal_servo.Servo_angle=gimbal_tar;AgvAction_Update();
 CHECK(grab_test==9&&AgvAction_DelayLeftMs()==EXPECTED_GIMBAL_WAIT_MS);
 gimbal_soft_wait_ms=0;AgvAction_Update();CHECK(grab_test==10);
 gimbal_soft_wait_ms=EXPECTED_GIMBAL_WAIT_MS;
 for(uint8_t k=1;k<=4;k++){reset();run_action(k);}
 printf("PASS: %d checks; 7 gimbal waits, grab return overlap, current-frame angle, axis gates and 0x43 timing\n",checks);
}
'''
for node in ast.walk(tree):
 if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='put' and node.args and isinstance(node.args[0],ast.Constant) and node.args[0].value=='test.c':
  prefix=node.args[1].value.split('int main(void){',1)[0]
  if gyro:prefix=prefix.replace('#include "agv_actions.c"','float ActionHeading_GetYaw(void){return 0;}\n#include "agv_actions.c"')
  node.args[1]=ast.Constant(prefix+main)
ast.fix_missing_locations(tree)
exec(compile(tree,str(path),'exec'),dict(__file__=str(path),__name__='__main__'))
