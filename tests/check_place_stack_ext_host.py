"""Exercise both real Case8 paths and their independent target conversions."""
from pathlib import Path
import ast
root=Path(__file__).resolve().parents[1];path=root/'tests/check_vision_commands_host.py'
source=path.read_text(encoding='utf-8');gyro=(root/'USER/action_heading.h').exists()
if gyro:source=source.replace("['mcu_heartbeat.h','agv_observe.h'", "['action_heading.h','mcu_heartbeat.h','agv_observe.h'")
tree=ast.parse(source)
main=r'''
static void check_extend(uint8_t kind, float target_angle)
{
 reset();
 CHECK(AgvAction_Start(kind,1));
 if(kind==AGV_ACT_PLACE){
  p_st=8;
  gimbal_tar=gimbal_servo.Servo_angle=place_place_gim;
  claw_tar=claw_servo.Servo_angle=place_claw_close;
  AgvAction_Place();CHECK(p_st==8);
  clock_us+=(uint32_t)(gimbal_soft_wait_ms*1000.0f);AgvAction_Place();CHECK(p_st==9);
 }else{
  st_st=8;
  gimbal_tar=gimbal_servo.Servo_angle=stack_place_gim;
  claw_tar=claw_servo.Servo_angle=stack_claw_close;
  AgvAction_Stack();CHECK(st_st==8);
  clock_us+=(uint32_t)(gimbal_soft_wait_ms*1000.0f);AgvAction_Stack();CHECK(st_st==9);
 }
 CHECK(ext_motor.Out_Angle==target_angle);
}
int main(void){
 RCS_PIN_USART port={(void*)1,0,0,0};Vision_Comm_Init(port);
 place_ext_mm=115;stack_ext_mm=95; /* Fixed test scenario, independent of onsite defaults. */
 ext_k=.5f;ext_dir=-1;
 check_extend(AGV_ACT_PLACE,-230);
 place_ext_mm=130;
 check_extend(AGV_ACT_STACK,-190); /* place edit cannot move the stacking target */
 stack_ext_mm=80;place_ext_mm=115;
 check_extend(AGV_ACT_PLACE,-230); /* stack edit cannot move the placement target */
 check_extend(AGV_ACT_STACK,-160);
 ext_dir=1;
 check_extend(AGV_ACT_PLACE,230);
 printf("PASS: %d independent place/stack Case8 targets; scale/sign and runtime edits isolated\n",checks);
}
'''
for node in ast.walk(tree):
    if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='put':
        if node.args and isinstance(node.args[0],ast.Constant) and node.args[0].value=='test.c':
            code=node.args[1].value.split('int main(void){',1)[0]
            if gyro:code=code.replace('#include "agv_actions.c"','float ActionHeading_GetYaw(void){return 0;}\n#include "agv_actions.c"')
            node.args[1]=ast.Constant(code+main)
ast.fix_missing_locations(tree)
exec(compile(tree,str(path),'exec'),dict(__file__=str(path),__name__='__main__'))
