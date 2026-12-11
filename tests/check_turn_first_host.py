"""Exercise real navigation: rotate before moving, latch once per target yaw."""
from pathlib import Path
import ast

root = Path(__file__).resolve().parents[1]
path = root / 'tests/check_navigation_host.py'
source = path.read_text(encoding='utf-8')
gyro = (root / 'USER/action_heading.h').exists()
if gyro:
    source = source.replace("['agv_navigation.c'", "['action_heading.h','agv_navigation.c'")
tree = ast.parse(source)
main = r'''
int main(void){
 CHECK(nav_turn_first==1);
 map();field_guard_enabled=0;
 qr_point=(Action_Pose){100,100,90};qr_point_route=(AgvNav_Setting){NAV_XY,1};
 action_localization_pose=(Action_Pose){0,0,0};AgvNav_Reset();
 CHECK(!AgvNav_Run(1,500,2));
 CHECK(nav_phase==5&&nav_turning==1&&vx==0&&vy==0&&fabsf(w-2)<.001f);
 /* The arrival debounce cannot leak any translation, even with live XY drift. */
 action_localization_pose=(Action_Pose){3,-2,89.8f};
 for(int i=0;i<ACTION_ARRIVE_CNT;i++){
  fresh();CHECK(!AgvNav_Run(1,500,2));CHECK(vx==0&&vy==0);
 }
 CHECK(nav_turning==0);
 fresh();CHECK(!AgvNav_Run(1,500,2));CHECK(nav_phase==1&&fabsf(vx)+fabsf(vy)>1);
 /* Small heading drift while travelling stays in translation + heading hold. */
 action_localization_pose.yaw=85;fresh();AgvNav_Run(1,500,2);
 CHECK(nav_phase==1&&nav_turning==0&&fabsf(vx)+fabsf(vy)>1&&w>0);
 /* Same-yaw axis corner never starts another stationary turn. */
 action_localization_pose=(Action_Pose){100,0,85};fresh();AgvNav_Run(1,500,2);
 CHECK(nav_axis==1&&nav_phase==2&&nav_turning==0&&fabsf(vx)+fabsf(vy)>1);
 action_localization_pose=(Action_Pose){100,100,85};
 for(int i=0;i<20;i++){fresh();CHECK(!AgvNav_Run(1,500,2));CHECK(vx==0&&vy==0&&w>0);}
 action_localization_pose.yaw=90;int done=0;
 for(int i=0;i<40&&!done;i++){fresh();done=AgvNav_Run(1,500,2);}
 CHECK(done&&nav_phase==4&&vx==0&&vy==0&&w==0);
 /* Reset and a zero-length first axis still rotate first. */
 qr_point=(Action_Pose){0,1000,180};action_localization_pose=(Action_Pose){0,0,0};AgvNav_Reset();
 fresh();CHECK(!AgvNav_Run(1,500,2));CHECK(nav_axis==1&&nav_phase==5&&vx==0&&vy==0&&w==2);
 AgvNav_Reset();CHECK(nav_turning==0);
 /* The retained mode 0 really does command translation and yaw together. */
 nav_turn_first=0;fresh();AgvNav_Run(1,500,2);
 CHECK(nav_phase==2&&nav_turning==0&&fabsf(vy)>1&&w==2);
 /* Full closed loop through the transition and coarse point at the same yaw. */
 nav_turn_first=1;process_1=(Action_Pose){-1200,300,180};process_1_route=(AgvNav_Setting){NAV_XY,1};
 raw_exit_1=(Action_Pose){-600,100,90};raw_exit_1_route=(AgvNav_Setting){NAV_YX,1};
 action_localization_pose=(Action_Pose){0,0,0};AgvNav_Reset();done=0;
 int turn_samples=0,move_samples=0;
 uint8_t point=AGV_NAV_RAW_TRANSITION_1;
 for(int i=0;i<12000&&!done;i++){
  fresh();done=AgvNav_Run(point,500,2);CHECK(!nav_fault&&fabsf(w)<=2.001f);
  if(done&&point==AGV_NAV_RAW_TRANSITION_1){point++;AgvNav_Reset();done=0;}
  if(nav_phase==5){
   CHECK(vx==0&&vy==0);turn_samples++;
   CHECK(nav_command_yaw==180);
  }else if(fabsf(vx)+fabsf(vy)>1)move_samples++;
  float r=action_localization_pose.yaw*DEG2RAD;
  action_localization_pose.x-=(cosf(r)*vx-sinf(r)*vy)*.005f;
  action_localization_pose.y-=(sinf(r)*vx+cosf(r)*vy)*.005f;
  action_localization_pose.yaw+=w*.005f*57.2957795f;
 }
 CHECK(done&&point==4&&turn_samples>100&&move_samples>100);
 CHECK(fabsf(action_localization_pose.x+1200)<=.5f&&fabsf(action_localization_pose.y-300)<=.5f);
 printf("PASS: %d turn-first checks; no XY during turn; 2rad/s cap; no corner/drift retrigger; final arrival and mode0 preserved\n",checks);
}
'''
for node in ast.walk(tree):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'put':
        if node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == 'test.c':
            prefix = node.args[1].value.split('int main(void){', 1)[0]
            if gyro:
                prefix = prefix.replace('#include "action_localization.c"', 'float ActionHeading_GetYaw(void){return 0;}\n#include "action_localization.c"')
            node.args[1] = ast.Constant(prefix + main)
ast.fix_missing_locations(tree)
exec(compile(tree, str(path), 'exec'), dict(__file__=str(path), __name__='__main__'))
