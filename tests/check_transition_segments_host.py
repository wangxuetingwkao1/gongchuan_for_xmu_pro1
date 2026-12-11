"""Actual C navigation segment composition and independent area banks; hardware is stubbed."""
from pathlib import Path
import ast
root=Path(__file__).resolve().parents[1]
path=root/'tests/check_navigation_host.py'
source=path.read_text(encoding='utf-8').replace('#define USART2_MAP 0','#define USART1_MAP 0\n#define USART2_MAP 0')
source=source.replace("['agv_navigation.c'", "['agv_route_profiles.c','agv_route_profiles.h','agv_mission.h','agv_navigation.c'")
gyro=(root/'USER/action_heading.h').exists()
if gyro:source=source.replace("['agv_route_profiles.c'", "['action_heading.h','agv_route_profiles.c'")
tree=ast.parse(source)
main=r'''
volatile uint8_t act_kind,mis_nav_running,mis_stop,mis_phase,base_rel_active,ring_shift_state;
#include "agv_route_profiles.c"
static void select_area(uint8_t area){
 AgvNav_Reset();mis_nav_running=mis_phase=act_kind=base_rel_active=ring_shift_state=0;
 nav_area_request=area;nav_area_cmd=1;AgvRouteProfiles_Update();CHECK(nav_start_area==area);
}
int main(void){
 nav_start_area_boot=1;AgvRouteProfiles_Init();nav_turn_first=0;
 const uint8_t transitions[]={AGV_NAV_RAW_TRANSITION_1,AGV_NAV_RAW_TRANSITION_2};
 for(uint8_t area=1;area<=2;area++){
  select_area(area);map();field_guard_enabled=0;
  for(int round=0;round<2;round++){
   uint8_t point=transitions[round];
   Action_Pose raw=AgvNav_Get_Target(point-1),mid=AgvNav_Get_Target(point);
   Action_Pose rough=AgvNav_Get_Target(point+1);
   CHECK(nav_points[point-1].setting->ready&NAV_TARGET_READY);
   CHECK(nav_points[point-1].setting->order==NAV_YX&&nav_points[point].setting->order==NAV_XY);
   CHECK(fabsf(mid.x-(raw.x+rough.x)/2)<.002f&&mid.y==raw.y&&mid.yaw==rough.yaw);
   /* Use a lateral departure offset so the first Y leg cannot be skipped. */
   AgvNav_Reset();action_localization_pose=(Action_Pose){raw.x,raw.y+37,0};fresh();
   CHECK(!AgvNav_Run(point,200,2)&&!nav_fault);
   CHECK(nav_phase==5&&nav_stage==1&&nav_turning&&vx==0&&vy==0&&fabsf(w)>1);
   CHECK(nav_command_x==raw.x&&nav_command_y==mid.y&&nav_command_yaw==rough.yaw);
   action_localization_pose.yaw=rough.yaw;
   for(int i=0;i<ACTION_ARRIVE_CNT;i++){
    fresh();CHECK(!AgvNav_Run(point,200,2)&&vx==0&&vy==0);
   }
   fresh();CHECK(!AgvNav_Run(point,200,2)&&nav_phase==1&&!nav_turning);
   CHECK(fabsf(vx)<.001f&&fabsf(vy)>1);
   action_localization_pose.y=mid.y;fresh();
   CHECK(!AgvNav_Run(point,200,2)&&nav_phase==2);
   CHECK(nav_command_x==mid.x&&nav_command_y==mid.y&&fabsf(vx)>1&&fabsf(vy)<.001f);
   action_localization_pose=mid;
   int arrived=0;
   for(int i=0;i<40&&!arrived;i++){fresh();arrived=AgvNav_Run(point,200,2);}
   CHECK(arrived&&nav_phase==4);

   AgvNav_Reset();fresh();CHECK(!AgvNav_Run(point+1,200,2)&&!nav_fault);
   CHECK(!nav_stage&&!nav_turning&&nav_phase==1);
   CHECK(nav_command_x==rough.x&&nav_command_y==mid.y&&nav_command_yaw==rough.yaw);
   action_localization_pose.x=rough.x;fresh();
   CHECK(!AgvNav_Run(point+1,200,2)&&nav_phase==2&&nav_command_y==rough.y);
   /* A changed rough-point yaw is used in the next transition, across edit/readback. */
   nav_points[point].target->yaw=176;
   nav_edit_point=point;nav_edit_kind=0;nav_edit_cmd=1;AgvNav_Edit(0);
   CHECK(nav_edit_yaw==176&&AgvNav_Get_Target(point).yaw==176);
   nav_points[point].target->yaw=rough.yaw;
  }
 }
 printf("PASS: %d transition checks; both start areas and rounds; midpoint, linked yaw, turn then YX, then XY\n",checks);
}
'''
for node in ast.walk(tree):
 if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='put' and node.args and isinstance(node.args[0],ast.Constant) and node.args[0].value=='test.c':
  prefix=node.args[1].value.split('int main(void){',1)[0]
  if gyro:prefix=prefix.replace('#include "action_localization.c"','float ActionHeading_GetYaw(void){return 0;}\n#include "action_localization.c"')
  node.args[1]=ast.Constant(prefix+main)
ast.fix_missing_locations(tree)
exec(compile(tree,str(path),'exec'),dict(__file__=str(path),__name__='__main__'))
