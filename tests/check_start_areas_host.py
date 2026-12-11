"""Run the real profile module and navigation with mocked hardware only."""
from pathlib import Path
import ast
import subprocess
root=Path(__file__).resolve().parents[1];path=root/'tests/check_navigation_host.py'
source=path.read_text(encoding='utf-8').replace('#define USART2_MAP 0','#define USART1_MAP 0\n#define USART2_MAP 0')
source=source.replace("['agv_navigation.c'", "['agv_route_profiles.c','agv_route_profiles.h','agv_mission.h','agv_navigation.c'")
gyro=(root/'USER/action_heading.h').exists()
if gyro:source=source.replace("['agv_route_profiles.c'", "['action_heading.h','agv_route_profiles.c'")
tree=ast.parse(source)
main=r'''
volatile uint8_t act_kind,mis_nav_running,mis_stop,mis_phase,base_rel_active,ring_shift_state;
#include "agv_route_profiles.c"
int main(int argc,char **argv){
 (void)argv;
 if(argc>1){
  map();qr_point=(Action_Pose){321,654,0};qr_point_route=(AgvNav_Setting){NAV_XY,1};
  nav_start_area2.points[0].target=(Action_Pose){-987,432,90};
  nav_start_area2.points[0].route=(AgvNav_Setting){NAV_YX,1};
  nav_start_area_boot=2;AgvRouteProfiles_Init();
  CHECK(nav_start_area==2&&qr_point.x==-987&&qr_point_route.order==NAV_YX);
  nav_area_request=1;nav_area_cmd=1;AgvRouteProfiles_Update();
  CHECK(nav_start_area==1&&qr_point.x==321&&qr_point.y==654&&qr_point_route.ready==1);
  printf("PASS: boot-area2 loads compiled table and retains area1 for switching back\n");return 0;
 }
 map();qr_point=(Action_Pose){123,456,17};qr_point_route=(AgvNav_Setting){NAV_YX,1};
 start_point=(Action_Pose){-31,27,0};raw_exit_1=(Action_Pose){11,22,33};
 raw_exit_1_route=(AgvNav_Setting){NAV_YX,1};field_lookahead_s=.4f;field_warn_only=0;
 nav_start_area_boot=1;
 nav_start_area2=(AgvRouteProfile){0};
 AgvRouteProfiles_Init();CHECK(nav_start_area==1&&qr_point.x==123);
 action_localization_pose=(Action_Pose){913,725,38};uint32_t rx=gps_action_rx_count;
 nav_area_request=2;nav_area_cmd=1;AgvRouteProfiles_Update();
 CHECK(nav_start_area==2&&nav_area_result==1&&nav_area_seq==1&&!nav_area_cmd);
 for(uint8_t i=0;i<AGV_NAV_POINT_COUNT;i++)CHECK(nav_points[i].setting->ready==0);
 CHECK(!field_outer.ready&&!field_axes_confirmed&&!raw_exit_1_route.ready);
 CHECK(action_localization_pose.x==913&&action_localization_pose.y==725&&action_localization_pose.yaw==38&&gps_action_rx_count==rx);
 CHECK(!AgvNav_Run(1,200,2)&&nav_fault==1); /* Blank profile cannot start at zero. */
 qr_point=(Action_Pose){-222,333,91};qr_point_route=(AgvNav_Setting){NAV_XY,1};
 start_point=(Action_Pose){-7,9,90};raw_exit_1=(Action_Pose){44,55,66};raw_exit_1_route=(AgvNav_Setting){NAV_XY,1};
 field_outer=(AgvField_Rect){-3000,100,-100,3000,1};
 field_blocks[0]=(AgvField_Rect){-1500,-1400,900,1000,1};
 field_reverse_x=1;field_axes_confirmed=1;field_lookahead_s=.6f;field_warn_only=1;
 AgvNav_CheckAxes();
 nav_area_request=1;nav_area_cmd=1;AgvRouteProfiles_Update();
 CHECK(nav_start_area==1&&qr_point.x==123&&qr_point.y==456&&start_point.x==-31);
 CHECK(raw_exit_1.x==11&&raw_exit_1.y==22&&fabsf(field_lookahead_s-.4f)<.0001f&&field_warn_only==0);
 CHECK(field_axes_confirmed==1&&!AgvNav_CheckAxes()&&qr_point_route.ready==1);
 for(int mode=0;mode<6;mode++){
  mis_nav_running=mis_phase=mis_stop=act_kind=base_rel_active=ring_shift_state=0;
  if(mode==0)mis_nav_running=1;
  if(mode==1)mis_phase=1;
  if(mode==2)mis_phase=2;
  if(mode==3)act_kind=2;
  if(mode==4)base_rel_active=1;
  if(mode==5)ring_shift_state=1;
  nav_area_request=2;nav_area_cmd=1;AgvRouteProfiles_Update();
  CHECK(nav_area_result==2&&nav_start_area==1&&qr_point.x==123&&!nav_area_cmd);
 }
 mis_nav_running=act_kind=base_rel_active=ring_shift_state=0;mis_phase=4;mis_stop=1;
 nav_area_request=2;nav_area_cmd=1;AgvRouteProfiles_Update();
 CHECK(nav_start_area==2&&qr_point.x==-222&&start_point.x==-7&&start_point.y==9);
 CHECK(raw_exit_1.x==44&&field_outer.x_min==-3000&&field_blocks[0].x_min==-1500);
 CHECK(field_reverse_x==1&&field_axes_confirmed==1&&fabsf(field_lookahead_s-.6f)<.0001f);
 CHECK(!AgvNav_CheckAxes()&&qr_point_route.ready==1); /* Bank axes differ legitimately. */
 field_reverse_x=0;CHECK(AgvNav_CheckAxes()&&!qr_point_route.ready&&!field_axes_confirmed);
 nav_area_request=1;nav_area_cmd=1;AgvRouteProfiles_Update();
 CHECK(nav_start_area==1&&qr_point_route.ready==1&&field_axes_confirmed==1);
 uint32_t seq=nav_area_seq;nav_area_request=3;nav_area_cmd=1;AgvRouteProfiles_Update();
 CHECK(nav_area_result==3&&nav_start_area==1&&nav_area_seq==seq+1);
 printf("PASS: %d profile checks; independent routes/map/axes; busy refusal; blank-route refusal; pose untouched\n",checks);
}
'''
for node in ast.walk(tree):
 if isinstance(node,ast.Call) and isinstance(node.func,ast.Name) and node.func.id=='put' and node.args and isinstance(node.args[0],ast.Constant) and node.args[0].value=='test.c':
  prefix=node.args[1].value.split('int main(void){',1)[0]
  if gyro:prefix=prefix.replace('#include "action_localization.c"','float ActionHeading_GetYaw(void){return 0;}\n#include "action_localization.c"')
  node.args[1]=ast.Constant(prefix+main)
ast.fix_missing_locations(tree)
scope=dict(__file__=str(path),__name__='__main__')
try:exec(compile(tree,str(path),'exec'),scope)
except SystemExit as result:
 if result.code:raise
boot=subprocess.run([str(scope['exe']),'boot2'],capture_output=True,text=True)
print(boot.stdout,boot.stderr)
raise SystemExit(boot.returncode)
