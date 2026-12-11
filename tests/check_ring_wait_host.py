"""Production 0x23 queuing and field-policy integration, no hardware IO."""
from pathlib import Path
import ast
root=Path(__file__).resolve().parents[1]
path=root/'tests/check_vision_commands_host.py'
source=path.read_text(encoding='utf-8');gyro=(root/'USER/action_heading.h').exists()
if gyro:source=source.replace("['mcu_heartbeat.h','agv_observe.h'", "['action_heading.h','mcu_heartbeat.h','agv_observe.h'")
tree=ast.parse(source)
main=r'''
static void zone3(void){
 reset();path_ok=1;map_ready=1;field_warn_only=0;field_guard_enabled=1;
 mis_debug_station=3;mis_debug_enter=2;AgvMission_Update();follow();
 action_localization_pose=(Action_Pose){100,1000,180};
}
int main(void){
 RCS_PIN_USART port={(void*)1,0,0,0};Vision_Comm_Init(port);zone3();
 uint8_t data[6]={0,0,210,0,7,121};
 CHECK(AgvAction_Start(AGV_ACT_PLACE,1));action_is_mission=1;dbg_hold_case=5;
 for(int i=0;i<600&&p_st!=5;i++){ring_cnt++;ring_us=clock_us;AgvMission_Update();follow();}
 CHECK(p_st==5&&!s_announced);int old43=tx43;uint32_t completed=act_done_count;
 frame(0x23,data,6,0);VisCmd_Update();CHECK(ring_shift_state==1&&Ring_Shift_Active()&&ring_shift_wait_cause==2);
 frame(0x23,data,6,0);VisCmd_Update();CHECK(last24[1]==1&&ring_shift_id==121);
 float held_ext=ext_motor.Out_Angle,held_lift=lift_motor.Out_Angle;
 clock_us+=10000000U;gps_action_rx_us=clock_us;AgvMission_Update();pump_tx();
 CHECK(ring_shift_state==1&&!shift_failed&&ring_shift_wait_ms>=10000&&act_kind==AGV_ACT_PLACE&&tx43==old43);
 CHECK(ext_motor.Out_Angle==held_ext&&lift_motor.Out_Angle==held_lift);
 /* A conflicting duplicate cannot replace the saved move. */
 data[2]=220;frame(0x23,data,6,0);VisCmd_Update();CHECK(last24[1]==4&&last24[2]==7&&shift_payload[2]==210);data[2]=210;
 dbg_hold_case=0;
 /* Two turns remain after Case 5, each waiting up to the panel maximum of 2000 ms. */
 for(int i=0;i<1000&&ring_shift_state==1;i++){AgvMission_Update();follow();}
 CHECK(ring_shift_state==2&&act_kind==0&&act_done_count==completed+1&&tx43==old43+1);
 CHECK(ring_shift_target_x==100&&ring_shift_target_y==1210&&mis_count==1);
 action_localization_pose.y=1100;frame(0x23,data,6,0);VisCmd_Update();CHECK(ring_shift_target_y==1210);
 action_localization_pose.y=1210;
 for(int i=0;i<8&&ring_shift_state==2;i++){clock_us+=50000;follow();AgvMission_Update();}
 CHECK(ring_shift_state==3&&!shift_failed&&tx43==old43+1&&mis_count==1);
 frame(0x23,data,6,0);VisCmd_Update();CHECK(last24[1]==3&&ring_shift_target_y==1210);
 /* No localization before launch is another wait, with the payload preserved. */
 zone3();data[5]=122;gps_action_rx_count=0;frame(0x23,data,6,0);VisCmd_Update();AgvMission_Update();
 CHECK(ring_shift_state==1&&ring_shift_wait_cause==4&&!shift_failed);
 clock_us+=10000000;AgvMission_Update();CHECK(ring_shift_state==1&&ring_shift_wait_ms>=10000);
 follow();AgvMission_Update();CHECK(ring_shift_state==2&&ring_shift_target_y==1210);
 mis_reset=1;AgvMission_Update();CHECK(ring_shift_state==6&&!Ring_Shift_Active());
 /* Reproduce an uncalibrated area2 map: warning-only policy must match navigation. */
 zone3();map_ready=0;path_ok=0;field_fault=1;field_warn_only=1;data[5]=123;
 frame(0x23,data,6,0);VisCmd_Update();AgvMission_Update();CHECK(ring_shift_state==2&&!shift_failed);
 AgvMission_Update();CHECK(ring_shift_state==2);
 /* Disabled geometry has the same meaning for navigation and coarse moves. */
 zone3();map_ready=0;path_ok=0;field_guard_enabled=0;data[5]=124;
 frame(0x23,data,6,0);VisCmd_Update();AgvMission_Update();CHECK(ring_shift_state==2);
 /* Enforced path restrictions and lost localization during motion remain real failures. */
 zone3();path_ok=0;field_warn_only=0;data[5]=125;
 frame(0x23,data,6,0);VisCmd_Update();AgvMission_Update();CHECK(ring_shift_state==5&&ring_shift_reason==5&&shift_failed);
 zone3();data[5]=126;frame(0x23,data,6,0);VisCmd_Update();AgvMission_Update();CHECK(ring_shift_state==2);
 clock_us+=501000;AgvMission_Update();CHECK(ring_shift_state==5&&ring_shift_reason==4);
 /* H cancels a queued request instead of letting it run after a stop. */
 zone3();CHECK(AgvAction_Start(AGV_ACT_PLACE,1));data[5]=127;
 frame(0x23,data,6,0);VisCmd_Update();CHECK(ring_shift_state==1);
 AgvMission_Stop();CHECK(ring_shift_state==6&&ring_shift_reason==9&&!Ring_Shift_Active());
 printf("PASS: %d saved0x23 checks; full-action queue, >10s wait, original targets, idempotency, fresh-pose resume, warning/disabled/enforced map policies, motion fault and stop cancellation\n",checks);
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
