"""实际相对移动函数及新主循环调度块，验证启动、互斥、取消和结束。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / 'USER/agv_mission.c').read_text(encoding='utf-8')
loop = (ROOT / 'USER/UpctrlTask.c').read_text(encoding='utf-8')


def function(name):
    match = re.search(r'^(?:static )?(?:void|uint8_t) ' + name + r'\([^;]*?\)\s*\{', source, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]


HEAD = r'''
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <assert.h>
#define AGV_ACT_NONE 0
#define MECH_COLLECTION_ONLY 0
typedef struct {float x,y,yaw;} Action_Pose;
Action_Pose action_localization_pose={100,200,170};
uint8_t mech_cal_enabled,route_owned,eye_owned,act_kind,mis_nav_running,rel_active,mis_stop,route_estop;
uint8_t mis_next,mis_auto_nav,mis_debug_enter,mis_debug_start,mis_debug_visual_start;
uint8_t grab3_test,place_test,stack_test,back_test,eye_cmd,route_cmd,mis_phase;
uint8_t field_local_debug=7,field_guard_enabled,field_warn_only,ready=1,map_ready=1,path_safe=1,arrived;
static uint32_t now=10000;
uint8_t mis_reset;static int old_ticks;
static int moved,stopped,route_calls,eye_calls,cal_calls;
uint32_t RTOS_Get_RealTime_Us(void){return now;}
uint8_t MechCal_Owns(void){return mech_cal_enabled;}
uint8_t RouteExec_Owns(void){return route_owned||route_estop;}
uint8_t EyeStation_Owns(void){return eye_owned;}
uint8_t Action_Localization_Ready(void){return ready;}
void Action_Localization_ResetArrival(void){}
uint8_t Action_Localization_RelativeMoveTo(float x,float y,float yaw,float v,float w){
 assert(isfinite(x)&&isfinite(y)&&isfinite(yaw)&&v>0&&w>0);moved++;return arrived;
}
uint8_t AgvField_Ready(void){return map_ready;}
uint8_t AgvField_PathSafe(float a,float b,float c,float d,float e,float f){
 (void)a;(void)b;(void)c;(void)d;(void)e;(void)f;return path_safe;
}
void BaseMove_P2P(float x,float y,float z){assert(x==0&&y==0&&z==0);stopped++;}
uint8_t RouteExec_Update(void){route_calls++;return route_owned;}
uint8_t RouteExec_HasWork(void){return route_owned||route_estop||route_cmd==5;}
void AgvMission_Update(void){old_ticks++;}
void EyeStation_Update(void){eye_calls++;}
void MechCal_Update(void){cal_calls++;}
'''

MAIN = r'''
static void start(void){base_rel_cmd=1;}
int main(void){
 base_rel_dx=40;base_rel_dy=-25;base_rel_dyaw=30;
 // Old mission flags must not block an otherwise idle new dispatcher.
 mis_phase=2;mis_auto_nav=1;start();Dispatch();
 assert(base_rel_cmd==0&&base_rel_active&&base_rel_state==1&&moved==1);
 assert(route_calls==0&&eye_calls==0);
 assert(base_rel_target_x==140&&base_rel_target_y==175&&base_rel_target_yaw==-160);
 action_localization_pose.x=900;eye_cmd=route_cmd=1;Dispatch();
 assert(base_rel_target_x==140&&eye_cmd==0&&route_cmd==0);
 base_rel_cmd=2;Dispatch();assert(!base_rel_active&&base_rel_state==3&&field_local_debug==7);
 route_owned=1;start();Dispatch();assert(!base_rel_active&&base_rel_state==4&&base_rel_block==2&&route_calls==1);route_owned=0;
 eye_owned=1;start();Dispatch();assert(!base_rel_active&&base_rel_state==4);eye_owned=0;
 mech_cal_enabled=1;start();Dispatch();assert(!base_rel_active&&base_rel_state==4&&base_rel_block==1&&cal_calls==1);mech_cal_enabled=0;
 mis_stop=1;start();Dispatch();assert(!base_rel_active&&base_rel_state==4&&base_rel_block==64);mis_stop=0;
 route_estop=1;start();Dispatch();assert(!base_rel_active&&base_rel_state==4&&base_rel_block==130);route_estop=0;
 ready=0;start();Dispatch();assert(!base_rel_active&&base_rel_state==5&&base_rel_cmd==0);ready=1;
 // Unmapped mode no longer has an extra 200mm/50mm/s startup restriction.
 map_ready=0;field_guard_enabled=1;field_warn_only=0;base_rel_unmapped=1;
 base_rel_dx=6000;base_rel_dy=0;base_rel_dyaw=0;base_rel_speed=200;base_rel_turn_speed=2;base_rel_timeout_s=.5f;
 start();Dispatch();assert(base_rel_active&&field_local_debug==7);
 now+=500001;Dispatch();assert(!base_rel_active&&base_rel_state==8&&field_local_debug==7);
 start();Dispatch();assert(base_rel_active);arrived=1;Dispatch();assert(!base_rel_active&&base_rel_state==2);arrived=0;
 start();Dispatch();mis_stop=1;Dispatch();assert(!base_rel_active&&base_rel_state==9);mis_stop=0;
 base_rel_unmapped=0;start();Dispatch();assert(base_rel_active&&field_local_debug==7);
 base_rel_cmd=2;Dispatch();assert(!base_rel_active&&base_rel_state==3);
 path_safe=0;start();Dispatch();assert(!base_rel_active&&base_rel_state==6);path_safe=1;
 field_guard_enabled=0;base_rel_speed=0;start();Dispatch();assert(!base_rel_active&&base_rel_state==7);
 assert(stopped>0);
 int old=old_ticks,eye=eye_calls,r=route_calls;
 eye_owned=1;act_kind=1;mis_phase=2;
 for(int i=0;i<4;i++){act_kind=i+1;Dispatch();}
 assert(old_ticks==old&&eye_calls==eye+4&&route_calls==r+4);
 route_owned=1;Dispatch();assert(old_ticks==old&&eye_calls==eye+4&&route_calls==r+5);
 eye_owned=0;act_kind=0;mis_phase=1;Dispatch();assert(old_ticks==old&&route_calls==r+6);
 mis_reset=1;Dispatch();assert(old_ticks==old+1);mis_reset=0;
 route_owned=0;Dispatch();assert(old_ticks==old+2);
 
 puts("PASS actual relative dispatcher: current main-loop invocation, delta target locking, owners, cancel/done/stop/timeout, no stale legacy flag or arbitrary step limits");
}
'''

decl_start = source.index('volatile float base_rel_dx;')
decl_end = source.index('//@name  Base_Rel_Finish', decl_start)
decls = source[decl_start:decl_end]
start = loop.index('        else if (!AgvMission_RelativeUpdate())')
end = loop.index('        if (!mech_cal_enabled) BaseMove_KeepIdle()', start)
dispatch = 'static void Dispatch(void) {\n' + loop[start:end].replace('else if (!AgvMission_RelativeUpdate())', 'if (!AgvMission_RelativeUpdate())', 1) + '\n}\n'
code = HEAD + decls + '\n'.join(function(n) for n in ('Base_Rel_Finish', 'Base_Rel_Update', 'AgvMission_RelativeUpdate')) + dispatch + MAIN
with tempfile.TemporaryDirectory(prefix='agv_relative_dispatch_') as directory:
    path = Path(directory)
    (path / 'test.c').write_text(code, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', str(path / 'test.c'), '-lm', '-o', str(path / 'test.exe')], check=True)
    subprocess.run([str(path / 'test.exe')], check=True)
