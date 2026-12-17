"""实际导航与速度控制联合回归。复现12月15日点5掉头，跑完两区各9个运行点。"""
from pathlib import Path
import re, shutil, subprocess, tempfile

src = Path(__file__).resolve().parents[2] / 'USER'
motion = (src/'action_localization.c').read_text(encoding='utf-8-sig')
profile = (src/'agv_route_profiles.c').read_text(encoding='utf-8-sig')

def function(name):
    m = re.search(r'^(?:static )?(?:float|void|uint8_t) ' + name + r'\([^;]*?\)\s*\{', motion, re.M)
    assert m, name
    return motion[m.start():motion.index('\n}',m.end())+2]+'\n'

body = r'''
#include <stdio.h>
#include <assert.h>
#include "agv_navigation.c"
#include "agv_route_profiles.h"
#define DEG2RAD 0.01745329252f
volatile Action_Pose action_localization_pose;
volatile uint8_t nav_start_area = 1U;
volatile float nav_yaw_P=2,nav_yaw_error,nav_turn_ff=.1f;
static uint8_t move_to_arrive_count;
static float rear,right,w;
static uint32_t stamp;
static int nav_context,nav_context_calls;
void BaseMove_NavDriveBegin(float yaw,float speed,float cap){assert(!nav_context&&isfinite(yaw)&&speed>0&&cap>=0);nav_context=1;nav_context_calls++;}
void BaseMove_NavEnd(void){assert(nav_context);nav_context=0;}
Sample Loc_Get(void){return (Sample){stamp};}
uint8_t Action_Localization_Ready(void){return 1;}
void BaseMove_BackRight(float x,float y,float z){assert(nav_context);rear=x;right=y;w=z;}
void BaseMove_P2P(float x,float y,float z){assert(!x&&!y&&!z);rear=right=w=0;}
'''
body += profile[profile.index('volatile AgvRouteProfile nav_start_area2'):profile.index('static AgvRouteProfile area1')]
body += motion[motion.index('typedef struct\n{\n    uint32_t sample_us'):motion.index('void Action_Localization_ResetArrival')]
for name in ('Nav_TurnFloor','Action_Localization_Limit_Angle','Action_Localization_ResetArrival',
             'Action_Localization_FieldVelocityToBody','Action_MoveTo','Action_Localization_NavMoveTo'):
    body += function(name)
body += r'''
static int tick(int point){stamp+=5000;int done=AgvNav_Run(point,500,1);assert(!nav_context);return done;}
static int spin(float measured, float goal, float cap, uint32_t dt){
    stamp += dt;
    action_localization_pose=(Action_Pose){0,0,measured};
    return Action_Localization_NavMoveTo(0,0,goal,500,cap,0);
}
static void turn_limits(void){
    Action_Localization_ResetArrival();
    stamp=0xffffb000U;
    assert(!spin(178.5f,180,2,0) && w>0 && w<.06f);
    assert(!spin(178.5f,180,2,40000) && fabsf(w-.10f)<1e-5f);
    assert(!spin(178.5f,180,.05f,5000) && fabsf(w-.05f)<1e-5f);
    assert(!spin(-178.5f,180,2,40000) && w<0 && w>-.06f); // 高速越过±180°，不补力
    assert(!spin(-178.5f,180,2,40000) && fabsf(w+.10f)<1e-5f);
    nav_turn_ff=0;
    assert(!spin(-178.5f,180,2,40000) && w<0 && w>-.06f);
    nav_turn_ff=.10f;
    for(int i=0;i<10;i++)assert(!spin(179.9f,180,2,0) && w==0); // 同一帧不放行
    assert(!spin(179.9f,180,2,60000) && !w);
    assert(!spin(-178.9f,180,2,20000) && w<0); // 出窗重计
    assert(!spin(-179.8f,180,2,5000));
    assert(!spin(-179.8f,180,2,79000));
    assert(spin(-179.8f,180,2,1000));
    assert(!Action_Localization_NavMoveTo(100,0,181.5f,500,2,1) && w>0 && w<.06f);
    Action_Localization_ResetArrival();
}
static void replay(void){
    AgvNav_Reset();
    action_localization_pose=(Action_Pose){-1891.366f,1208.93f,-179.56f};
    assert(!tick(5)&&nav_phase==5&&nav_command_yaw==90);
    action_localization_pose.yaw=88.1f;
    for(int i=0;i<20;i++)assert(!tick(5));
    assert(nav_turning && w>0 && !rear && !right); // 原来差1.9度已经起步
    action_localization_pose.yaw=89.2f;
    for(int i=0;i<20;i++)assert(!tick(5));
    assert(nav_phase==1&&rear>0&&right==0);
    // 回放原日志相对折点的偏差，允许后续现场重标点5。还差24.56mm。即使yaw偏了3度也要边走边修。
    action_localization_pose=(Action_Pose){-1892.15f,storage_1.y-24.56f,93.0f};
    assert(!tick(5)&&nav_phase==1&&nav_command_yaw==90&&w<0&&rear>0&&right==0);
    // 23:31:18.432 离折点2.97mm，必须转往第二轴，不再计算107.74度。
    action_localization_pose=(Action_Pose){-1890.46f,storage_1.y-2.97f,78.7f};
    assert(!tick(5)&&nav_axis==1&&nav_turning&&fabsf(remainderf(nav_command_yaw,180))<.01f);
    float locked=nav_command_yaw;
    action_localization_pose=(Action_Pose){-1945,storage_1.y-18.0f,21};
    assert(!tick(5)&&nav_command_yaw==locked);
    action_localization_pose.yaw=locked;
    for(int i=0;i<20;i++)assert(!tick(5));
    assert(nav_phase==2&&rear*cosf(locked*DEG2RAD)>0&&right==0);
    // 到第二轴终点时横向还差18mm，先转到站姿再低速补齐。
    action_localization_pose.x=storage_1.x+2;
    assert(!tick(5)&&nav_turning&&nav_command_yaw==90);
    action_localization_pose.yaw=90;
    for(int i=0;i<20;i++)assert(!tick(5));
    assert(nav_phase==3&&hypotf(rear,right)>0&&hypotf(rear,right)<=60.01f);
    action_localization_pose=(Action_Pose){storage_1.x-4,storage_1.y+4,90.9f};
    assert(!tick(5));assert(!tick(5));assert(tick(5)&&nav_phase==4);
    AgvNav_Reset();action_localization_pose=storage_1;
    for(int i=0;i<12;i++)assert(!AgvNav_Run(5,500,1));
    int n=5;while(!tick(5)&&--n){}assert(n);
}
int main(void){
    turn_limits();
    replay();
    nav_start_area = 1U;
    for(int area=1;area<=2;area++){
        if(area==2) nav_start_area = 2U;
        if(area==2)for(int i=0;i<11;i++){
            *nav_points[i].target=nav_start_area2.points[i].target;
            *nav_points[i].setting=nav_start_area2.points[i].route;
        }
        AgvNav_Reset(); action_localization_pose=(Action_Pose){0};
        field_guard_enabled=0;
        for(int point=1;point<=11;point++){
            if(point==3||point==7)continue;
            int process=point==4||point==8;
            nav_turn_first=!process; // 去粗加工即使关掉先转，也必须先在原料转到180°
            int limit=8000, turns=0, previous=0;
            while(!tick(point)&&--limit){
                assert(!nav_fault);
                if(process){
                    assert(nav_command_yaw==180);
                    if(nav_turning || fabsf(remainderf(action_localization_pose.yaw-180,360))>nav_turn_dead)
                        assert(rear==0 && right==0);
                }
                if(nav_turning&&!previous)turns++;
                previous=nav_turning;
                if((point==5||point==6||point>=9)&&nav_phase!=3)assert(right==0);
                float a=action_localization_pose.yaw*DEG2RAD;
                float d=w*.005f;
                // 旋转时注入约40mm/rad的位置变化，横移速度只达到一半。
                action_localization_pose.x+=(rear*cosf(a)-.5f*right*sinf(a))*.005f+40*d*cosf(a);
                action_localization_pose.y+=(rear*sinf(a)+.5f*right*cosf(a))*.005f+40*d*sinf(a);
                action_localization_pose.yaw=remainderf(action_localization_pose.yaw+d/DEG2RAD,360);
            }
            Action_Pose g=AgvNav_Get_Target(point);
            if(process)assert(turns==1);
            if(area==2&&point==11)assert(turns==0);
            assert(limit&&turns<=3&&nav_phase==4&&rear==0&&right==0&&w==0);
            assert(fabsf(g.x-action_localization_pose.x)<=5 && fabsf(g.y-action_localization_pose.y)<=5);
            assert(fabsf(remainderf(g.yaw-action_localization_pose.yaw,360))<=nav_turn_dead);
        }
    }
    assert(nav_context_calls>0&&!nav_context);
    puts("PASS point 5 replay, locked heading, turn drift, fresh fix, 18 active destinations");
}
'''
with tempfile.TemporaryDirectory() as folder:
    p = Path(folder)
    for name in ['agv_navigation.c','agv_navigation.h','action_localization.h','agv_route_profiles.h']:
        shutil.copy(src/name,p/name)
    for name in ['rcs.h','GPS_Action.h']:
        (p/name).touch()
    (p/'loc_source.h').write_text('typedef struct {uint32_t t_us;} Sample; Sample Loc_Get(void);')
    (p/'test.c').write_text(body,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','test.c','-lm','-o','test.exe'],cwd=p,check=True)
    subprocess.run([str(p/'test.exe')],check=True)
