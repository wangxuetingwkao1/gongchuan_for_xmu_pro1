"""用实际导航分段代码验证航向和到站顺序，模拟底层到位反馈。"""
from pathlib import Path
import tempfile, subprocess, shutil

src = Path(__file__).resolve().parents[2] / 'USER'
with tempfile.TemporaryDirectory() as folder:
    p = Path(folder)
    for name in ['agv_navigation.c','agv_navigation.h','action_localization.h']:
        shutil.copy(src/name,p/name)
    for name in ['rcs.h','GPS_Action.h']:
        (p/name).touch()
    (p/'loc_source.h').write_text('typedef struct {uint32_t t_us;} Sample; Sample Loc_Get(void);')
    (p/'test.c').write_text(r'''
#include <assert.h>
#include <stdio.h>
#include "agv_navigation.c"
volatile Action_Pose action_localization_pose;
volatile uint8_t nav_start_area = 1U;
static int turns, moves;
Sample Loc_Get(void){static unsigned t;return (Sample){++t};}
uint8_t Action_Localization_Ready(void){return 1;}
void Action_Localization_ResetArrival(void){}
uint8_t Action_Localization_RelativeMoveTo(float x,float y,float yaw,float v,float w){
    Action_Pose a=action_localization_pose;
    if(fabsf(remainderf(yaw-a.yaw,360))>.5f){assert(x==a.x && y==a.y); turns++;}
    if(x!=a.x || y!=a.y){
        float r=yaw*0.01745329252f;
        assert(fabsf((y-a.y)*cosf(r)-(x-a.x)*sinf(r))<=200.01f);
        if(moves==1) assert(yaw==-90 && x==qr_point.x);
        moves++;
    }
    action_localization_pose=(Action_Pose){x,y,yaw}; return 1;
}
uint8_t Action_Localization_LongitudinalMoveTo(float x,float y,float yaw,float v,float w){
    Action_Pose a=action_localization_pose;
    float r=a.yaw*0.01745329252f;
    assert(fabsf((y-a.y)*cosf(r)-(x-a.x)*sinf(r))<.001f);
    if(x!=a.x || y!=a.y)printf("%d yaw %.1f F %.2f R %.3f\n",active_point,yaw,-(x-a.x)*cosf(r)-(y-a.y)*sinf(r),(y-a.y)*cosf(r)-(x-a.x)*sinf(r));
    return Action_Localization_RelativeMoveTo(x,y,yaw,v,w);
}
uint8_t Action_Localization_NavMoveTo(float x,float y,float yaw,float v,float w,uint8_t longitudinal){
    if(longitudinal)return Action_Localization_LongitudinalMoveTo(x,y,yaw,v,w);
    return Action_Localization_RelativeMoveTo(x,y,yaw,v,w);
}
int main(void){
    for(int i=1;i<=11;i++){
        if(i==3||i==7)continue;
        int start_turns=turns;
        nav_turn_first=(i<=2);
        int n=40; while(!AgvNav_Run(i,300,1) && --n) assert(!nav_fault);
        assert(n); Action_Pose goal=AgvNav_Get_Target(i);
        assert(action_localization_pose.x==goal.x && action_localization_pose.y==goal.y);
        assert(action_localization_pose.yaw==goal.yaw);
        if(i==4||i==8){
            assert(goal.yaw==180&&segments[0].yaw==180&&segments[1].yaw==180);
            assert(turns==start_turns+1);
        }
        if(i==10)assert(goal.yaw==90&&turns==start_turns+2);
        if(i==11)assert(turns==start_turns+(nav_start_area==1));
        if(i==1) assert(turns==1 && goal.yaw==-90 && moves==2 && !field_guard_enabled);
        if(i==2) assert(turns==2 && goal.yaw==0 && segments[0].x==qr_point.x && segments[1].yaw==0);
        assert(!nav_conflict);
        if(nav_conflict) printf("point %d conflict %d hit %d\n",i,nav_conflict,nav_conflict_hit);
    }
    printf("区1：9点，%d次转向，%d段移动\n",turns,moves);
    AgvNav_Reset();
    action_localization_pose=(Action_Pose){0};
    nav_start_area = 2U;
    moves=turns=0;
    nav_turn_first=1;
    field_axes_confirmed=0;
    field_guard_enabled=nav_start_area2.flags[1];
    for(int i=0;i<11;i++){
        *nav_points[i].target=nav_start_area2.points[i].target;
        *nav_points[i].setting=nav_start_area2.points[i].route;
    }
    for(int i=1;i<=11;i++){
        if(i==3||i==7)continue;
        int start_turns=turns;
        int n=40; while(!AgvNav_Run(i,300,1) && --n) assert(!nav_fault);
        Action_Pose goal=AgvNav_Get_Target(i);
        assert(n && action_localization_pose.x==goal.x && action_localization_pose.y==goal.y);
        assert(action_localization_pose.yaw==goal.yaw);
        if(i==4||i==8){
            assert(goal.yaw==180&&segments[0].yaw==180&&segments[1].yaw==180);
            assert(turns==start_turns+1);
        }
        if(i==10)assert(goal.yaw==90&&turns==start_turns+2);
        if(i==11)assert(turns==start_turns+(nav_start_area==1));
        if(i==1) assert(turns==1 && goal.yaw==-90 && segments[0].yaw==0);
        if(i==2) assert(segments[0].x==qr_point.x && goal.yaw==0);
    }
    printf("区2：9点，%d次转向，%d段移动\n",turns,moves);
    // 区2返程X误差过大时仍需单独转向，不能一律横移。
    AgvNav_Reset();action_localization_pose=to_start;
    action_localization_pose.x=start_point.x+250;
    int start_turns=turns,n=40;while(!AgvNav_Run(11,300,1)&&--n)assert(!nav_fault);
    assert(n&&turns==start_turns+2&&action_localization_pose.x==start_point.x);
    // 现场若改粗加工表角，直连两段必须一起跟随。
    AgvNav_Reset();action_localization_pose=material_1;process_1.yaw=179;
    assert(!AgvNav_Run(4,300,1));
    assert(segments[0].yaw==179&&segments[1].yaw==179&&nav_command_yaw==179);
    assert(action_localization_pose.x==material_1.x&&action_localization_pose.y==material_1.y);
}
''',encoding='utf-8')
    shutil.copy(src/'agv_route_profiles.h',p)
    profile=(src/'agv_route_profiles.c').read_text(encoding='utf-8-sig')
    code=(p/'test.c').read_text(encoding='utf-8')
    (p/'test.c').write_text(code.replace('int main(void)', '#include "agv_route_profiles.h"\n'+profile[profile.index('volatile AgvRouteProfile nav_start_area2'):profile.index('static AgvRouteProfile area1')]+'int main(void)'),encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','test.c','-lm','-o','test.exe'],cwd=p,check=True)
    subprocess.run([str(p/'test.exe')],check=True)
