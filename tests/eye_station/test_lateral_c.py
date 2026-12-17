from pathlib import Path
import tempfile, subprocess
here=Path(__file__).resolve().parent
root=here.parents[1]
source=(here/'test_relative_dispatch_c.py').read_text(encoding='utf-8')
exec(source.split('with tempfile.TemporaryDirectory')[0].replace("ROOT = Path(__file__).resolve().parents[2]",'ROOT=root'))
header=(root/'USER/agv_navigation.h').read_text(encoding='utf-8-sig')
lat=header[header.index('#define AGV_LAT_V1'):header.index('extern volatile uint32_t lat_gyro_stamp;')]
base=(root/'RCSLIB/RCS_BaseMove.c').read_text(encoding='utf-8-sig')
mix=base[base.index('/* 跑点模式3独立参数'):base.index('void BaseMove_P2P(')]
init=base[base.rindex('static void Wheel_Init'):].split('\n}')[0]+'\n}'
test=HEAD+lat+decls+''.join(function(n) for n in ('Base_Rel_Finish','Base_Rel_Update'))+r'''
#include <stdlib.h>
static uint8_t test_grab_active, test_stack_active, test_place_active;
uint8_t EyeStation_PlaceDriveActive(void){return test_place_active;}
static uint8_t test_back_active;
uint8_t EyeStation_BackDriveActive(void){return test_back_active;}
static float test_stack_ka[4],test_stack_kv[4];
volatile float stack_sp_P=6,stack_sp_I=.15f,stack_sp_D=.2f;
static float used_p[4],used_i[4],used_d[4];
static float test_grab_ka[4], test_grab_kv[4], test_grab_mix;
uint8_t EyeStation_GrabDriveActive(void){return test_grab_active;}
float EyeStation_GrabWheelKa(uint8_t index){return index<4?test_grab_ka[index]:0;}
float EyeStation_GrabWheelKv(uint8_t index){return index<4?test_grab_kv[index]:0;}
float EyeStation_GrabSlewMix(void){return test_grab_mix;}
uint8_t EyeStation_StackDriveActive(void){return test_stack_active;}
float EyeStation_StackWheelKa(uint8_t i){return i<4&&test_stack_active?test_stack_ka[i]:0;}
float EyeStation_StackWheelKv(uint8_t i){return i<4&&test_stack_active?test_stack_kv[i]:0;}
float EyeStation_StackSlewMix(void){return .75f;}
#define pi 3.14159265f
#define BASE_LENGTH 210.f
#define BASE_WIDTH 260.f
#define BASEMOVE_SLEW_RATE 60.f
#define MM_S2R_MIN (60.f/(2*30*pi*.70710678f))
#define SLOWDOWN_RATE_2006 36.f
#define MAX_2006_SPEED 20000.f
#define MOTOR_BUS_GROUP 0
volatile uint32_t lat_gyro_stamp;
volatile float nav_yaw_error;
typedef struct {float Integral,Last_Error,Last_Diff,P,I,D,Limit_Output;} PID_Struct;
typedef struct {int Current,Max_Current,Now_Speed,Out_Spd;} Motor_Ctrl_Node;
Motor_Ctrl_Node base_move_node[4];PID_Struct base_speed_pid[4];
float base_body_vx,base_body_vy,base_body_w,wheel_dir[4],wheel_w_dir[4],wheel_distance,last_wheel_speed[4];
int field_limit,base_commanded;
void MotorNode_Update_Spd(int s,Motor_Ctrl_Node*m){int i=m-base_move_node;used_p[i]=base_speed_pid[i].P;used_i[i]=base_speed_pid[i].I;used_d[i]=base_speed_pid[i].D;m->Out_Spd=s;m->Current=0;}
void MotorNode_Update_Current(int c,Motor_Ctrl_Node*m){m->Current=c;}
void MotorList_Excute_RM_Group(int g,int r){}
'''+mix+init+r'''
int main(void){
 Wheel_Init();action_localization_pose=(Action_Pose){100,200,90};
 lat_cfg.mode=1;lat_cfg.kv=1;lat_cmd=3;Base_Rel_Update(now);
 assert(lat_phase==1 && fabsf(base_rel_target_x+100)<.01 && fabsf(base_rel_target_y-200)<.01);
 for(int i=0;i<4;i++){base_speed_pid[i].Limit_Output=1000;base_move_node[i].Max_Current=1000;}
 nav_yaw_error=1.5f;
 for(int k=0;k<40;k++)BaseMove_Output(35,0,.157f);
 assert(base_body_w<.098f && base_move_node[2].Out_Spd>130 && base_move_node[2].Current>130);
 assert(base_move_node[0].Current==0 && base_speed_pid[2].P==0);
 arrived=1;Base_Rel_Update(now);assert(lat_phase==2 && base_rel_target_x==100);
 Base_Rel_Update(now);assert(!lat_phase && base_rel_state==2);
 lat_cmd=1;arrived=0;Base_Rel_Update(now);assert(fabsf(base_rel_target_x-300)<.01);
 lat_cmd=4;Base_Rel_Update(now);assert(!lat_phase && base_rel_state==3);
 BaseMove_Output(35,0,.157f);assert(fabsf(base_body_w-.157f)<1e-5f);
 lat_cmd=2;ready=0;Base_Rel_Update(now);assert(!lat_phase && base_rel_state==5);
 ready=1;arrived=0;
 lat_cfg.mode=2;lat_cfg.kv=9;lat_cfg.ka=99; // must not mix in the legacy rear-wheel terms
 lat_cmd=2;Base_Rel_Update(now);
 assert(lat_phase==1 && lat_run.mode==2 && lat_run.wheel_ka[0]==4);
 BaseMove_Output(0,0,0);
 lat_cfg.wheel_ka[0]=10; // parameters locked at start
 BaseMove_Output(100,0,0);
 assert(base_move_node[0].Current==-240 && base_move_node[1].Current==-240);
 assert(base_move_node[2].Current==0 && base_move_node[3].Current==0);
 for(int k=0;k<30;k++)BaseMove_Output(100,0,0);
 assert(base_move_node[0].Current==0);
 BaseMove_Output(50,0,0);assert(base_move_node[0].Current==240);
 BaseMove_Output(0,0,0);assert(base_move_node[0].Current==0);
 BaseMove_Output(-100,0,0);assert(base_move_node[0].Current==240);
 BaseMove_Output(0,0,0);field_limit=1;BaseMove_Output(-100,0,0);assert(base_move_node[0].Current==0);
 field_limit=0;BaseMove_Output(0,0,0);
 for(int i=0;i<4;i++){lat_run.wheel_kv[i]=i+1;lat_run.wheel_ka[i]=0;}
 BaseMove_Output(100,0,.01f);assert(fabsf(base_body_w-.01f)<1e-6f);
 for(int i=0;i<4;i++)assert(base_move_node[i].Current==(i+1)*base_move_node[i].Out_Spd);
 lat_run.wheel_ka[0]=100;BaseMove_Output(100,0,0);assert(base_move_node[0].Current==-1000);
 lat_cmd=4;Base_Rel_Update(now);BaseMove_Output(100,0,0);
 for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);
 lat_cfg.wheel_ka[3]=NAN;lat_cmd=1;Base_Rel_Update(now);assert(base_rel_state==7 && lat_phase==0);
 lat_cfg.mode=0;lat_cmd=1;Base_Rel_Update(now);assert(lat_phase==1);
 BaseMove_Output(100,0,0);for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);
 lat_cmd=4;Base_Rel_Update(now);lat_cfg.wheel_ka[3]=0;lat_cfg.wheel_ka[1]=0;
 lat_cfg.mode=3;lat_cfg.yaw_share=.65f;lat_cmd=1;Base_Rel_Update(now);
 assert(lat_phase==1 && lat_run.mode==3);
 assert(lat_run.low_p==4 && lat_run.low_d==.25f);
 // Keep the older yaw-budget assertions on their original 3.5/0.18 control group.
 lat_run.low_p=3.5f;lat_run.low_d=.18f;
 for(int sign=-1;sign<=1;sign+=2){
  BaseMove_Output(0,0,0);
  nav_yaw_error=sign*6;
  for(int k=0;k<35;k++){now+=7000;BaseMove_Output(sign*78,0,sign*.319f);}
  assert(fabsf(lat_request-sign*.319f)<.0001f);
  assert(fabsf(base_body_w-sign*.65f*78/235)<.0001f);
  for(int i=0;i<4;i++)assert(abs(base_move_node[i].Out_Spd)>300);
  nav_yaw_error=sign*2;now+=10000;BaseMove_Output(sign*78,0,sign*.209f);
  float steady=base_body_w;assert(fabsf(steady-sign*7*.01745329252f)<.0001f);
  action_localization_pose.yaw+=sign*.5f;now+=10000;BaseMove_Output(sign*78,0,sign*.209f);
  assert(sign*base_body_w>0 && fabsf(base_body_w)<fabsf(steady)); // returning toward target
  now+=150000;BaseMove_Output(sign*78,0,sign*.209f);assert(fabsf(base_body_w-steady)<.0001f);
  BaseMove_Output(0,0,sign*.3f);assert(fabsf(base_body_w-sign*.3f)<.0001f);
 }
 BaseMove_Output(0,0,0);assert(!base_body_w && !base_move_node[0].Current);
 nav_yaw_error=0;action_localization_pose.yaw=179.9f;BaseMove_Output(100,0,0);
 action_localization_pose.yaw=-179.9f;now+=10000;BaseMove_Output(100,0,0);
 assert(base_body_w<0 && base_body_w>-.02f);
 BaseMove_Output(0,0,0);assert(base_body_w==0);
 // Mode 3, actual 400 mm test start. 100 stays identical, 200+ reserves yaw slew.
 assert(lat_version==5 && lat_run.slew_mix==.75f);
 lat_cfg.slew_mix=0; // a panel write must not change the active run
 for(int sign=-1;sign<=1;sign+=2){
  for(int speed=100;speed<=400;speed+=50){
   BaseMove_Output(0,0,0);
   nav_yaw_error=sign*6;
   now+=7000;
   BaseMove_Output(sign*speed,0,0);
   float expected=speed==100?0:(speed==150?.375f:.75f);
   float mean=0;
   for(int i=0;i<4;i++){
    assert(fabsf(last_wheel_speed[i])<=60.001f);
    mean+=last_wheel_speed[i]*.25f;
   }
   assert(fabsf(mean+sign*60*expected)<.01f);
   for(int k=0;k<90;k++){
    float prev[4];
    for(int i=0;i<4;i++)prev[i]=last_wheel_speed[i];
    if(k==46)nav_yaw_error=-sign*6;
    now+=7000;
    BaseMove_Output(sign*speed,0,0);
    for(int i=0;i<4;i++)assert(fabsf(last_wheel_speed[i]-prev[i])<60.001f);
   }
  }
 }
 BaseMove_Output(0,0,0);
 for(int i=0;i<4;i++)assert(last_wheel_speed[i]==0);
 lat_cmd=4;Base_Rel_Update(now);lat_cmd=1;Base_Rel_Update(now);
 assert(lat_run.slew_mix==0 && lat_phase==1);
 nav_yaw_error=6;BaseMove_Output(390,0,0);
 for(int i=0;i<4;i++)assert(last_wheel_speed[i]==(i<2?-60:60));
 BaseMove_Output(0,0,0);
 lat_cmd=4;Base_Rel_Update(now);lat_cfg.slew_mix=NAN;lat_cmd=1;Base_Rel_Update(now);
 assert(!lat_phase && base_rel_state==7);
 lat_cfg.slew_mix=.75f;
 lat_cfg.speed=800;lat_cmd=2;Base_Rel_Update(now);
 assert(lat_phase==1 && base_rel_run_speed==800 && lat_run.speed==800);
 lat_cmd=4;Base_Rel_Update(now);
 lat_cfg.speed=INFINITY;lat_cmd=2;Base_Rel_Update(now);
 assert(!lat_phase && base_rel_state==7);
 lat_cfg.speed=0;lat_cmd=2;Base_Rel_Update(now);
 assert(!lat_phase && base_rel_state==7);
 lat_cfg.speed=100;
 // Default low gains, interpolated middle, unchanged high gains.
 lat_phase=1;lat_run.low_p=4;lat_run.low_d=.25f;
 for(int speed=100;speed<=200;speed+=50){
  BaseMove_Output(0,0,0);
  lat_run.speed=speed;nav_yaw_error=1;
  now+=7000;BaseMove_Output(80,0,0);
  float kp=4-(speed-100)*.005f;
  assert(fabsf(base_body_w-kp*.01745329252f)<.0001f);
 }
 lat_phase=0;lat_cmd=4;Base_Rel_Update(now);lat_cfg.yaw_share=0;lat_cmd=1;Base_Rel_Update(now);
 assert(!lat_phase && base_rel_state==7);
 // Normal grab path uses its own four-wheel Kv/Ka callbacks, not the lateral-test arrays.
 lat_phase=0;field_limit=0;test_grab_active=1;
 for(int i=0;i<4;i++){test_grab_ka[i]=0;test_grab_kv[i]=i+1;}
 BaseMove_Output(0,0,0);BaseMove_Output(100,0,0);
 for(int i=0;i<4;i++)assert(base_move_node[i].Current==(i+1)*base_move_node[i].Out_Spd);
 for(int i=0;i<4;i++){test_grab_kv[i]=0;test_grab_ka[i]=i+1;}
 BaseMove_Output(0,0,0);BaseMove_Output(100,0,0);
 for(int i=0;i<4;i++)assert(base_move_node[i].Current!=0);
 // Independent stack S0 wheel PID and FF must execute, then restore the original wheel PID.
 lat_phase=0;field_limit=0;test_grab_active=0;
 for(int i=0;i<4;i++){test_grab_ka[i]=test_grab_kv[i]=0;test_stack_ka[i]=test_stack_kv[i]=0;}
 for(int k=0;k<40;k++)BaseMove_Output(0,0,0);
 test_stack_active=1;test_stack_ka[0]=4;
 for(int i=0;i<4;i++){base_speed_pid[i].P=8;base_speed_pid[i].I=.3f;base_speed_pid[i].D=.4f;}
 BaseMove_Output(50,0,0);
 assert(base_move_node[0].Current==-240&&base_move_node[1].Current==0);
 for(int i=0;i<4;i++){
  assert(fabsf(used_p[i]-6)<.0001f&&fabsf(used_i[i]-.15f)<.0001f&&fabsf(used_d[i]-.2f)<.0001f);
  assert(fabsf(base_speed_pid[i].P-8)<.0001f&&fabsf(base_speed_pid[i].I-.3f)<.0001f&&fabsf(base_speed_pid[i].D-.4f)<.0001f);
 }
 test_stack_active=0;BaseMove_Output(0,0,0);
 for(int i=0;i<4;i++)assert(used_p[i]==8&&base_move_node[i].Current==0);
 // P3/B7 have the same lateral boost, without replacing station yaw or wheel PID.
 for(int back=0;back<=1;back++){
  test_back_active=back;test_place_active=!back;
  for(field_limit=0;field_limit<=3;field_limit++)for(int sign=-1;sign<=1;sign+=2){
   BaseMove_Output(0,0,0);
   BaseMove_Output(sign*60,0,.025f);
   assert(fabsf(base_body_w-.025f)<.0001f);
   for(int i=0;i<4;i++){
    int boost=i<2&&(field_limit==0||field_limit==3);
    assert(base_move_node[i].Current==(boost?-240*sign:0)&&used_p[i]==8);
   }
   BaseMove_Output(0,0,0);BaseMove_Output(0,60,0);
   for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);
  }
  field_limit=0;lat_phase=1;lat_run.mode=0;
  BaseMove_Output(0,0,0);BaseMove_Output(60,0,0);
  for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);
  lat_phase=0;
 }
 test_back_active=test_place_active=0;BaseMove_Output(0,0,0);BaseMove_Output(100,0,0);
 for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);

 // Main-route context uses its independent measured 1000mm/s mode3 profile.
 lat_phase=0;test_place_active=test_stack_active=test_grab_active=0;field_limit=0;
 for(int i=0;i<4;i++){test_grab_ka[i]=test_grab_kv[i]=0;}
 assert(nav_lat_enable==1&&nav_lat_cfg.sway_p==3.5f&&fabsf(nav_lat_cfg.sway_d-.18f)<.00001f);
 for(int i=0;i<4;i++)assert(nav_lat_cfg.wheel_ka[i]==(i<2?4:0));
 for(int sign=-1;sign<=1;sign+=2){
  BaseMove_Output(0,0,0);action_localization_pose.yaw=40;nav_yaw_error=-90; // deliberately stale old nav error
  BaseMove_NavBegin(40+sign*2,1000,.4f);
  now+=7000;BaseMove_Output(sign*1000,0,sign*.1f);
  assert(nav_lat_active&&fabsf(nav_lat_error-sign*2)<.001f);
  assert(fabsf(base_body_w-sign*7*.01745329252f)<.001f);
  assert(base_move_node[0].Current!=0||base_move_node[1].Current!=0);
  assert(base_move_node[2].Current==0&&base_move_node[3].Current==0);
  for(int k=0;k<160;k++){now+=7000;BaseMove_Output(sign*1000,0,sign*.1f);}
  float steady=base_body_w;
  action_localization_pose.yaw+=sign*.5f;now+=10000;
  BaseMove_NavBegin(40+sign*2,1000,.4f);BaseMove_Output(sign*1000,0,0);
  assert(sign*base_body_w>0&&fabsf(base_body_w)<fabsf(steady));
  BaseMove_NavEnd();BaseMove_Output(sign*1000,0,.1f);
  assert(!nav_lat_active&&fabsf(base_body_w-.1f)<.0001f);
  for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);
  BaseMove_Output(0,0,0);
 }
 BaseMove_NavBegin(43,1000,.4f);BaseMove_Output(0,0,.3f);
 assert(!nav_lat_active&&fabsf(base_body_w-.3f)<.0001f); // pure turn unchanged
 BaseMove_Output(0,1000,.2f);assert(!nav_lat_active&&fabsf(base_body_w-.2f)<.0001f); // longitudinal unchanged
 for(int i=0;i<4;i++)assert(base_move_node[i].Current==0);
 BaseMove_NavEnd();BaseMove_Output(0,0,0);
 nav_lat_enable=0;BaseMove_NavBegin(50,1000,.4f);BaseMove_Output(1000,0,.2f);
 assert(!nav_lat_active&&fabsf(base_body_w-.2f)<.0001f);
 BaseMove_NavEnd();nav_lat_enable=1;

 // Main table forward/reverse. The observed command (+/-500, +/-0.06)
 // used to give equal and opposite wheel ramps, cancelling all yaw.
 assert(nav_drive_mix==.5f);
 for(int direction=-1;direction<=1;direction+=2)for(int turn=-1;turn<=1;turn+=2){
  for(int sample=0;sample<3;sample++){
   float front=direction*(sample==2?1900:500);
   float right=sample==1?-18:0;
   nav_lat_enable=sample==1?0:1;
   field_limit=sample==1?3:0;
   BaseMove_Output(0,0,0);
   for(int k=0;k<375;k++){
    float prev[4],peak=0,mean=0,goal=0;
    for(int i=0;i<4;i++)prev[i]=last_wheel_speed[i];
    BaseMove_NavDriveBegin(180,500,.4f);
    BaseMove_Output(right,front,turn*.06f);
    BaseMove_NavEnd();
    assert(!nav_lat_active&&fabsf(base_body_w-turn*.06f)<.0001f);
    for(int i=0;i<4;i++)peak=fmaxf(peak,fabsf(lat_raw[i]));
    for(int i=0;i<4;i++){
     float target=lat_raw[i]*fminf(1,MAX_2006_SPEED/peak);
     float out=last_wheel_speed[i];
     assert(fabsf(out-prev[i])<=60.001f&&fabsf(out)<=MAX_2006_SPEED+.002f);
     assert(out>=fminf(prev[i],target)-.003f&&out<=fmaxf(prev[i],target)+.003f);
     assert(base_move_node[i].Current==0);
     if(k==374)assert(fabsf(out-target)<.003f);
     mean+=out*.25f;goal+=target*.25f;
    }
    if(k==0)assert(fabsf(mean+turn*30)<.01f);
    if(k==15)assert(fabsf(mean-goal)<.1f);
   }
   BaseMove_NavDriveBegin(180,500,.4f);
   BaseMove_Output(0,0,0);
   for(int i=0;i<4;i++)assert(last_wheel_speed[i]==0&&base_move_node[i].Out_Spd==0);
   BaseMove_NavEnd();
  }
 }
 nav_lat_enable=1;field_limit=0;
 // No cross-talk to legacy route nodes, relative motion, in-place turn or lateral mode 3.
 BaseMove_NavBegin(180,500,.4f);BaseMove_Output(0,500,.06f);
 for(int i=0;i<4;i++)assert(last_wheel_speed[i]==(i==0||i==3?60:-60));
 BaseMove_NavEnd();BaseMove_Output(0,0,0);
 BaseMove_NavDriveBegin(180,500,.4f);BaseMove_Output(0,0,.3f);
 for(int i=0;i<4;i++)assert(last_wheel_speed[i]==-60);
 BaseMove_Output(0,0,0);BaseMove_Output(0,500,0);
 for(int i=0;i<4;i++)assert(last_wheel_speed[i]==(i==0||i==3?60:-60));
 BaseMove_Output(0,0,0);BaseMove_Output(1000,0,.1f);
 assert(nav_lat_active&&base_move_node[0].Current!=0);
 BaseMove_NavEnd();BaseMove_Output(0,0,0);BaseMove_Output(0,500,.06f);
 for(int i=0;i<4;i++)assert(last_wheel_speed[i]==(i==0||i==3?60:-60));
 BaseMove_Output(0,0,0);
 // The actual wheel steps must be monotone toward each new target even
 // on a sign change, clipped command, or extreme panel value.
 const float drive_mix[]={0,-1,NAN,.5f,1,2};
 for(int m=0;m<6;m++){
  nav_drive_mix=drive_mix[m];
  BaseMove_NavDriveBegin(180,500,.4f);
  for(int k=0;k<150;k++){
   float prev[4],mean=0;
   for(int i=0;i<4;i++)prev[i]=last_wheel_speed[i];
   BaseMove_Output(10,k<80?500:-500,k<45?.06f:(k<60?0:-.07f));
   for(int i=0;i<4;i++){
    float out=last_wheel_speed[i],target=lat_raw[i];
    assert(fabsf(out-prev[i])<=60.001f);
    assert(out>=fminf(prev[i],target)-.003f&&out<=fmaxf(prev[i],target)+.003f);
    mean+=out*.25f;
   }
   if(k==0&&m<3)assert(mean==0);
   if(k==0&&m>=3)assert(mean<0);
   if(k==59&&m>=3)assert(fabsf(mean)<.1f);
  }
  BaseMove_Output(0,0,0);BaseMove_NavEnd();
 }
 nav_drive_mix=.5f;
 puts("PASS lateral: main-table yaw slew, yaw budget, baseline, legacy, four-wheel FF, start, brake, reversal, zero, bounds, stop");
}
'''
with tempfile.TemporaryDirectory() as d:
    p=Path(d);(p/'test.c').write_text(test,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','test.c','-lm','-o','test.exe'],cwd=d,check=True)
    subprocess.run([str(p/'test.exe')],check=True)
