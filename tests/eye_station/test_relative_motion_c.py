"""Actual Loc/controller/wheel mixing checked against declared back/right axes, not old controller."""
from pathlib import Path
import ast,re,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
def fn(s,name):
 m=re.search(r'^(?:(?:static|inline)\s+)*(?:void|float|int16_t|uint8_t)\s+'+name+r'\([^;]*?\)\s*\{',s,re.M)
 assert m,name
 i=m.end();n=1
 while n:n+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[m.start():i]+'\n'
tree=ast.parse((ROOT/'tests/eye_station/test_loc_c.py').read_text(encoding='utf-8'))
data={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
head=data['HEAD']+r'''
#define ACTION_POSITION_ERR_MM .5f
#define ACTION_YAW_ERR_DEG .5f
#define ACTION_MOVE_ACCEL 600.f
#define ACTION_TRAP_CRUISE .8f
#define ACTION_ARRIVE_CNT 10
#define ACTION_FIELD_XY_DIR -1.f
#define ACTION_COORD_ROT_DIR 1.f
#define pi 3.14159265358979323846f
#define BASE_LENGTH 210.0f
#define BASE_WIDTH 260.0f
#define MM_S2R_MIN (60.f/(2.f*30.0f*pi*.70710678f))
#define SLOWDOWN_RATE_2006 36.f
#define MAX_2006_SPEED 20000.f
#define BASEMOVE_SLEW_RATE 60.f
#define MOTOR_BUS_GROUP 0
static uint8_t field_reverse_x,field_reverse_y,move_to_arrive_count,field_limit,base_commanded;
static float nav_yaw_P=6,nav_yaw_error;
typedef struct {int16_t Out_Spd;} Motor_Ctrl_Node;
static Motor_Ctrl_Node base_move_node[4];
static float wheel_dir[4],wheel_w_dir[4],wheel_distance,last_wheel_speed[4];
volatile float base_body_vx,base_body_vy,base_body_w;
void BaseMove_BackRight(float,float,float);
void MotorNode_Update_Spd(int16_t s,Motor_Ctrl_Node*n){n->Out_Spd=s;}
void MotorList_Excute_RM_Group(int g,int r){(void)g;(void)r;}
'''
head='#ifndef RELATIVE_HOST_H\n#define RELATIVE_HOST_H\n'+head+'\n#endif\n'
prefix=data['MAIN'].split('int main(void){')[0].replace('for(int i=1;i<15;i++)d[15]^=d[i];','for(int i=1;i<15;i++){d[15]^=d[i];}').replace('void BaseMove_P2P(float a,float b,float c){(void)a;(void)b;(void)c;}','')
extra=r'''
uint8_t AgvField_FilterBodyMotion(float*x,float*y,float*w){(void)x;(void)y;(void)w;return 1;}
'''
motion=(ROOT/'USER/action_localization.c').read_text(encoding='utf-8')
base=(ROOT/'RCSLIB/RCS_BaseMove.c').read_text(encoding='utf-8')
parts=''.join(fn(base,n)for n in ('Wheel_Init','BaseMove_Output','BaseMove_P2P','BaseMove_BackRight'))
parts+=motion[motion.index('typedef struct\n{\n    uint32_t sample_us'):motion.index('void Action_Localization_ResetArrival')]
parts+=''.join(fn(motion,n)for n in ('Action_Localization_Limit_Angle','Action_Localization_ResetArrival','Action_Localization_FieldVelocityToBody','Action_MoveTo','Action_Localization_RelativeMoveTo'))
parts+=fn(motion,'Action_Localization_LongitudinalMoveTo')
main=r'''
static void near(float a,float b){if(fabsf(a-b)>.08f){printf("expected %.3f got %.3f\n",b,a);fflush(stdout);}assert(fabsf(a-b)<.08f);}
/* Independent physical inverse of the four wheel projections: right/front.
 * Motor positive: left forward, right backward, actual IDs LF/RF/RR/LR=1234.
 * Measured on 2026-12-13: RPM(+,+,-,-) moves left / decreases localization Y.
 * This lateral sign is from the real trace, not inferred from the old mixer. */
static void body(float*right,float*front){
 float w[4],k=.70710678f*MM_S2R_MIN*SLOWDOWN_RATE_2006;
 for(int i=0;i<4;i++)w[i]=base_move_node[i].Out_Spd;
 *right=-(w[0]+w[1]-w[2]-w[3])/(4*k);
 *front=(w[0]-w[1]-w[2]+w[3])/(4*k);
}
/* Supply backend coordinates through the real Loc transform; no control helper in the plant. */
static void pose(float x,float y,float yaw){
 float a=(anchor.yaw-zero.yaw)*DEG2RAD,c=cosf(a),s=sinf(a);
 float dx=x-anchor.x,dy=y-anchor.y;
 float fx=zero.x+c*dx+s*dy,fy=zero.y-s*dx+c*dy;
 a=field_rot_deg*DEG2RAD;c=cosf(a);s=sinf(a);
 now+=5000;action(c*fx+s*fy,-s*fx+c*fy,yaw+zero.yaw-anchor.yaw);
 near(loc_x,x);near(loc_y,y);near(remainderf(loc_yaw-yaw,360),0);
}
int main(void){
 Wheel_Init();field_limit=3; // Each direction assertion warms the actual wheel ramp before reading.
 for(int zone=1;zone<=2;zone++)for(int rot=0;rot<3;rot++)for(int h=0;h<4;h++){
  Loc_Init();field_rot_deg=rot==0?45:rot==1?0:-30;
  zone2_x=210;zone2_y=-90;zone2_yaw=37;
  action(100,200,19);Loc_Zero(zone);Loc_Update();
  float yaw=h*90.f;pose(12,-7,yaw);
  for(int axis=0;axis<2;axis++)for(int sign=-1;sign<=1;sign+=2){
   BaseMove_P2P(0,0,0);float dx=axis?0:sign*5.f,dy=axis?sign*5.f:0;
   Action_Localization_ResetArrival();for(int n=0;n<100;n++)Action_Localization_RelativeMoveTo(loc_x+dx,loc_y+dy,yaw,50,.4f);
   float right,front;body(&right,&front);
   float a=yaw*DEG2RAD,back=cosf(a)*dx+sinf(a)*dy,side=-sinf(a)*dx+cosf(a)*dy;
   float v=.8f*sqrtf(600.f*5.f)/5.f;
   near(right,side*v);near(front,-back*v);
   for(int n=0;n<100;n++)Action_Localization_LongitudinalMoveTo(loc_x+dx,loc_y+dy,yaw,50,.4f);
   body(&right,&front);near(right,0);near(front,-back*v);
  }
 }
 Loc_Init();field_rot_deg=45;action(0,0,0);Loc_Zero(1);Loc_Update();field_limit=0;
 for(int trial=0;trial<6;trial++){
  float gx=loc_x+(trial%2?0:5),gy=loc_y+(trial%2?10:0);int done=0;
  Action_Localization_ResetArrival();
  for(int n=0;n<4000;n++){
   done=Action_Localization_RelativeMoveTo(gx,gy,0,50,.4f);float right,front;body(&right,&front);
   float a=loc_yaw*DEG2RAD;
   float dx=cosf(a)*(-front)-sinf(a)*right,dy=sinf(a)*(-front)+cosf(a)*right;
   pose(loc_x+dx*.005f,loc_y+dy*.005f,0);if(done)break;
  }
  assert(done);assert(fabsf(loc_x-gx)<=.51f&&fabsf(loc_y-gy)<=.51f);
 }
 // Screenshot after stop: target(5,0), pose(-91.2,37.6,-.4). Must command toward +X/-Y.
 pose(-91.2f,37.6f,-.4f);BaseMove_P2P(0,0,0);field_limit=3;
 for(int n=0;n<100;n++){Action_Localization_RelativeMoveTo(5,0,0,50,.4f);}
 float right,front;body(&right,&front);
 assert(right<0&&front<0);
 puts("PASS actual Loc/controller/wheel mixer: 96 direction cases, repeated +X5/+Y10 convergence in declared physical model, screenshot correction points back/right error toward goal; real hardware still unverified");
}
'''
with tempfile.TemporaryDirectory(prefix='relative_axes_')as d:
 p=Path(d)
 for n,b in [('loc_source.c','USER'),('loc_source.h','USER'),('G431_GPS.c','RCSLIB')]:shutil.copy2(ROOT/b/n,p/n)
 (p/'host.h').write_text(head,encoding='utf-8')
 for name in ['action_localization.h','G431_GPS.h','GPS_Action.h','agv_mission.h','agv_actions.h','eye_station.h','rcs.h','route_exec.h']:(p/name).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(prefix+extra+parts+main,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-Wno-unused-variable','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
