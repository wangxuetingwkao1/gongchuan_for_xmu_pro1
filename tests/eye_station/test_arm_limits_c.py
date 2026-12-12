"""Real motor position/speed entry functions + actual arm limit functions, no CAN."""
from pathlib import Path
import re,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
def function(source,signature):
 start=source.index(signature);begin=source.index('{',start);level=1;i=begin+1
 while level:
  if source[i]=='{':level+=1
  elif source[i]=='}':level-=1
  i+=1
 return source[start:i]+'\n'
arm=(ROOT/'USER/arm_motor.c').read_text(encoding='utf-8')
assert 'MotorNode_SetLimitHooks(ArmMotor_LimitAngle, ArmMotor_LimitSpeed)' in arm
limits=arm[arm.index('float ArmMotor_LimitMm('):arm.index('void ArmMotor_Init(')]
rcs=(ROOT/'RCSLIB/RCS_Motor_Upctrl.c').read_bytes().decode('gbk')
head=r'''
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <stddef.h>
#define ARM_EXT_MAX_MM 139.98f
#define ARM_LIFT_MAX_MM 168.45f
#define CTRL_TYPE_CUR 1
#define CTRL_TYPE_RPM 2
#define CTRL_TYPE_POS 3
typedef struct {int unused;} PID_Struct;
typedef struct Node {
 float Out_Angle,Now_Angle,Max_UPos,Max_LPos,Angle;
 int16_t Out_Spd,Now_Speed,Max_USpd,Max_LSpd,Out_Current,Speed;
 uint8_t CAN_ID,Ctrl_Type,Use_Mech_PID;
 struct {uint8_t is_SpdProtect,is_PosProtect;} Now_CtrlStatus;
 PID_Struct *Motor_Angle_PID,*Motor_Speed_PID;
 float (*Get_Node_Angle)(uint8_t);int16_t (*Get_Node_Speed)(uint8_t);
} Motor_Ctrl_Node;
Motor_Ctrl_Node ext_motor,lift_motor,gimbal_motor;
float arm_ext_zero=12000,arm_lift_zero=-12000,ext_k=.008241833f,lift_k=.008241833f,ext_dir=-1,lift_dir=-1;
volatile float eye_ext_min=0,eye_ext_max=139.98f,eye_lift_min=0,eye_lift_max=168.45f;
uint8_t arm_ext_zeroed=1,arm_lift_zeroed=1;
static float angles[9];static int speed_calls;static PID_Struct position_pid,speed_pid;
float angle(uint8_t id){return angles[id];}
int16_t speed(uint8_t id){(void)id;return 0;}
float MotorNode_Get_Angle(Motor_Ctrl_Node*n){return angle(n->CAN_ID);}
float Mech_PID_Ctrl(float target,float now,PID_Struct*p){if(p==&position_pid)return fmaxf(-10000,fminf(10000,target-now));speed_calls++;return target-now+7;}
float PID_Normal_Ctrl(float t,float n,PID_Struct*p){return Mech_PID_Ctrl(t,n,p);}
void MotorNode_Update_Current(int16_t current,Motor_Ctrl_Node*n){n->Out_Current=current;}
static int Judge_MotorNode_isPosProtect(Motor_Ctrl_Node*n){(void)n;return 0;}
static float (*angle_limit_hook)(float,Motor_Ctrl_Node*);
static int16_t (*speed_limit_hook)(int16_t,Motor_Ctrl_Node*);
'''
main=r'''
static void near(float a,float b){assert(fabsf(a-b)<.01f);}
static void init(Motor_Ctrl_Node*n,uint8_t id){n->CAN_ID=id;n->Ctrl_Type=CTRL_TYPE_CUR;n->Use_Mech_PID=1;n->Get_Node_Angle=angle;n->Get_Node_Speed=speed;n->Motor_Angle_PID=&position_pid;n->Motor_Speed_PID=&speed_pid;}
static void check(Motor_Ctrl_Node*n,float zero,float k,float dir,float maximum){
 angles[n->CAN_ID]=zero+50/k*dir;
 MotorNode_Update_Angle(zero-20/k*dir,n);near((n->Out_Angle-zero)*k/dir,0);
 MotorNode_Update_Angle(zero+(maximum+20)/k*dir,n);near((n->Out_Angle-zero)*k/dir,maximum);
 angles[n->CAN_ID]=zero;
 MotorNode_Update_Spd((int16_t)(-100*dir),n);assert(n->Out_Spd==0&&n->Out_Current==7);
 MotorNode_Update_Spd((int16_t)(100*dir),n);assert(n->Out_Spd==(int16_t)(100*dir));
 angles[n->CAN_ID]=zero+maximum/k*dir;
 MotorNode_Update_Spd((int16_t)(100*dir),n);assert(n->Out_Spd==0&&n->Out_Current==7);
 MotorNode_Update_Spd((int16_t)(-100*dir),n);assert(n->Out_Spd==(int16_t)(-100*dir));
 angles[n->CAN_ID]=zero+(maximum+3)/k*dir;
 MotorNode_Update_Spd((int16_t)(100*dir),n);assert(n->Out_Spd==0);
 MotorNode_Update_Spd((int16_t)(-100*dir),n);assert(n->Out_Spd==(int16_t)(-100*dir));
 angles[n->CAN_ID]=zero-3/k*dir;
 MotorNode_Update_Spd((int16_t)(-100*dir),n);assert(n->Out_Spd==0);
 MotorNode_Update_Spd((int16_t)(100*dir),n);assert(n->Out_Spd==(int16_t)(100*dir));
}
int main(void){
 init(&ext_motor,6);init(&lift_motor,5);init(&gimbal_motor,7);
 MotorNode_SetLimitHooks(ArmMotor_LimitAngle,ArmMotor_LimitSpeed);
 for(int direction=-1;direction<=1;direction+=2){
  ext_dir=lift_dir=direction;
  check(&ext_motor,arm_ext_zero,ext_k,ext_dir,ARM_EXT_MAX_MM);
  check(&lift_motor,arm_lift_zero,lift_k,lift_dir,ARM_LIFT_MAX_MM);
 }
 // Editing a panel min negative or max beyond travel cannot defeat the physical software caps.
 eye_ext_min=-999;eye_ext_max=999;eye_lift_min=-999;eye_lift_max=999;
 near(ArmMotor_LimitMm(1,-100),0);near(ArmMotor_LimitMm(1,1000),139.98f);
 near(ArmMotor_LimitMm(2,-100),0);near(ArmMotor_LimitMm(2,1000),168.45f);
 eye_ext_min=10;eye_ext_max=120;near(ArmMotor_LimitMm(1,-100),10);near(ArmMotor_LimitMm(1,1000),120);
 arm_ext_zeroed=0;angles[6]=123;near(ArmMotor_LimitAngle(-999,&ext_motor),123);assert(ArmMotor_LimitSpeed(200,&ext_motor)==0);
 MotorNode_Update_Angle(1234,&gimbal_motor);near(gimbal_motor.Out_Angle,1234);
 MotorNode_Update_Spd(100,&gimbal_motor);assert(gimbal_motor.Out_Spd==100);
 assert(speed_calls>20);
 puts("PASS actual arm limits + motor PID entries: both signs, nonzero origins, position caps, outward speed blocked at/beyond all four bounds, inward recovery, zero-speed PID holding retained, panel cannot widen physical caps, gimbal unchanged");
}
'''
caps=(ROOT/'USER/arm_motor.h').read_text(encoding='utf-8')
for name in ('ARM_EXT_MAX_MM','ARM_LIFT_MAX_MM'):
 expected=re.search(r'#define '+name+r' (.+)',caps)[1]
 head=re.sub(r'#define '+name+r' [^\n]+','#define '+name+' '+expected,head)
code=head+limits+function(rcs,'void MotorNode_SetLimitHooks(')+function(rcs,'void MotorNode_Update_Spd(')+function(rcs,'void MotorNode_Update_Angle(')+main
with tempfile.TemporaryDirectory(prefix='arm_limits_')as folder:
 p=Path(folder);(p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror',str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
