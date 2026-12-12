"""Compile the real current dispatcher; reproduce and prevent chassis/mechanism frame interference."""
from pathlib import Path
import re, shutil, subprocess, tempfile

D = Path(__file__).resolve().parents[1]
source = (D/'RCSLIB/RCS_Motor_Upctrl.c').read_bytes().decode('gb18030', errors='replace')
def function(name):
    match = re.search(r'^(?:static inline )?void '+name+r'\([^\n]*\)\s*\{', source, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]

stub = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CAN_GROUP_1 0
#define CAN_GROUP_2 1
#define CTRL_LIST_GROUP_COUNT 2
#define ESC_C610 1
#define ESC_C620 2
#define ESC_GM6020 3
typedef struct {uint8_t ESC_Type,CAN_ID;int16_t Current;} Motor_Ctrl_Node;
typedef struct {uint8_t List_Len;Motor_Ctrl_Node *Node_Ctrl[8];} List;
List CtrlList[2];uint8_t Teleport_Status[2];
int16_t RMESC_Current[2][9],GM6020_Current[2][9];
int lift_sent[32],ext_sent[32],mechanism_frames,wheel_frames;
#define __NOP() ((void)0)
void Motor_Send_ADD(int16_t a,int16_t b,int16_t c,int16_t d){(void)c;(void)d;lift_sent[mechanism_frames]=a;ext_sent[mechanism_frames++]=b;}
void Motor_Send(int16_t a,int16_t b,int16_t c,int16_t d){(void)a;(void)b;(void)c;(void)d;wheel_frames++;}
void Motor_Send2_ADD(int16_t a,int16_t b,int16_t c,int16_t d){Motor_Send_ADD(a,b,c,d);}
void Motor_Send2(int16_t a,int16_t b,int16_t c,int16_t d){Motor_Send(a,b,c,d);}
void Motor_Send_6020(int16_t a,int16_t b,int16_t c,int16_t d){(void)a;(void)b;(void)c;(void)d;}
void Motor_Send_6020_ADD(int16_t a,int16_t b,int16_t c){(void)a;(void)b;(void)c;}
void Motor_Send2_6020(int16_t a,int16_t b,int16_t c,int16_t d){Motor_Send_6020(a,b,c,d);}
void Motor_Send2_6020_ADD(int16_t a,int16_t b,int16_t c){Motor_Send_6020_ADD(a,b,c);}
static inline void Excute_VESC_Output(uint8_t c,Motor_Ctrl_Node *n){(void)c;(void)n;}
'''
main = r'''
int checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line%d: %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void){
 Motor_Ctrl_Node nodes[6]={{1,1,0},{1,2,0},{1,3,0},{1,4,0},{1,5,1600},{1,6,900}};
 CtrlList[0].List_Len=6;for(int i=0;i<6;i++)CtrlList[0].Node_Ctrl[i]=&nodes[i];
 MotorList_Excute(0);CHECK(mechanism_frames==1&&lift_sent[0]==1600);
 nodes[0].Current=100;MotorList_Excute(0);
 CHECK(mechanism_frames==2&&lift_sent[1]==0&&ext_sent[1]==0);
 puts("REPRODUCED: chassis all-node send replaces lift/ext current by zero");
 @GROUP_CHECKS@
 printf("PASS: %d motor group checks\n",checks);
}
'''
names = ['Reset_RMESC_OutputCurrent','Update_RMESC_OutputCurrent','Excute_RMESC_OutputCurrent','MotorList_Excute']
assert b'MotorList_Excute_RM_Group(MOTOR_BUS_GROUP, 1U)' in (D/'RCSLIB/RCS_BaseMove.c').read_bytes()
assert 'MotorList_Excute_RM_Group(MOTOR_BUS_GROUP, 5U)' in (D/'USER/mechanism_control.c').read_text(encoding='utf-8')
assert 'Motor_Send_ADD(' not in (D/'USER/UpctrlTask.c').read_text(encoding='utf-8')
group_checks = ''
if 'void MotorList_Excute_RM_Group(' in source:
    names.append('MotorList_Excute_RM_Group')
    group_checks = r'''
 mechanism_frames=wheel_frames=0;
 nodes[4].Current=1600;nodes[5].Current=900;
 MotorList_Excute_RM_Group(0,5);CHECK(mechanism_frames==1&&wheel_frames==0&&lift_sent[0]==1600);
 nodes[0].Current=100;
 MotorList_Excute_RM_Group(0,1);CHECK(mechanism_frames==1&&wheel_frames==1);
 CHECK(RMESC_Current[0][5]==1600&&RMESC_Current[0][6]==900);
 nodes[4].Current=1800;nodes[5].Current=800;
 MotorList_Excute_RM_Group(0,1);CHECK(nodes[4].Current==1800&&nodes[5].Current==800);
 MotorList_Excute_RM_Group(0,5);CHECK(mechanism_frames==2&&lift_sent[1]==1800&&ext_sent[1]==800);
 MotorList_Excute_RM_Group(0,4);MotorList_Excute_RM_Group(2,5);CHECK(mechanism_frames==2&&wheel_frames==2);
 /* All four wheel values are consumed together; stop cannot send a mechanism frame. */
 for(int i=0;i<4;i++)nodes[i].Current=0;
 MotorList_Excute_RM_Group(0,1);CHECK(mechanism_frames==2&&wheel_frames==3);
 CHECK(RMESC_Current[0][5]==1800&&RMESC_Current[0][6]==800);
 CtrlList[1]=CtrlList[0];nodes[4].Current=-1200;nodes[5].Current=-700;
 MotorList_Excute_RM_Group(1,5);CHECK(mechanism_frames==3&&lift_sent[2]==-1200&&ext_sent[2]==-700);
 CHECK(RMESC_Current[0][5]==1800&&RMESC_Current[1][5]==-1200);
'''
T = Path(tempfile.mkdtemp(prefix='agv-motor-group-'))
(T/'test.c').write_text(stub+'\n'.join(function(n) for n in names)+main.replace('@GROUP_CHECKS@', group_checks), encoding='utf-8')
build = subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra',str(T/'test.c'),'-o',str(T/'test.exe')],capture_output=True,text=True,encoding='utf-8',errors='replace')
print(build.stderr)
if build.returncode:raise SystemExit(build.returncode)
run = subprocess.run([str(T/'test.exe')],capture_output=True,text=True)
print(run.stdout,run.stderr)
raise SystemExit(run.returncode)
