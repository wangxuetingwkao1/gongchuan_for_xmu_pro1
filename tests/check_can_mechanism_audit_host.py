"""Exercise the production CAN timer path; audit must never change a command."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

D = Path(__file__).resolve().parents[1]
source = (D / 'RCSLIB/RCS_CAN_Interface.c').read_text(encoding='utf-8')
def function(name):
    match = re.search(r'^static void ' + name + r'\([^\n]*\)\s*\{', source, re.M)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[match.start():end]

stub = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#define CAN_Id_Standard 0U
#define CAN_TxStatus_NoMailBox 4U
#define CAN1_BUFFER_TIMER 7
#define TIM_IT_Update 1
#define QUENE_MEMBER_EMPTY 0
typedef struct {uint32_t IDE,StdId,DLC;uint8_t Data[8];} RCS_CAN2B_DATA_FM_TX;
typedef struct {uint32_t ESR,TSR;} Can;
Can peripheral={0x12,0x34};
#define CAN1 (&peripheral)
int CAN1_Tx_Buffer,available=1,stops,clears,sends;
uint8_t mailbox;
RCS_CAN2B_DATA_FM_TX frame,wire;
volatile int16_t can1_lift_queue_cur,can1_lift_mailbox_cur;
volatile uint32_t can1_mech_queue_count,can1_mech_mailbox_count;
volatile uint32_t can1_lift_zero_count,can1_mech_busy_count,can1_mech_esr,can1_mech_tsr;
void* Quene_Quit_Member(int*q){(void)q;return available?&frame:0;}
void StopTimer(int timer){(void)timer;stops++;}
void TIM_ClearITPendingBit(int timer,int bit){(void)timer;(void)bit;clears++;}
uint8_t CAN_Transmit(Can*c,RCS_CAN2B_DATA_FM_TX*f){(void)c;wire=*f;sends++;return mailbox;}
#define CHECK(x) do{if(!(x)){fprintf(stderr,"line%d: %s\n",__LINE__,#x);exit(1);}}while(0)
'''
main = r'''
int main(void){
 frame.IDE=0;frame.StdId=0x1FF;frame.DLC=8;
 frame.Data[0]=0x06;frame.Data[1]=0x40; /* +1600 */
 CAN1_Buffer_Tx_Isr();CHECK(can1_lift_mailbox_cur==1600&&can1_mech_mailbox_count==1&&sends==1);
 CHECK(!memcmp(&frame,&wire,sizeof(frame))&&can1_mech_esr==0x12&&can1_mech_tsr==0x34);
 frame.Data[0]=frame.Data[1]=0;
 CAN1_Buffer_Tx_Isr();CHECK(can1_lift_mailbox_cur==0&&can1_lift_zero_count==1);
 mailbox=4;frame.Data[0]=0x06;frame.Data[1]=0x40;
 CAN1_Buffer_Tx_Isr();CHECK(can1_mech_busy_count==1&&can1_mech_mailbox_count==2&&can1_lift_mailbox_cur==0);
 mailbox=1;frame.Data[0]=0xF9;frame.Data[1]=0xC0; /* -1600 */
 CAN1_Buffer_Tx_Isr();CHECK(can1_lift_mailbox_cur==-1600&&can1_mech_mailbox_count==3&&can1_lift_zero_count==1);
 frame.StdId=0x200;CAN1_Buffer_Tx_Isr();CHECK(can1_mech_mailbox_count==3&&sends==5);
 available=0;CAN1_Buffer_Tx_Isr();CHECK(stops==1&&sends==5&&clears==6);
 puts("PASS: production CAN timer audit distinguishes signed/nonzero/zero commands, mailbox full and unrelated frames; payload and send count unchanged");
}
'''
temp = Path(tempfile.mkdtemp(prefix='agv-can-audit-'))
cfile = temp / 'test.c'; exe = temp / 'test.exe'
cfile.write_text(stub+function('CAN1_Mech_Record')+function('CAN1_Buffer_Tx_Isr')+main,encoding='utf-8')
build=subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra','-Werror',str(cfile),'-o',str(exe)],capture_output=True,text=True)
if build.returncode: print(build.stderr); raise SystemExit(build.returncode)
result=subprocess.run([str(exe)],capture_output=True,text=True)
print(result.stdout,result.stderr)
raise SystemExit(result.returncode)
