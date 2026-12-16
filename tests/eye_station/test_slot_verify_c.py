"""Actual 0x2C/0x37 state machine: matching, retry, timeout, cancellation, idempotency."""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
src=(ROOT/'USER/eye_link.c').read_text(encoding='utf-8-sig')
src=src[src.index('/* 0x2C/0x37'):]
test=r"""
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
uint8_t eye_verify_cmd;
static uint32_t us;
static int sent;
static uint8_t payload[6];
uint32_t RTOS_Get_RealTime_Us(void){return us;}
uint8_t Vision_Comm_Send_Data(uint8_t code,const uint8_t*d,uint8_t len){
 assert(code==0x2c&&len==6);memcpy(payload,d,6);sent++;return 1;
}
"""+src+r"""
int main(void){
 EyeVerify_Begin(1,2,2,4);EyeVerify_Update(0);
 assert(sent==1 && payload[0]==1 && payload[1]==1 && payload[2]==2 && payload[3]==2 && payload[4]==4);
 uint8_t sum=.0;for(int i=0;i<6;i++)sum^=payload[i];assert((sum^0x2c)==0x28);
 uint8_t reply[6]={1,1,2,2,4,0};
 reply[0]=2;assert(!EyeVerify_Frame(reply,6,10)&&eye_verify_state==1);reply[0]=1;
 us=1000000;EyeVerify_Update(us);assert(sent==2&&eye_verify_retries==1);
 us=2000000;EyeVerify_Update(us);assert(sent==3&&eye_verify_retries==2);
 assert(EyeVerify_Frame(reply,6,us+1)&&eye_verify_state==2);
 assert(!EyeVerify_Frame(reply,6,us+2)); // repeated pass cannot advance another item
 EyeVerify_Begin(1,3,3,6);EyeVerify_Update(us);
 memcpy(reply,payload,4);reply[4]=0;reply[5]=1;
 assert(EyeVerify_Frame(reply,6,us+1)&&eye_verify_state==3);
 int before=sent;us+=2000000;EyeVerify_Update(us);assert(sent==before);
 EyeVerify_Begin(2,1,1,1);EyeVerify_Update(us);
 memcpy(reply,payload,4);reply[4]=1;reply[5]=0;
 us+=3000000;assert(!EyeVerify_Frame(reply,6,us));EyeVerify_Update(us);assert(eye_verify_state==4);
 EyeVerify_Cancel();assert(eye_verify_state==0);assert(!EyeVerify_Frame(reply,6,us));
 eye_verify_seq=255;EyeVerify_Begin(2,1,1,2);assert(eye_verify_seq==1);EyeVerify_Update(us);
 memcpy(reply,payload,4);reply[4]=1;reply[5]=0;
 assert(EyeVerify_Frame(reply,6,us+1)&&eye_verify_state==3); // wrong seen color fails
 EyeVerify_Begin(1,1,1,0);assert(eye_verify_state==3);
 puts("PASS slot verification: sample XOR, seq wrap, match, duplicate, wrong color, two retries, rejection, timeout, cancellation");
}
"""
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'test.c').write_text(test,encoding='utf8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','test.c','-o','test.exe'],cwd=d,check=True)
 subprocess.run([str(p/'test.exe')],check=True)
