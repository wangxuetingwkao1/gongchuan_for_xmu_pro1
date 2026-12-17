"""Regression of old wire frames against the actual byte parser/TX queue."""
from pathlib import Path
import tempfile,shutil,subprocess
ROOT=Path(__file__).resolve().parents[2]
HEAD=r'''
#ifndef WIRE_HOST_H
#define WIRE_HOST_H
#include <stdint.h>
#include <stddef.h>
#define SET 1
#define ENABLE 1
#define DISABLE 0
#define USART_IT_TXE 1
#define USART_IT_RXNE 2
#define VISION_PRI 1
#define RCS_USART_Config(...) ((void)0)
#define __DMB() ((void)0)
typedef struct {int a;} USART_TypeDef;
typedef struct {USART_TypeDef*USARTx;int GPIOx,GPIO_Pin_Tx,GPIO_Pin_Rx;} RCS_PIN_USART;
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __enable_irq(void){}
uint32_t RTOS_Get_RealTime_Us(void);
void USART_ITConfig(USART_TypeDef*,int,int);int USART_GetITStatus(USART_TypeDef*,int);
void USART_SendData(USART_TypeDef*,uint8_t);int RCS_USART_Accept_Char(USART_TypeDef*);
void USART_ClearITPendingBit(USART_TypeDef*,int);
#endif
'''
MAIN=r'''
#include "host.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "vision_comm.c"
static USART_TypeDef uart;static uint8_t tx[1024];static int tx_n,tx_on;
uint32_t RTOS_Get_RealTime_Us(void){return 123000;}
void USART_ITConfig(USART_TypeDef*u,int i,int e){(void)u;if(i==USART_IT_TXE)tx_on=e;}
int USART_GetITStatus(USART_TypeDef*u,int i){(void)u;return i==USART_IT_TXE&&tx_on;}
void USART_SendData(USART_TypeDef*u,uint8_t b){(void)u;tx[tx_n++]=b;}
int RCS_USART_Accept_Char(USART_TypeDef*u){(void)u;return 0;}
void USART_ClearITPendingBit(USART_TypeDef*u,int i){(void)u;(void)i;}
static void receive(uint8_t code,uint8_t n,int bad){
 uint8_t d[12]={0xff,0,1,2,3,0xff,5,6,7,8};uint8_t sum=code;
 Vision_Comm_Receive_Byte(0x39);Vision_Comm_Receive_Byte(code);
 for(uint8_t i=0;i<n;i++){Vision_Comm_Receive_Byte(d[i]);sum^=d[i];}
 Vision_Comm_Receive_Byte(sum^(bad?1:0));Vision_Comm_Receive_Byte(0xff);
 Vision_Comm_Rx f;uint32_t stamp;
 if(bad){assert(!Vision_Comm_Pop(&f,&stamp));return;}
 assert(Vision_Comm_Pop(&f,&stamp));assert(stamp==123000&&f.function_code==code&&f.payload_len==n&&!memcmp(f.payload,d,n));
}
static void flush(void){int limit=1024;while(tx_on&&--limit)Vision_Comm_IRQHandler();assert(limit>0);}
static void receive_yaw_sentinel(void){
 uint8_t d[12]={0x0b,0x01,0x21,0x03,0x19,0x00,0xf4,0xff,0xff,0x7f,0x02,0x00};
 uint8_t sum=0x35;
 Vision_Comm_Receive_Byte(0x39);Vision_Comm_Receive_Byte(0x35);
 for(uint8_t i=0;i<12;i++){Vision_Comm_Receive_Byte(d[i]);sum^=d[i];}
 Vision_Comm_Receive_Byte(sum);Vision_Comm_Receive_Byte(0xff);
 Vision_Comm_Rx f;uint32_t stamp;
 assert(Vision_Comm_Pop(&f,&stamp));
 assert(stamp==123000&&f.function_code==0x35&&f.payload_len==12&&!memcmp(f.payload,d,12));
}
int main(void){
 Vision_Comm_Init((RCS_PIN_USART){&uart,1,8,9});
 uint8_t short_codes[]={0x21,0x22,0x23,0x43,0x45,0x38};
 for(unsigned i=0;i<sizeof(short_codes);i++)receive(short_codes[i],6,0);
 uint8_t long_codes[]={0x31,0x33,0x36};
 for(unsigned i=0;i<sizeof(long_codes);i++)receive(long_codes[i],10,0);
 receive(0x35,12,0);receive(0x35,12,1);receive_yaw_sentinel();
 receive(0x31,10,1);assert(vision_comm_rx.xor_error_count==2);
 uint8_t responses[]={0x39,0x40,0x43,0x45};
 for(unsigned i=0;i<sizeof(responses);i++){
  tx_n=0;Vision_Comm_Send_Response((Vision_Comm_Response)responses[i]);flush();
  assert(tx_n==4&&tx[0]==responses[i]&&tx[1]==255&&tx[2]==255&&tx[3]==responses[i]);
 }
 uint8_t p[6]={7,1,0,3,0,0};tx_n=0;Vision_Comm_Send_Command(0x24,p);flush();
 assert(tx_n==10&&tx[0]==0x39&&tx[1]==0x24&&!memcmp(tx+2,p,6)&&tx[9]==255);
 puts("PASS: legacy21/22/23/31/33/43/45 formats, FF inside payload, XOR failure, exact four-byte39/40/43/45, unchanged24 framing, additive35/36");
}
'''
with tempfile.TemporaryDirectory(prefix='eye_wire_') as directory:
 t=Path(directory)
 for n in ['vision_comm.c','vision_comm.h']:shutil.copy2(ROOT/'USER'/n,t/n)
 (t/'host.h').write_text(HEAD,'utf8')
 for n in ['RCS_Pin_Mapping.h','rcs.h']:(t/n).write_text('#include "host.h"\n','utf8')
 (t/'test.c').write_text(MAIN,'utf8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(t),str(t/'test.c'),'-o',str(t/'test.exe')],check=True)
 subprocess.run([str(t/'test.exe')],check=True)
