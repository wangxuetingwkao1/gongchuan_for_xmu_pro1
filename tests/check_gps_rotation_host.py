"""Verify reversed module XY through the production UART parser and center correction."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
temporary = Path(tempfile.mkdtemp(prefix='agv-gps-rotation-'))
for name in ('GPS_Action.c', 'GPS_Action.h'):
    shutil.copy2(root / 'RCSLIB' / name, temporary / name)

(temporary / 'rcs.h').write_text(r'''
#ifndef RCS_H
#define RCS_H
#include <stdint.h>
#include <math.h>
#define DEG2RAD 0.017453292519943295f
#define USART_IT_RXNE 1
#define SET 1
typedef struct {void *USARTx, *GPIOx; uint32_t GPIO_Pin_Tx, GPIO_Pin_Rx;} RCS_PIN_USART;
void RCS_USART_Config(void *, void *, uint32_t, uint32_t, void (*)(void), uint32_t, int);
int USART_GetITStatus(void *, int);
uint8_t USART_ReceiveData(void *);
uint32_t RTOS_Get_RealTime_Us(void);
void delay_ms(int);
#endif
''', encoding='utf-8')

(temporary / 'test.c').write_text(r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "GPS_Action.h"
static void (*receive_irq)(void);
static uint8_t incoming;
static uint32_t now = 1000000;
static int checks;
#define CHECK(x) do {checks++; if (!(x)) {fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);exit(1);}} while(0)
void RCS_USART_Config(void *a,void *b,uint32_t c,uint32_t d,void (*irq)(void),uint32_t baud,int pri)
{(void)a;(void)b;(void)c;(void)d;(void)pri;CHECK(baud==115200);receive_irq=irq;}
int USART_GetITStatus(void *p,int flag){(void)p;(void)flag;return SET;}
uint8_t USART_ReceiveData(void *p){(void)p;return incoming;}
uint32_t RTOS_Get_RealTime_Us(void){return now;}
void delay_ms(int ms){(void)ms;}
static void send_pose(float x,float y,float yaw)
{
    float payload[6]={yaw,0,0,x,y,0};
    uint8_t frame[28]={0x0d,0x0a};
    memcpy(frame+2,payload,sizeof(payload));frame[26]=0x0a;frame[27]=0x0d;
    now+=5000;
    for(unsigned i=0;i<sizeof(frame);i++){incoming=frame[i];receive_irq();}
}
int main(void)
{
    const RCS_PIN_USART uart={(void *)1,0,0,0};
    GPS_Action_Init(uart);
    CHECK(gps_action_rx_count==0);
    const float rad=135*DEG2RAD, c=cosf(rad),s=sinf(rad);
    const float headings[]={0,30,90,179,-179,-90};
    const float targets[][2]={{0,0},{1100,0},{90,-1030},{1914.686f,-1095.903f}};
    for(unsigned h=0;h<sizeof(headings)/sizeof(headings[0]);h++)
    {
        float yaw=headings[h],r=yaw*DEG2RAD;
        for(unsigned p=0;p<sizeof(targets)/sizeof(targets[0]);p++)
        {
            float x=targets[p][0],y=targets[p][1];
            /* Original sensor coordinates include its rotating lever arm. */
            float old_x=-c*x+s*y+47*cosf(r)-27*sinf(r)-47;
            float old_y=-s*x-c*y+47*sinf(r)+27*cosf(r)-27;
            uint32_t before=gps_action_rx_count;
            send_pose(-old_x,-old_y,yaw);
            CHECK(gps_action_rx_count==before+1&&gps_action_rx_us==now);
            CHECK(fabsf(Get_GPS_Action_X()-x)<.002f);
            CHECK(fabsf(Get_GPS_Action_Y()-y)<.002f);
            CHECK(Get_GPS_Action_Z()==yaw);
            CHECK(Get_GPS_Action_Raw_X()==-old_x&&Get_GPS_Action_Raw_Y()==-old_y);
        }
    }
    printf("PASS: %d GPS UART checks; reversed XY preserves old route points and yaw; pure rotation keeps center fixed\n",checks);
}
''', encoding='utf-8')

executable = temporary / 'test.exe'
subprocess.run([shutil.which('gcc') or 'gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                str(temporary / 'test.c'), str(temporary / 'GPS_Action.c'), '-lm',
                '-o', str(executable)], check=True)
subprocess.run([str(executable)], check=True)
