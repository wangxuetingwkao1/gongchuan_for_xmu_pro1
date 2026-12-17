"""Actual VisCmd dispatch: deleted38 has no business or liveness effect."""
from pathlib import Path
import tempfile
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
HEADER = r'''
#ifndef HOST_H
#define HOST_H
#include <stdint.h>
#include <math.h>
typedef struct {float x,y,z;} Vec3;
typedef struct {float Servo_angle;} Servo;
extern Servo gimbal_servo;
#define VISION_COMM_PAYLOAD_SIZE 6
#define VISION_COMM_FRAME_COMMAND 1
#define CMD_BAD 1
#define CMD_OK 0
typedef struct {uint8_t function_code,payload[12],payload_len,last_frame_type,qr_length;char qr_text[61];} Vision_Comm_Rx;
typedef uint8_t Vision_Comm_Response;
void RouteExec_OnRx(uint32_t);
uint8_t RouteExec_OnFrame(uint8_t,const uint8_t*,uint8_t);
void AgvMission_OnQr(const void*,uint8_t);
void EyeStation_OnQr(const char*,uint8_t);
void AgvMission_Stop(void);
uint8_t EyeLink_Frame(uint8_t,const uint8_t*,uint8_t,uint32_t);
uint8_t Vision_Comm_Pop(Vision_Comm_Rx*,uint32_t*);
void Vision_Comm_Send_Response(Vision_Comm_Response);
#endif
'''
MAIN = r'''
#include "host.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
Servo gimbal_servo={12};static unsigned rx,commands,stops,observations;
void RouteExec_OnRx(uint32_t n){(void)n;rx++;}
uint8_t RouteExec_OnFrame(uint8_t c,const uint8_t*d,uint8_t l){(void)c;(void)d;(void)l;commands++;return 0;}
void AgvMission_OnQr(const void*d,uint8_t l){(void)d;(void)l;}
void EyeStation_OnQr(const char*d,uint8_t l){(void)d;(void)l;}
void AgvMission_Stop(void){stops++;}
static unsigned verifies;
uint8_t EyeVerify_Frame(const uint8_t*d,uint8_t l,uint32_t n){(void)d;assert(l==6&&n==250);verifies++;return 1;}
uint8_t EyeLink_Frame(uint8_t c,const uint8_t*d,uint8_t l,uint32_t n){(void)d;(void)n;assert(c==0x35&&l==12);observations++;return 1;}
uint8_t Vision_Comm_Pop(Vision_Comm_Rx*f,uint32_t*n){(void)f;(void)n;return 0;}
void Vision_Comm_Send_Response(Vision_Comm_Response r){(void)r;}
#include "vision_cmd.c"
int main(void){
 Vision_Comm_Rx f={0};f.function_code=0x38;f.payload_len=6;f.last_frame_type=1;f.payload[0]=3;
 VisCmd_Process(&f,100);assert(rx==0&&commands==0&&stops==0);
 f.function_code=0x35;f.payload_len=12;VisCmd_Process(&f,200);
 assert(rx==1&&commands==1&&observations==1);
 f.function_code=0x37;f.payload_len=6;VisCmd_Process(&f,250);
 assert(verifies==1&&observations==1);
 memset(f.payload,0,12);f.function_code=0x33;f.payload_len=10;
 f.payload[0]=0xfb;f.payload[1]=255;f.payload[2]=10;f.payload[4]=3;
 VisCmd_Process(&f,300);assert(obj_cam.x==-5&&obj_cam.y==10&&obj_target_index==3&&obj_cnt==1);
 f.function_code=0x31;VisCmd_Process(&f,400);assert(ring_off.x==-5&&ring_id==3&&ring_cnt==1);
 f.payload_len=9;VisCmd_Process(&f,500);assert(cmd_err==CMD_BAD&&ring_cnt==1);
 puts("PASS actual VisCmd: deleted38 ignored before keepalive/dispatch, 16B35 passed intact, legacy14B31/33 preserve slot and coordinates");
}
'''
with tempfile.TemporaryDirectory(prefix='agv_business_') as folder:
    target = Path(folder)
    shutil.copy2(ROOT/'USER/vision_cmd.c', target/'vision_cmd.c')
    (target/'host.h').write_text(HEADER, encoding='utf-8')
    for name in ['vision_cmd.h', 'route_exec.h', 'eye_link.h', 'eye_station.h',
                 'rcs.h', 'agv_mission.h', 'mechanism_control.h', 'screen_hmi.h']:
        (target/name).write_text('#include "host.h"\n', encoding='utf-8')
    (target/'test.c').write_text(MAIN, encoding='utf-8')
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Werror', '-I', str(target),
                    str(target/'test.c'), '-o', str(target/'test.exe')], check=True)
    subprocess.run([str(target/'test.exe')], check=True)
