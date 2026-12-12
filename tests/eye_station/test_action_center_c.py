"""实际Action字节解析和坐标getter：中心安装不能把航向漂移变成XY。"""
from pathlib import Path
import math, re, subprocess, tempfile
ROOT = Path(__file__).resolve().parents[2]
s = (ROOT / 'RCSLIB/GPS_Action.c').read_bytes().decode('utf-8', errors='replace')
def function(name):
    m = re.search(r'^(?:static )?(?:void|float) ' + name + r'\([^;]*?\)\s*\{', s, re.M)
    assert m, name
    i, depth = m.end(), 1
    while depth:
        depth += (s[i] == '{') - (s[i] == '}')
        i += 1
    return s[m.start():i]
macros = '\n'.join(re.findall(r'^#define ACTION_.*$', s, re.M))
decls = s[s.index('volatile float gps_action_raw_x'):s.index('/*---------------', s.index('RCS_PIN_USART ACTION_GPS_USART_MAP;'))]
head = r'''
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#define DEG2RAD (3.14159265358979323846f / 180.f)
#define SET 1
#define USART_IT_RXNE 1
typedef struct {int USARTx;} RCS_PIN_USART;
static uint8_t next_byte;
static uint32_t now;
int USART_GetITStatus(int port, int flag) {(void)port; (void)flag; return SET;}
uint8_t USART_ReceiveData(int port) {(void)port; return next_byte;}
uint32_t RTOS_Get_RealTime_Us(void) {return now;}
'''
main = r'''
static void byte(uint8_t b) { next_byte=b; GPS_Action_Interrupt(); }
static void frame(float x, float y, float yaw) {
    float v[6]={yaw,0,0,x,y,0}; uint8_t data[24]; memcpy(data,v,24);
    byte(13); byte(10); for(int i=0;i<24;i++) byte(data[i]); byte(10); byte(13);
}
static void near(float a,float b) { assert(fabsf(a-b)<.001f); }
int main(void) {
    near(gps_action_offset_x_mm,0); near(gps_action_offset_y_mm,0);
    now=100; frame(120,-35,0); float x=Get_GPS_Action_X(), y=Get_GPS_Action_Y();
    for(int angle=-180;angle<=180;angle+=5) {
        now++; frame(120,-35,(float)angle);
        near(Get_GPS_Action_Raw_X(),120); near(Get_GPS_Action_Raw_Y(),-35);
        near(Get_GPS_Action_Z(),(float)angle);
        near(Get_GPS_Action_X(),x); near(Get_GPS_Action_Y(),y);
        near(hypotf(Get_GPS_Action_X(),Get_GPS_Action_Y()),125);
    }
    for(int angle=-180;angle<=180;angle+=10) {
        frame(0,0,(float)angle); near(Get_GPS_Action_X(),0); near(Get_GPS_Action_Y(),0);
    }
    uint32_t n=gps_action_rx_count; frame(NAN,1,0);
    assert(gps_action_rx_count==n); near(Get_GPS_Action_Raw_X(),0);
    assert(gps_action_rx_us==now);
    puts("PASS actual Action parser/getters: centered offsets, unchanged XY across 73 headings, no accumulating transform, raw frame publication, invalid float rejected");
}
'''
parts = [function(n) for n in ('GPS_Action_Interrupt','Get_GPS_Action_X','Get_GPS_Action_Y','Get_GPS_Action_Z','Get_GPS_Action_Raw_X','Get_GPS_Action_Raw_Y')]
# Read-back constants use the exact production macros.
consts = '\n'.join(re.findall(r'^const float gps_action_offset_.*$',s,re.M))
with tempfile.TemporaryDirectory(prefix='action_center_') as d:
    q=Path(d); (q/'test.c').write_text(head+macros+'\n'+consts+'\n'+decls+'\n'.join(parts)+main,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror',str(q/'test.c'),'-lm','-o',str(q/'test.exe')],check=True)
    subprocess.run([str(q/'test.exe')],check=True)
