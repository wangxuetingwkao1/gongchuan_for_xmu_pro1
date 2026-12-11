"""Compile actual screen RX/event code; noise, split frame, FIFO, then UART notification elsewhere."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root/'USER/screen_hmi.c').read_text(encoding='utf-8')
temp = Path(tempfile.mkdtemp(prefix='agv-screen-rx-'))
def function(name):
    match = re.search(r'^(?:static )?(?:void|uint8_t) '+name+r'\([^{}]*?\)\s*\{',source,re.M)
    assert match, name
    end=match.end();depth=1
    while depth:
        depth+=(source[end]=='{')-(source[end]=='}');end+=1
    return source[match.start():end]
stub=r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define SCREEN_CMD_SIZE 48
#define SCREEN_EVT_QUEUE_SIZE 8
#define SCREEN_BTN_HEAD 0xA5
#define SCREEN_BTN_TAIL 0x5A
#define SCREEN_EVENT_BUTTON 1
typedef struct {uint8_t type,id;} Screen_Event;
static Screen_Event screen_evt_queue[SCREEN_EVT_QUEUE_SIZE];
static volatile uint8_t screen_evt_read,screen_evt_write,screen_rx_state,screen_rx_id;
static volatile uint32_t screen_rx_byte_count;
#define SCREEN_OBJ_GRAB_COUNT "n1"
#define SCREEN_OBJ_PLACE_COUNT "n2"
static uint32_t screen_grab_ok_count,screen_place_ok_count;
static char screen_last_command[128];
static void Screen_Enqueue(const char *cmd){snprintf(screen_last_command,sizeof(screen_last_command),"%s",cmd);}
void __DMB(void){}void __disable_irq(void){}void __enable_irq(void){}
uint32_t __get_PRIMASK(void){return 0;}
'''
header=(root/'USER/screen_hmi.h').read_text(encoding='utf-8')
trace_types=header[header.index('#define SCREEN_TRACE_DATA_SIZE'):header.index('void Screen_Trace_Service')]
trace_globals=source[source.index('static Screen_Trace_Record screen_trace_queue'):source.index('/* 显示缓存：')]
stub += trace_types+trace_globals+'static uint32_t clock_us;uint32_t RTOS_Get_RealTime_Us(void){return clock_us;}\n'
test=r'''
int checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"line %d: %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void){
 Screen_Event event;
 Screen_ReportGrabSuccess();CHECK(screen_grab_ok_count==1);
 CHECK(!strcmp(screen_last_command,"n1.val=1"));
 Screen_ReportPlaceSuccess();Screen_ReportPlaceSuccess();CHECK(screen_place_ok_count==2);
 CHECK(!strcmp(screen_last_command,"n2.val=2"));
 CHECK(!Screen_PopEvent(&event)&&!Screen_PopEvent(0));
 Screen_RxByte(0x66);Screen_RxByte(0xff);CHECK(!Screen_PopEvent(&event));
 Screen_RxByte(0xa5);CHECK(!Screen_PopEvent(&event));Screen_RxByte(1);CHECK(!Screen_PopEvent(&event));
 Screen_RxByte(0x5a);CHECK(Screen_PopEvent(&event)&&event.type==1&&event.id==1);
 CHECK(!Screen_PopEvent(&event));
 Screen_RxByte(0xa5);Screen_RxByte(1);Screen_RxByte(0);CHECK(!Screen_PopEvent(&event));
 for(uint8_t id=1;id<=8;id++){Screen_RxByte(0xa5);Screen_RxByte(id);Screen_RxByte(0x5a);}
 for(uint8_t id=1;id<=7;id++)CHECK(Screen_PopEvent(&event)&&event.id==id);
 CHECK(!Screen_PopEvent(&event));
 Screen_RxByte(0xa5);Screen_RxByte(3);Screen_RxByte(0x5a);
 CHECK(Screen_PopEvent(&event)&&event.id==3);
 /* Raw noise remains visible without a complete frame. */
 Screen_Trace_Record r;Screen_Trace_Stats stats;
 while(Screen_Trace_Pop(&r)){}
 clock_us=100000;Screen_RxByte(0x77);
 Screen_Trace_Service(clock_us+19999);CHECK(!Screen_Trace_Pop(&r));
 Screen_Trace_Service(clock_us+20000);CHECK(Screen_Trace_Pop(&r)&&r.kind==1&&r.length==1&&r.data[0]==0x77);
 CHECK(!Screen_Trace_Pop(0));
 /* A split button can produce two raw chunks, but only one business event. */
 Screen_RxByte(0xa5);Screen_Trace_Service(clock_us+20000);
 CHECK(Screen_Trace_Pop(&r)&&r.kind==1&&r.data[0]==0xa5);
 Screen_RxByte(1);Screen_RxByte(0x5a);
 CHECK(Screen_Trace_Pop(&r)&&r.kind==1&&r.length==2&&r.data[0]==1&&r.data[1]==0x5a);
 CHECK(Screen_Trace_Pop(&r)&&r.kind==2&&r.id==1&&r.result==1);
 CHECK(Screen_PopEvent(&event)&&event.id==1);
 /* Bad frame is recorded, never sent as a button. */
 Screen_RxByte(0xa5);Screen_RxByte(1);Screen_RxByte(0x00);
 CHECK(Screen_Trace_Pop(&r)&&r.kind==1&&r.length==3&&r.data[2]==0);
 CHECK(Screen_Trace_Pop(&r)&&r.kind==2&&r.result==3);
 CHECK(!Screen_PopEvent(&event));
 Screen_Trace_GetStats(&stats);CHECK(stats.bad_tail==2&&stats.event_drops==1);
 /* Event overflow is explicit. Normal event FIFO still has seven usable slots. */
 for(int i=0;i<8;i++){Screen_RxByte(0xa5);Screen_RxByte(1);Screen_RxByte(0x5a);}
 int full_result=0;while(Screen_Trace_Pop(&r))if(r.kind==2&&r.result==2)full_result++;
 CHECK(full_result==1);while(Screen_PopEvent(&event)){}
 Screen_Trace_Handled(1,2);CHECK(Screen_Trace_Pop(&r)&&r.kind==3&&r.result==2);
 Screen_Trace_GetStats(&stats);CHECK(stats.last_id==1&&stats.last_result==2&&stats.event_drops==2);
 /* Saturating diagnostics must not prevent a valid start event. */
 for(unsigned i=0;i<SCREEN_TRACE_QUEUE_SIZE+10;i++)Screen_Trace_Handled(99,4);
 Screen_RxByte(0xa5);Screen_RxByte(1);Screen_RxByte(0x5a);
 CHECK(Screen_PopEvent(&event)&&event.id==1);
 Screen_Trace_GetStats(&stats);CHECK(stats.trace_drops>0&&stats.rx_bytes==screen_rx_byte_count);
 while(Screen_Trace_Pop(&r)){}
 /* Raw chunks have a hard 16-byte bound, even with continuous input. */
 for(int i=0;i<17;i++)Screen_RxByte(0x66);
 CHECK(Screen_Trace_Pop(&r)&&r.kind==1&&r.length==16);
 Screen_Trace_Service(clock_us+20000);CHECK(Screen_Trace_Pop(&r)&&r.length==1&&r.data[0]==0x66);
 CHECK(!Screen_Trace_Pop(&r));
 printf("PASS: %d screen RX/event checks; exact A5/id/5A, partial frames, noise, bounded FIFO\n",checks);
 return 0;
}
'''
(temp/'test.c').write_text(stub+''.join(function(n)+'\n' for n in ['Screen_SetNumber','Screen_ReportGrabSuccess','Screen_ReportPlaceSuccess','Screen_Trace_Push','Screen_Trace_FlushRaw','Screen_Trace_Service','Screen_Trace_Pop','Screen_Trace_GetStats','Screen_Trace_Handled','Screen_PushEvent','Screen_RxByte','Screen_PopEvent'])+test,encoding='utf-8')
exe=temp/'screen.exe'
subprocess.run([shutil.which('gcc') or 'gcc','-std=c99','-Wall','-Wextra','-Werror',str(temp/'test.c'),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)

