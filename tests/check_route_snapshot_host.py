"""Compile the actual snapshot sender, mix its output with telemetry, decode atomically."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

D = Path(__file__).resolve().parents[1]
T = Path(tempfile.mkdtemp(prefix='agv-route-snapshot-'))
for n in ('agv_navigation.h', 'action_localization.h'):
    shutil.copy2(D/'USER'/n, T/n)
source = (D/'USER/dbg_link.c').read_text(encoding='utf-8')
sender = source.split('/* ==================== 导航整套快照：只读，不修改编辑窗口 ==================== */')[1].split('/* ---- 处理一行命令 ---- */')[0]
stubs = r'''
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include "agv_navigation.h"
#define DBG_TX_BULK 1
static int DbgTx_CanPush(int k){(void)k;return 1;}static void Tx_Begin(int k){(void)k;}static void Tx_End(void){}
char output[8192];
static void Send(const char *s){assert(strlen(output)+strlen(s)<sizeof(output));strcat(output,s);}
static void Send_Uint(uint32_t v){char b[32];sprintf(b,"%u",(unsigned)v);Send(b);}
static char *FmtF(char *b,float v){sprintf(b,"%.3f",v);return b;}
static Action_Pose poses[AGV_NAV_POINT_COUNT];static AgvNav_Setting routes[AGV_NAV_POINT_COUNT];
volatile AgvField_Rect field_outer,field_blocks[4];
volatile float field_body_length_mm=300,field_body_width_mm=300,field_margin_mm=20;
volatile float field_edge_margin_mm=0,field_lookahead_s=.3f,field_edge_tolerance_mm=5;
volatile uint8_t field_reverse_x,field_reverse_y,field_axes_confirmed=1,field_guard_enabled=1;
volatile uint8_t field_fault,field_hit,nav_fault,field_warn_only=1,nav_start_area=2;
const AgvNav_Point nav_points[AGV_NAV_POINT_COUNT]={
'''
stubs += ','.join('{&poses[%d],&routes[%d]}'%(i,i) for i in range(11)) + '};\n'
stubs += 'Action_Pose AgvNav_Get_Target(uint8_t point){return poses[point-1];}\n'
main = r'''
int main(void){
 for(uint8_t i=0;i<AGV_NAV_POINT_COUNT;i++){
  poses[i]=(Action_Pose){123.4f+i,-10.5f-i,.3f};
  routes[i]=(AgvNav_Setting){i%2,1};
 }
 field_outer=(AgvField_Rect){-150,2250,-2250,150,1};
 for(int i=0;i<4;i++)field_blocks[i]=(AgvField_Rect){500,950,-1000,-550,1};
 Route_Snapshot_Start();assert(route_snapshot_active&&route_snapshot_version==5);
 poses[0].x=999;nav_start_area=1; /* transmission must retain the immutable snapshot, not the mutation */
 for(int i=0;i<21;i++)Route_Snapshot_Tick();
 assert(!route_snapshot_active&&strstr(output,"NP 1 123.400")&&strstr(output,"OK N 1\n"));
 int length=strlen(output);Route_Snapshot_Tick();assert((int)strlen(output)==length);
 fputs(output,stdout);return 0;
}
'''
(T/'test.c').write_text(stubs+sender+main, encoding='utf-8')
exe=T/'snapshot.exe'
build=subprocess.run([shutil.which('gcc'),'-std=c99','-Wall','-Wextra','-Werror',str(T/'test.c'),'-lm','-o',str(exe)],capture_output=True,text=True)
assert build.returncode==0,build.stderr
run=subprocess.run([str(exe)],capture_output=True)
assert run.returncode==0,run.stderr
wire=run.stdout
rows=wire.decode('ascii').splitlines()
assert rows[0] == 'BEGIN N 5 1 11 5 2'
assert len(rows)==19 and sum(x.startswith('NP ') for x in rows)==11 and sum(x.startswith('NF ') for x in rows)==5

sys.path.insert(0,str(D/'pid_tuner'))
from PyQt5 import QtWidgets
from dbg_panel import Link
from agv_setup_panel import SetupPanel
app=QtWidgets.QApplication([])
reader=Link(None,43);lines=[];frames=[]
reader.got_line.connect(lines.append);reader.got_frames.connect(frames.append)
frame=struct.pack('<43f',*[float(i)/7 for i in range(43)])+b'\x00\x00\x80\x7f'
mixed=b''.join(frame+row.encode()+b'\n' for row in rows)
offset=0
while offset<len(mixed):
    size=1+(offset%37);reader.consume(mixed[offset:offset+size]);offset+=size
assert lines==rows and len(frames)==19 and all(len(f)==43 for f in frames)

class Host(QtWidgets.QWidget):
    def __init__(self):
        super().__init__();self.link=object();self.parameters_loaded=True
        self.mission_values={};self.table={2393:dict(id=2393,name='route_snapshot_version')}
        self.sent=[];self.logs=[]
    def log(self,s):self.logs.append(s)
    def send(self,s):self.sent.append(s);return True

host=Host();panel=SetupPanel(host)
panel.read_all()
for row in rows:panel.on_wire(row)
assert panel.complete_snapshot and not panel.operation_busy and host.sent==['N']
assert panel.config['points'][0]['target']==[123.4,-10.5,.3]
assert panel.config['start_area']==2
assert panel.cache['field_axes_confirmed']==1 and panel.config['settings']['field_edge_tolerance_mm']==5
good=panel.config
for bad_rows in (
    [x for x in rows if not x.startswith('NP 4 ')],
    rows[:2]+[rows[1]]+rows[2:],
    [x.replace('OK N 1','OK N 2') for x in rows],
    [x.replace('NP 1 123.400','NP 1 nan') for x in rows],
):
    panel.read_all()
    for row in bad_rows:panel.on_wire(row)
    assert not panel.complete_snapshot and not panel.operation_busy and panel.config is good
panel.close();host.close()
print('PASS: production immutable snapshot (17 data rows, %d bytes), one request; mixed binary framing; atomic GUI decode; missing/duplicate/NaN/wrong-sequence rejection'%len(wire))
