"""Real Qt and mixed serial stream: every vision frame and state snapshot reaches CSV."""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
from pathlib import Path
import csv, random, struct, sys, tempfile, time
from PyQt5 import QtWidgets,QtCore,QtGui
D=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(D/'pid_tuner'))
import dbg_panel
from agv_observe_panel import FIELDS
app=QtWidgets.QApplication([])
font=QtGui.QFontDatabase.addApplicationFont(r'C:\Windows\Fonts\msyh.ttc')
families=QtGui.QFontDatabase.applicationFontFamilies(font)
if families:app.setFont(QtGui.QFont(families[0],10))
ui=dbg_panel.Main();ui.live_timer.stop();ui.tmr.stop()
ui.link=object();panel=ui.observe_panel
folder=Path(tempfile.mkdtemp(prefix='agv-observe-panel-'))
panel.start_session(folder)

def state(kind=2,step=1,reason=3,stage=2,seq=1):
    d=dict.fromkeys(FIELDS,0)
    d.update(seq=seq,time_us=1000000+seq*50000,kind=kind,stage=stage,step=step,reason=reason,
             step_ms=1600,wait_ms=1200,xy_mm=4.2,xy_limit=3,yaw_deg=.6,yaw_limit=.3,
             yaw_mode=1,vision_code=0x31,vision_slot=2,vision_age_ms=20)
    return 'DS '+' '.join(str(d[n]) for n in FIELDS)+'\n'

ui.on_line(state().strip());panel.tick();ui.update_live_labels()
assert '当前放置' in ui.live_state.text() and '平移未到位' in panel.summary() and '角度未到位' in panel.summary()
assert '1.600s' in panel.summary() and '4.200 / 3.000' in panel.summary()
for kind,step in [(1,2),(3,1),(4,2)]:
    ui.on_line(state(kind,step,2,seq=kind+1).strip())
    assert ['空闲','抓取','放置','码垛','抓回'][kind] in panel.summary()
ui.on_line(state(reason=32,step=4,seq=8).strip());assert '云台命令角未到位' in panel.summary()
ui.on_line(state(reason=64,stage=1,step=3,seq=9).strip());assert '取/回盘前等槽位' in panel.summary()
ui.on_line(state(reason=16,stage=3,step=0,seq=10).strip());assert '收尾' in panel.summary()

wire=[]
for i in range(1000):
    payload=struct.pack('<hhHf',-123,456,(i%3)+1,0 if i%2==0 else .75)
    event='EV %d %d %d 10 %s 0 0\n'%(i+1,2000000+i*33000,0x31 if i%2==0 else 0x33,payload.hex())
    packet=struct.pack('<43f',*([float(i)]*43))+dbg_panel.TAIL+event.encode()
    if i%5==0:packet+=state(seq=i+20).encode()
    wire.append(packet)
wire=b''.join(wire)+b'PA 1 3030000 123 3029000 2 3 3 0 1 1 2 0 0 2.236 .1 3 .3 0\n'
decoder=dbg_panel.Link(None,43);frames=[]
decoder.got_frames.connect(frames.append);decoder.got_line.connect(ui.on_line)
rng=random.Random(99);offset=0
while offset<len(wire):
    size=rng.randint(1,311);decoder.consume(wire[offset:offset+size]);offset+=size
assert len(frames)==1000 and len(panel.vision_rows)==500
assert panel.last_arrival['slot']==2 and panel.last_arrival['frame_seq']==123
assert len(panel.arrival_rows)==1 and '稳定3/3' in panel.arrival.text()
assert panel.revisions[0]==1000
assert panel.latest['seq']==1015
assert '未区分' in list(panel.vision_rows)[0][7]

# A complete wire packet is preserved byte-for-byte, including invalid IDs/non-finite yaw.
payload=bytes.fromhex('85FFC80100000000C07F')
ui.on_line('EV 1001 40000000 49 10 %s 1 2'%payload.hex())
assert '非有限' in panel.vision_rows[-1][7]

# The region byte is decoded separately from the car's X/Y navigation targets.
ui.on_line('EV 1002 40005000 33 6 020000000000 0 2')
assert panel.vision_rows[-1][4:7] == ('区域 2（原料区）', '', '')
assert '39 21 02 00 00 00 00 00 23 FF' in panel.data.text()
assert 'X=' not in panel.data.text() and 'yaw=' not in panel.data.text()
search = struct.pack('<hhBB', -10, 20, 15, 0)
ui.on_line('EV 1003 40010000 34 6 %s 0 2' % search.hex())
assert 'ΔX=-10 mm，ΔY=20 mm，时长 1.5 s' in panel.data.text()
ui.on_line(state(seq=1100).strip())
ui.resize(1500,950);ui.tabs.setCurrentWidget(panel);ui.show();app.processEvents();panel.tick()
assert panel.vision_table.rowCount()==500 and panel.arrival_table.rowCount()==1
assert panel.vision_table.item(0,2).text()=='1003'
assert panel.vision_table.item(1,8).text()=='39 21 02 00 00 00 00 00 23 FF'
picture=folder/'observe-panel.png';assert ui.grab().save(str(picture))
panel.close_files()
with (panel.directory/'vision.csv').open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
assert len(rows)==1003 and rows[0]['x_mm']=='-123' and rows[0]['id']=='1'
assert rows[-3]['payload_hex']==payload.hex().upper()
assert len(bytes.fromhex(rows[-3]['frame_hex']))==14
assert rows[-3]['business_queue_dropped']=='1' and rows[-3]['trace_drops']=='2'
assert rows[-2]['frame_hex']=='392102000000000023FF' and rows[-2]['zone']=='2'
assert rows[-2]['id']==rows[-2]['x_mm']==rows[-2]['y_mm']==rows[-2]['yaw_deg']==''
with (panel.directory/'state.csv').open(encoding='utf-8-sig',newline='') as f:states=list(csv.DictReader(f))
assert len(states)==208 and states[0]['step_ms']=='1600' and states[0]['reason']=='3'
with (panel.directory/'arrival.csv').open(encoding='utf-8-sig',newline='') as f:arrival=list(csv.DictReader(f))
assert len(arrival)==1 and arrival[0]['frame_seq']=='123' and arrival[0]['skipped']=='0'
panel.clear_view()
with (panel.directory/'vision.csv').open(encoding='utf-8-sig') as f:assert sum(1 for _ in f)==1004
assert panel.vision_table.rowCount()==0
panel.received_at=time.monotonic()-2
assert '回传中断' in panel.summary()
ui.link=None;ui.close();app.processEvents()
print('PASS: four active FSMs, wait reasons/timing, 1000 mixed-wire frames, 1003 complete vision CSV records, state CSV, raw payloads, invalid ID/NaN trace, bounded UI history, staleness and no file deletion')
print('Preview:',picture)
