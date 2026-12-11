"""BT04: real widgets, mixed frames, stale indication and slow serial drivers without hardware."""
import os
os.environ['QT_QPA_PLATFORM']='offscreen'
from pathlib import Path
import sys,csv,re,time,struct,tempfile
from unittest.mock import patch
from PyQt5 import QtWidgets as W,QtCore,QtGui
D=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(D/'pid_tuner'))
import dbg_panel
from mission_panel import configure_mission_window
app=W.QApplication([])
font_id=QtGui.QFontDatabase.addApplicationFont(r'C:\Windows\Fonts\msyh.ttc')
families=QtGui.QFontDatabase.applicationFontFamilies(font_id)
if families:app.setFont(QtGui.QFont(families[0],10))
def until(condition,seconds=3):
    deadline=time.monotonic()+seconds
    while not condition() and time.monotonic()<deadline:app.processEvents();time.sleep(.002)
    assert condition()

ui=dbg_panel.Main();ui.tmr.stop();ui.live_timer.stop();ui.plot_timer.stop()
ui.cmb_transport.setCurrentIndex(1)
assert ui.cmb_baud.currentText()=='115200'
sent=[]
class Link:
    def set_nchan(self,n):self.nchan=n
    def send(self,s):sent.append(s);return True
ui.link=Link()
source=(D/'USER/dbg_link.c').read_text(encoding='utf-8')
for i,m in enumerate(re.finditer(r'(U8RW|U8RO|F32RW|F32RO|U32RO)\s*\(\s*(\w+)\s*,[^\n]*',source)):
    if m[2]=='i':continue
    args=next(csv.reader([m[0][m[0].index('(')+1:].rsplit(')',1)[0]],skipinitialspace=True))
    ident=int(args[0]) if args[0].isdigit() else 5000+i;rw=m[1].endswith('RW')
    ui.table[ident]=dict(id=ident,name=args[1],type='f32' if m[1].startswith('F32') else 'u8',
                        min=float(args[3].rstrip('fFuU')) if rw else 0,max=float(args[4].rstrip('fFuU')) if rw else 0,
                        unit=args[5] if rw else args[3],rw=rw,scope=(args[6] if rw else args[4]).strip("'"),desc=args[7] if rw else args[5])
ui.fill_params();byname={it['name']:i for i,it in ui.table.items()}
assert len(ui.sel)==12 and 0<len(ui.slow_ids)<=44
assert {'loc_x','loc_y','loc_yaw','gyro_yaw'}<={ui.id2name[i] for i in ui.sel}
assert not (set(ui.slow_ids)&set(ui.sel))
assert any(s.startswith('B ') for s in sent)
frame=struct.pack('<12f',*range(12))+dbg_panel.TAIL
vf='VF %d 4 %d 2\n'%(byname['mis_station'],byname['mis_count'])
dt='DT 1 115200 1234 2 3 4 5 120 250 5100 6200\n'
reader=dbg_panel.Link(None,12);reader.got_frames.connect(ui.on_frames);reader.got_line.connect(ui.on_line)
wire=frame+vf.encode()+dt.encode()+frame
for i in range(0,len(wire),7):reader.consume(wire[i:i+7])
assert ui.mission_values['mis_station']==4 and ui.mission_values['mis_count']==2
assert ui.setup_panel.pose_timestamp>time.monotonic()-1
assert ui.transport_diagnostics[7]==120 and ui.nframes==2
ui.heartbeat();assert '120' in ui.lbl_frames.text() and '视觉抽样5' in ui.lbl_frames.text()
before=sent[:];ui.last_board_rx=time.monotonic()-3;ui.heartbeat()
assert '任务按设定继续' in ui.lbl_frames.text() and sent==before
ui.last_board_rx=time.monotonic()
for group in ('升降','伸缩','四轮速度','抓取逼近'):
    ui.cmb_curve_group.setCurrentText(group);ui.fill_params()
    assert len(ui.sel)==12
    if group=='四轮速度':assert 'agv_w3_a' in {ui.id2name[i] for i in ui.sel}
ui.cmb_curve_group.setCurrentIndex(0);ui.fill_params()
configure_mission_window(ui)
ui.resize(1450,900);ui.show();app.processEvents()
assert ui.observe_panel.transport_note.isVisible() is False # record page is not selected
out=Path(tempfile.mkdtemp(prefix='agv-bt04-ui-'))
assert ui.grab().save(str(out/'bt04-mission.png'))
ui.link=None;ui.close();app.processEvents()

# A driver taking120ms to write never holds the GUI, including nchan changes.
class SlowSerial:
    def __init__(self):self.in_waiting=0;self.writes=[];self.closed=False
    def write(self,data):time.sleep(.12);self.writes.append(data);return len(data)
    def close(self):self.closed=True
port=SlowSerial();link=dbg_panel.Link(port)
start=time.perf_counter();assert link.send('P');assert time.perf_counter()-start<.02
gaps=[];last=[time.perf_counter()]
timer=QtCore.QTimer()
def clock():
    now=time.perf_counter();gaps.append(now-last[0]);last[0]=now
    link.set_nchan(12)
timer.timeout.connect(clock);timer.start(5);link.start()
until(lambda:len(port.writes)==1);timer.stop();link.run_flag=False;assert link.wait(1000)
assert max(gaps)<.06,max(gaps)

class FailingSerial:
    def write(self,data):raise IOError('driver failed')
errors=[];failed=dbg_panel.Link(FailingSerial());failed.got_line.connect(errors.append)
assert failed.send('W 7 1') and failed.send('J E 2')
failed.write_pending();assert failed.tx_failed and not failed.tx_queue and errors
assert not failed.send('P')
# H replaces unsent old motions, without adding any automatic stop on link failure.
stop=dbg_panel.Link(port);stop.send('W 7 1');stop.send('W 8 1');stop.send('H')
assert list(stop.tx_queue)==[b'H\n']

# Slow Windows COM open is cancellable and must not attach a late result.
ui=dbg_panel.Main();ui.tmr.stop();ui.live_timer.stop();ui.plot_timer.stop()
ui.cmb_port.setCurrentText('TEST');slow=SlowSerial()
def factory(*a,**k):time.sleep(.25);return slow
with patch.object(dbg_panel.serial,'Serial',side_effect=factory):
    started=time.perf_counter();ui.toggle();assert time.perf_counter()-started<.03
    assert ui.connecting;ui.toggle();assert not ui.connecting
    until(lambda:slow.closed)
    assert ui.link is None
ui.close();app.processEvents()
print('PASS: BT04 profile115200; 12 fast/44 slow states; paired pose freshness; VF/DT mixed framing; five curve groups; disconnect continues; async slow write/open/cancel; no command replay; maxGUI gap %.3fs'%max(gaps))
print('Preview:',out/'bt04-mission.png')
