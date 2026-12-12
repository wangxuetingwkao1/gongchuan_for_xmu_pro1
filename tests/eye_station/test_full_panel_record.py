"""Exercise actual Qt panel/Link hooks with memory-only transport; no COM or BLE access."""
import os,sys,json,struct,tempfile
from pathlib import Path
os.environ['QT_QPA_PLATFORM']='offscreen'
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets as W
import dbg_panel
from session_recorder import SessionRecorder
class Wire:
 def __init__(self):self.out=bytearray()
 def write(self,p):self.out.extend(p);return len(p)
class Commands:
 def __init__(self):self.sent=[]
 def send(self,p):self.sent.append(p);return True
 def set_nchan(self,n):pass
 def close(self):pass
 tx_failed=False
app=W.QApplication.instance()or W.QApplication([])
with tempfile.TemporaryDirectory(prefix='full_panel_')as d:
 dbg_panel.SessionRecorder=lambda:SessionRecorder(d)
 host=dbg_panel.Main();host.link=Commands();host.parameters_loaded=True
 host.table={1:dict(id=1,name='arm_ext_now',rw=False),2:dict(id=2,name='arm_lift_now',rw=False),3:dict(id=3,name='unread',rw=True)}
 host.id2name={1:'arm_ext_now',2:'arm_lift_now',3:'unread'};host.sel=[1,2];host.awaiting_r=False
 host.on_frames([32.,26.29]);host.on_line('V 1 40.5')
 host.send('P');host.record_snapshot(force=True)
 wire=Wire();link=dbg_panel.Link(wire,2,record=host.record_event)
 packet=struct.pack('<2f',12.25,-3.5)+dbg_panel.TAIL+b'V 1 17\n'
 for part in (packet[:3],packet[3:11],packet[11:]):link.consume(part)
 assert link.send('Q 1');link.write_pending();assert wire.out==b'Q 1\n'
 folder=host.recorder.directory;host.close();app.processEvents()
 assert not host.recorder.error,host.recorder.error
 rows=[json.loads(a)for a in (folder/'events.jsonl').read_text(encoding='utf-8').splitlines()]
 assert any(a['event']=='telemetry'and a['values']==[32.,26.29]for a in rows)
 assert any(a['event']=='rx_line'and a['line']=='V 1 40.5'for a in rows)
 assert any(a['event']=='command_requested'and a['command']=='P'for a in rows)
 assert (folder/'raw_rx.bin').read_bytes()==packet
 assert (folder/'raw_tx.bin').read_bytes()==b'Q 1\n'
 snap=json.loads((folder/'latest_snapshot.json').read_text(encoding='utf-8'))
 assert snap['values']['arm_ext_now']['value']==40.5 and snap['values']['arm_ext_now']['received']
 assert snap['values']['unread']['value']is None and not snap['values']['unread']['received']
 assert host.link.sent==['P'],host.link.sent
print('PASS actual Qt/Link full recording: stream, V reply, requested command, raw arbitrary chunks, actual TX, full unknown-aware snapshot and close; memory transport only')
