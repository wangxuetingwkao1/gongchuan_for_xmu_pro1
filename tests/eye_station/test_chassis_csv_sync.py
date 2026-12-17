"""Reproduce stale-Q CSV mismatch; verify real USB/BLE subscription and CSV columns."""
import csv,os,sys,tempfile,time
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets
import chassis_csv as capture
import action_tuner,dbg_panel
from mission_panel import TRACE_NAMES
assert set(capture.P3_DRIVE) <= set(TRACE_NAMES)
assert len(capture.HEADER)==len(set(capture.HEADER))

now=time.monotonic();values={n:i+10 for i,n in enumerate(capture.CORE)}
times={n:now for n in capture.CORE};times['agv_w0_t']=now-2.85
row,stamp=capture.sample(values,times,19.8156);d=dict(zip(capture.HEADER,row))
assert d['sample_valid']==0 and d['agv_w0_t']==''and d['base_body_right']==''and stamp is None
assert d['core_skew_ms']>2800
times={n:now for n in capture.CORE};row,stamp=capture.sample(values,times,20)
d=dict(zip(capture.HEADER,row));assert d['sample_valid']==1
for n in capture.CORE:assert d[n]==values[n]
assert len(row)==len(capture.HEADER)
times={n:now-1 for n in capture.CORE};row,_=capture.sample(values,times,21)
assert dict(zip(capture.HEADER,row))['sample_valid']==0

app=QtWidgets.QApplication.instance()or QtWidgets.QApplication([])
host=dbg_panel.Main();workspace=action_tuner.configure_action_window(host)
class Link:
 def __init__(self):self.sent=[]
 def send(self,s):self.sent.append(s);return True
 def set_nchan(self,n):self.n=n
 def close(self):pass
host.link=Link();host.table={v['id']:v for v in action_tuner.local_catalog().values()}
original_root=action_tuner.CHASSIS_CSV_DIR
with tempfile.TemporaryDirectory()as directory:
 action_tuner.CHASSIS_CSV_DIR=Path(directory)
 try:
  for bt in (False,True):
   host.bluetooth_mode=lambda:bt;host.fill_params();app.processEvents()
   page=workspace.chassis_pid;page.csv_button.setChecked(True)
   assert page.csv_writer is not None
   assert set(capture.CORE)<={host.id2name[i]for i in host.sel}
   assert len(host.sel)<= (12 if bt else 43)
   expected={n:100+k for k,n in enumerate(capture.CORE)}
   if not bt:
    expected.update(eye_place_yaw_share=0.45,eye_place_lat_min=12,eye_place_yaw_min=0.025,eye_place_turn_first=1.5)
    assert set(capture.P3_DRIVE)<={host.id2name[i]for i in host.sel}
   host.on_frames([expected.get(host.id2name[i],0)for i in host.sel])
   page.csv_sample();n=page.csv_count;page.csv_sample();assert page.csv_count==n
   path=Path(page.csv_file.name);page.csv_button.setChecked(False)
   assert not host.chassis_csv_active
   rows=list(csv.DictReader(path.open(encoding='utf-8-sig')))
   valid=[r for r in rows if r['sample_valid']=='1'];assert valid
   for key,val in expected.items():assert abs(float(valid[-1][key])-val)<1e-5
   assert not any(command.startswith(('W ','U ','T ','MC '))for command in host.link.sent)
 finally:
  action_tuner.CHASSIS_CSV_DIR=original_root
host.link=None;host.close();app.processEvents()
print('PASS stale-Q example invalid/blank; same-frame columns exact; actual USB43/BLE12 wheel subscriptions, one row per frame, profile restore; no motor/PID commands')
