"""Stack CSV rejects asynchronous wheel/current cache and preserves the profile owner."""
import os,sys,time,csv,tempfile
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets
from stack_approach_csv import StackCsv,CURRENT_FIELDS
from chassis_csv import CORE,FAST
import dbg_panel,action_tuner
with tempfile.TemporaryDirectory() as directory:
 path=Path(directory)/'stack.csv';rec=StackCsv(path)
 stamp=time.monotonic();values={n:12 for n in CORE+CURRENT_FIELDS};values['eye_du']=3
 times={n:stamp for n in values};rec.sample(values,times)
 times['agv_w1_a']=stamp-2;rec.sample(values,times)
 times['agv_w1_a']=stamp;times['lat_out2']=stamp-2;rec.sample(values,times);rec.close()
 with path.open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
 assert rows[0]['sample_valid']=='1' and rows[0]['current_sample_valid']=='1'
 assert rows[1]['sample_valid']=='0' and rows[1]['agv_w1_t']=='' and rows[1]['eye_du']=='3'
 assert rows[2]['sample_valid']=='1' and rows[2]['current_sample_valid']=='0' and rows[2]['lat_out2']==''
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host=dbg_panel.Main();ws=action_tuner.configure_action_window(host)
host.table={v['id']:v for v in action_tuner.local_catalog().values()};host.link=object();host.parameters_loaded=True
host.fill_params=lambda:None
ws.chassis_pid.csv_profile(True,'stack')
assert host.wheel_csv_owner=='stack' and host.fast_telemetry_names[:12]==FAST
ws.chassis_pid.csv_profile(False)
assert host.wheel_csv_owner=='stack'
try:ws.chassis_pid.csv_profile(True)
except ValueError:pass
else:raise AssertionError('two recorders must not replace the same wheel subscription')
ws.chassis_pid.csv_profile(False,'stack');assert host.wheel_csv_owner is None
host.link=None;host.parameters_loaded=False
print('PASS stack CSV: synchronous wheel/current samples, stale values blank, core first12, owner isolation; no serial')
