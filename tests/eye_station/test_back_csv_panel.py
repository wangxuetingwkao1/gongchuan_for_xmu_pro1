"""No serial: real CSV columns/ages and actual Qt back tuning page."""
import csv, os, sys, tempfile, time
from pathlib import Path
from types import SimpleNamespace
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets
from back_approach_csv import BackCsv, BackApproachPage, PARAMS, FIELDS
app=QtWidgets.QApplication.instance()or QtWidgets.QApplication([])
assert len(FIELDS)==len(set(FIELDS))
assert {'eye_obs_job','eye_back_min_frames','eye_back_center_limit_mm','base_body_front','base_body_right',
        'eye_block','eye_block_actual','eye_block_limit','eye_back_side_deg','eye_back_min_ext_mm',
        'eye_back_center_min_ext_mm','eye_back_turn_min_ext_mm','eye_back_open_deg','eye_back_open_ms',
        'eye_place_yaw_share','eye_back_close_ms','eye_back_ring_yaw_1','eye_back_ring_ext_3'} <= set(FIELDS)
with tempfile.TemporaryDirectory()as d:
 p=Path(d)/'back.csv';rec=BackCsv(p)
 rec.sample({'eye_obs_u':12,'eye_obs_v':-3,'eye_back_goal_yaw':-156,'arm_yaw_now':-155.2,
             'eye_back_center_min_ext_mm':21,'eye_back_turn_min_ext_mm':22,'eye_back_open_deg':70,'eye_place_yaw_share':.45,
             'eye_back_yaw_speed':4},{'eye_obs_u':time.monotonic()-.2})
 rec.close()
 row=list(csv.DictReader(p.open(encoding='utf-8-sig')))[0]
 assert row['eye_obs_u']=='12'and row['eye_obs_v']=='-3'
 assert row['eye_back_goal_yaw']=='-156'and row['arm_yaw_now']=='-155.2'
 assert row['eye_back_center_min_ext_mm']=='21' and row['eye_back_turn_min_ext_mm']=='22'
 assert row['eye_back_open_deg']=='70' and row['eye_place_yaw_share']=='0.45'
 assert 190<float(row['eye_obs_u_age_ms'])<500
 assert row['eye_back_cmd_ext']==''and row['eye_back_cmd_ext_age_ms']==''
 calls=[]
 host=SimpleNamespace(mission_values={},value_times={},log=calls.append)
 workspace=SimpleNamespace(host=host,apply_values=calls.append)
 page=BackApproachPage(workspace)
 assert page.table.rowCount()==len(PARAMS)
 for i,spec in enumerate(PARAMS):
  page.table.item(i,1).setText('4'if spec[0]=='eye_back_yaw_speed'else '1')
 page.apply();assert calls[-1]['eye_back_yaw_speed']==4
 assert 'deg/s'==page.table.item(0,2).text()
 assert 'mm/s'==page.table.item(1,2).text()
 page.close();page.deleteLater();app.processEvents()
 print('PASS real CSV: XY/goal/feedback columns, missing values blank and ages; Qt back tuning inputs apply actual parameter names; no serial/motion')
