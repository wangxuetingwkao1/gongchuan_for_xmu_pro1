"""临时副本验证源码写回，不更改实际工程，不打开串口。"""
import os,sys,tempfile,shutil
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets, QtCore
import action_tuner,dbg_panel
from source_defaults import write_defaults,_span
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
catalog=action_tuner.local_catalog()
with tempfile.TemporaryDirectory(prefix='agv_page_source_') as directory:
 root=Path(directory);(root/'USER').mkdir()
 for name in ['eye_params.c','arm_motor.c','agv_actions.c','mechanism_control.c','coord_tf.c']:
  shutil.copy2(ROOT/'USER'/name,root/'USER'/name)
 values={'eye_grab_feed_enable':1,'eye_grab_rel_speed':27,'eye_grab_drop_window':12,'eye_grab_ext_share':0.75,'eye_grab_kp_u':2.75,'eye_grab_contact_lift':88,
         'eye_back_side_deg':20,'eye_back_min_ext_mm':85,'eye_place_ring_yaw_3':33,'eye_tray_lift':41,
         'seg_near':7,'seg_mid':14,'tray_id2_deg':148}
 saved,missing=write_defaults(root,catalog,values)
 assert not missing and set(saved)==set(values),(saved,missing)
 for name,value in values.items():
  matches=[]
  for path in (root/'USER').glob('*.c'):
   source=path.read_bytes();span=_span(source,catalog[name]['ptr'])
   if span:matches.append(source[span[0]:span[1]])
  assert len(matches)==1 and float(matches[0].rstrip(b'fFuU'))==value,(name,matches)
 assert list((root/'USER').glob('*.before-page-source-*.bak'))
 # Clicking the actual button must save only the selected Case, including offline drafts.
 host=dbg_panel.Main();workspace=action_tuner.configure_action_window(host)
 workspace.kind.setCurrentIndex(workspace.kind.findData(1));workspace.steps.selectRow(1);app.processEvents()
 assert {'eye_grab_kp_u','eye_grab_kp_v'}<=set(workspace.case_servos.shown_names)
 page=workspace.case_servos.area.widget()
 card=next(c for c in workspace.cards['eye_grab_kp_u']if page.isAncestorOf(c))
 card.ed.setText('3.25');card.ed.textEdited.emit('3.25')
 workspace.confirmed['arm_work_yaw']=-90 # Not on G1; must not be persisted by this button.
 workspace.drafts['eye_grab_contact_lift']='222' # Another Case; must not leak into G1 save.
 old=action_tuner.ROOT;action_tuner.ROOT=root
 try:workspace.page_source_button.click()
 finally:action_tuner.ROOT=old
 source=(root/'USER/eye_params.c').read_bytes()
 span=_span(source,'eye_grab_kp_u');assert float(source[span[0]:span[1]].rstrip(b'f'))==3.25
 span=_span(source,'eye_grab.contact_lift');assert float(source[span[0]:span[1]].rstrip(b'f'))==88
 source=(root/'USER/arm_motor.c').read_bytes();span=_span(source,'arm_work_yaw')
 assert float(source[span[0]:span[1]].rstrip(b'f'))==-155
 assert card.dirty and host.ser is None # Saving source must not pretend RAM was updated.
 # P3实时卡片改数后，只写临时工程中的选中项，未改的最低速度保持原值。
 workspace.follow.setChecked(False)
 workspace.kind.setCurrentIndex(workspace.kind.findData(2))
 workspace.steps.selectRow(sorted(action_tuner.CASE_HELP[2]).index(3));app.processEvents()
 updates={'eye_place_yaw_share':0.4,'eye_place_lat_min':13,'eye_place_yaw_min':0.03,'eye_place_turn_first':1.2}
 for name,value in updates.items():
  assert name in workspace.case_servos.shown_names
  workspace.draft_value(name,value)
 action_tuner.ROOT=root
 try:workspace.page_source_button.click()
 finally:action_tuner.ROOT=old
 source=(root/'USER/eye_params.c').read_bytes()
 for name,value in updates.items():
  span=_span(source,name)
  assert float(source[span[0]:span[1]].rstrip(b'f'))==value
 original=(ROOT/'USER/eye_params.c').read_bytes()
 assert source[slice(*_span(source,'eye_align_min_speed'))]==original[slice(*_span(original,'eye_align_min_speed'))]
 workspace.kind.setCurrentIndex(workspace.kind.findData(4))
 workspace.steps.selectRow(list(action_tuner.CASE_HELP[4]).index(2));app.processEvents()
 updates={'eye_back_side_deg':19,'eye_back_min_ext_mm':84.27,'eye_back_center_min_ext_mm':21,'eye_back_turn_min_ext_mm':22}
 for name,value in updates.items():
  assert name in workspace.case_servos.shown_names
  workspace.draft_value(name,value)
 action_tuner.ROOT=root
 try:workspace.page_source_button.click()
 finally:action_tuner.ROOT=old
 source=(root/'USER/eye_params.c').read_bytes()
 for name,value in updates.items():
  assert abs(float(source[slice(*_span(source,name))].rstrip(b'f'))-value)<1e-5
 assert host.ser is None
 # Dispose the window while QApplication is alive rather than at interpreter teardown.
 host.close()
 host.deleteLater()
 QtCore.QCoreApplication.sendPostedEvents(None,QtCore.QEvent.DeferredDelete)
 app.processEvents()
 del card,page,workspace,host
print('PASS source defaults: scalars, designated structure fields, arrays, positional pose, multi-declarations, backups, real page-button isolation; no serial/source writes to main checkout')
