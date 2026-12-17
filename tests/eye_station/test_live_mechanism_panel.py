"""实际Qt窗口：USB/蓝牙必需机构通道、持续帧刷新、圆心双轴和自由输入。"""
import os,sys,time
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel,action_tuner
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host=dbg_panel.Main();workspace=action_tuner.configure_action_window(host)
class Link:
    tx_failed=False
    def __init__(self):self.sent=[]
    def send(self,s):self.sent.append(s);return True
    def set_nchan(self,n):self.n=n
    def close(self):pass
host.link=Link()
host.table={v['id']:v for v in action_tuner.local_catalog().values()}
for bt in (False,True):
 host.bluetooth_mode=lambda:bt
 host.fill_params();app.processEvents()
 circle_count=next(i for i,v in host.table.items() if v['name']=='eye_disk_count')
 host.on_line('V %d 1'%circle_count)
 streamed={host.id2name[i] for i in host.sel}
 assert set(action_tuner.MECHANISM_LIVE)<=streamed,(bt,streamed)
 # 蓝牙12路保留机构5项、定位6项和步号，圆心双轴由后台B通道回传。
 if bt:
  assert len(host.sel)==12 and {'loc_x','loc_y','loc_yaw','loc_valid','loc_zeroed','loc_age_ms','eye_step'} <= streamed
  assert {'eye_disk_u','eye_disk_v'} <= {host.id2name[i] for i in host.slow_ids}
 else:
  assert {'eye_disk_u','eye_disk_v','base_body_front','base_body_right','base_body_turn','eye_block'} <= streamed
 for offset in (0,20):
  values=dict(arm_ext_now=12.5+offset,arm_lift_now=32.5+offset,arm_yaw_now=-155+offset,
              eye_tray_soft=147+offset,eye_claw_soft=175-offset,eye_disk_u=71+offset,eye_disk_v=-42-offset)
  host.on_frames([values.get(host.id2name[i],0)for i in host.sel])
  for i in host.slow_ids:
   if host.id2name[i] in values:
    host.on_line('V %d %.3f'%(i,values[host.id2name[i]]))
  host.on_line('V %d 1'%circle_count)
  workspace.tick()
  for n,v in values.items():
   assert host.mission_values[n]==v
   assert ('%.2f'%v)in workspace.mechanism.text(),(n,workspace.mechanism.text())
 # A field beyond both stream channel limits must still get a background Q.
 overflow=next(i for i,v in host.table.items() if v['name'] in host.telemetry_names and i not in host.sel+host.slow_ids)
 host.visible_parameters=lambda:[]
 for i,v in host.table.items():host.value_times[v['name']]=time.monotonic()
 host.value_times[host.id2name[overflow]]=0
 host.poll_pending=None;host.poll_last_send=0;host._qpending=[]
 host.setup_panel.operation_busy=False;host.setup_panel.pending=None;host.setup_panel.queue.clear()
 host.observe_pending=host.q_loading=host.quiet=False
 host.poll_live()
 assert host.link.sent[-1]=='Q %d'%overflow,host.link.sent[-1]
# Old values are shown explicitly as old rather than silently called realtime.
host.value_times['arm_ext_now']=time.monotonic()-5
assert 's前' in workspace.mechanism_status_text(host.mission_values,time.monotonic())
workspace.case_servos.test_angles['G'].setValue(-155)
workspace.case_servos.test_angles['C'].setValue(175)
assert workspace.case_servos.test_angles['G'].value()==-155
assert workspace.case_servos.test_angles['C'].value()==175
# 常规调参不套旧表范围。横移专项有板端独立校验，单轮页输入整转速。
from lateral_panel import FIELDS
bounds = {workspace.lateral.edits['lat_'+key]:(lo,hi) for key,_,_,lo,hi in FIELDS}
for key,limits in [('lat_yaw_share',(.01,1)),('lat_sway_p',(.01,30)),('lat_sway_d',(0,3)),
                    ('lat_slew_mix',(0,1)),('lat_low_p',(.01,30)),('lat_low_d',(0,3))]:
 bounds[workspace.lateral.edits[key]]=limits
for i in range(1,5):
 bounds[workspace.lateral.edits['lat_kv%d'%i]]=(0,10)
 bounds[workspace.lateral.edits['lat_ka%d'%i]]=(0,100)
bounds[workspace.wheel_speed] = (-500,500)
for name, limits in {'nav_turn_dead': (.2,5), 'nav_turn_ff': (0,.3), 'nav_drive_mix': (0,1)}.items():
 bounds[host.mission_workspace.speed_fields[name]]=limits
for edit in host.findChildren(QtWidgets.QDoubleSpinBox):
 if edit in bounds:
  lo,hi=bounds[edit]
  edit.setValue(-123456.25);assert edit.value()==lo
  # 横移速度上限改为float最大值，大于测试输入。
  edit.setValue(123456.25);assert edit.value()==min(hi,123456.25)
  continue
 edit.setValue(-123456.25);assert edit.value()==-123456.25
 edit.setValue(123456.25);assert edit.value()==123456.25
# The transaction must preserve a value outside the obsolete table metadata range.
sent=[]
host.setup_panel.begin_operation=lambda:True
host.setup_panel.transact=lambda commands,done:sent.extend(commands)
workspace.apply_values({'eye_grab_contact_lift':-1234.5})
assert '-1234.5' in repr(sent),sent
# New localization gate must override the old GPS-fresh caption.
host.mission_values.update(loc_x=12,loc_y=34,loc_yaw=0,mis_loc_age_ms=0,loc_age_ms=0,loc_valid=0,loc_zeroed=0)
for name in ('loc_x','loc_y','loc_yaw'):host.value_times[name]=time.monotonic()
host.update_live_labels()
assert '未建立定位起点' in host.live_pose.text()
assert '定位新鲜' not in host.live_pose.text()
host.mission_values.update(loc_zeroed=1,loc_valid=0)
host.update_live_labels();assert 'loc_valid=0' in host.live_pose.text()
host.mission_values['loc_valid']=1
host.update_live_labels();assert '定位有效' in host.live_pose.text()
assert host.ser is None
del edit, bounds
host.link=None
host.close()
host.deleteLater()
from PyQt5.QtCore import QCoreApplication, QEvent
QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)
app.processEvents()
print('PASS live Qt: USB/BT streams, repeated actual frame updates, both circle axes, stale labels, overflow polling, free parameter writes and bounded test controls; no serial opened')
