import os,sys,time,math
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel,action_tuner
from action_tuning_data import APPROACH, MEASURE_FIELDS
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host=dbg_panel.Main()
w=action_tuner.configure_action_window(host)
w.timer.stop()
for k in (1,2,4,1):
    w.kind.setCurrentIndex(w.kind.findData(k))
    w.rebuild()
    app.processEvents()
    assert w.approach_area.isAncestorOf(w.travel)==(k==1)
    assert {n for _,ns in APPROACH[k] for n in ns} <= set(w.catalog)
    assert all(n in w.catalog for n,_,_ in MEASURE_FIELDS[k])
assert 'eye_back_contact_v' not in str(APPROACH[4])
assert 'eye_place_approach_lift' not in str(APPROACH[2])
w.pages.setCurrentWidget(w.approach_area)
class Passive:
    def send(self,*a):raise AssertionError('measurements must not transmit')
    def close(self):pass
host.link=Passive()
ui=w.travel
def pose(x,y,a,valid=1):
    for key,v in dict(loc_x=x,loc_y=y,loc_yaw=a,loc_valid=valid,loc_age_ms=4).items():
        host.mission_values[key]=v
        host.value_times[key]=time.monotonic()
ui.record('origin')
assert ui.origin is None
for yaw in (0,90,-90,180,42):
    pose(120,300,yaw)
    ui.record('origin')
    assert not ui.samples
    a=math.radians(yaw)
    for name,dist in [('front',37.5),('back',-19.5)]:
        pose(120-math.cos(a)*dist-math.sin(a)*3,300-math.sin(a)*dist+math.cos(a)*3,yaw)
        ui.record(name)
    assert ui.samples=={'front':37.5,'back':19.5},ui.samples
    ui.record('fill')
    assert w.drafts['eye_grab_forward_max']=='37.5' and w.drafts['eye_grab_back_max']=='19.5'
    assert 'eye_grab_feed_enable' not in w.drafts
    assert any(c.dirty and c.ed.text()=='19.5' for c in w.cards['eye_grab_back_max'] if w.approach_area.isAncestorOf(c))
pose(0,0,0);ui.record('origin')
pose(18,0,0);ui.record('front')
assert not ui.samples
host.value_times['loc_x']-=10;ui.record('back')
assert not ui.samples
pose(18,0,0,0);ui.record('back');assert not ui.samples
host.link=None;ui.refresh();assert ui.origin is None
host.close()
print('PASS Qt: measured travel for 5 headings, no serial writes, draft only, reversed/stale/disconnected samples refused')
