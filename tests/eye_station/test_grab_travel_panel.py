import os,sys,time,math
from pathlib import Path
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel,action_tuner
from action_tuning_data import APPROACH, MEASURE_FIELDS, PD_GROUP, case_parameter_groups
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host=dbg_panel.Main()
w=action_tuner.configure_action_window(host)
w.timer.stop()
for k in (1,2,3,4,1):
    w.kind.setCurrentIndex(w.kind.findData(k))
    w.rebuild()
    app.processEvents()
    assert w.approach_area.isAncestorOf(w.travel)==(k==1)
    assert {n for _,ns in APPROACH[k] for n in ns} <= set(w.catalog)
    assert all(n in w.catalog for n,_,_ in MEASURE_FIELDS[k])
    ids={1:[8406,8408,8405,8407],2:[8419,8420],3:[8422,8423],4:[8413,8415,8414,8416]}[k]
    # P3替代旧P0。PD页还包括速度、加速度等和只读状态，逐项按当前板端目录检验。
    _,names=PD_GROUP[k]
    groups=case_parameter_groups(k,{1:1,2:3,3:0,4:1}[k])
    assert PD_GROUP[k] in groups
    selector=w.approach_area.widget().findChild(QtWidgets.QComboBox)
    selector.setCurrentIndex(APPROACH[k].index(PD_GROUP[k]))
    app.processEvents()
    assert all(any(w.approach_area.isAncestorOf(c) for c in w.cards[n]) for n in names)
    if k==1:
        assert 'eye_grab_yaw_ff' in names and w.catalog['eye_grab_yaw_ff']['id']==8677
        assert 'eye_grab_yaw_ff' in {n for _,ns in case_parameter_groups(1,3) for n in ns}
        text=w.approach_difference_text()
        assert 'G1高位目标' in text and 'G3低位目标' in text and '闭爪不等yaw' in text
    else:
        assert 'eye_grab_yaw_ff' not in names
    original=host.table
    host.table={w.catalog[n]['id']:w.catalog[n] for n in names}
    assert len(host.table)==len(names)
    assert list(host.table)[:len(ids)]==ids
    writable=[n for n in names if w.catalog[n]['rw']]
    assert w.panel.commands([(n,.025) for n in writable])==[f"W {w.catalog[n]['id']} 0.025000000" for n in writable]
    assert w.panel.queries(names)==[f'Q {i}' for i in host.table]
    host.table=original
    for i,n in zip(ids,names):
        assert f'F32RW({i},"{n}",{n},' in (Path(__file__).resolve().parents[2]/'USER/eye_debug_table.inc').read_text(encoding='utf8')
assert 'eye_back_contact_v' not in str(APPROACH[4])
assert 'eye_place_approach_lift' not in str(APPROACH[2]) and 'eye_temp_ring_ext_3' not in str(APPROACH[2])
assert {'eye_temp_observe_ext','eye_temp_target_v','eye_align_dead'} <= {n for _,names in APPROACH[2] for n in names}
w.pages.setCurrentWidget(w.approach_area)
w.approach_area.widget().findChild(QtWidgets.QComboBox).setCurrentIndex(1)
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
        pose(120+dist,303,yaw)
        ui.record(name)
    assert ui.samples=={'front':37.5,'back':19.5},ui.samples
    ui.record('fill')
    assert w.drafts['eye_grab_forward_max']=='37.5' and w.drafts['eye_grab_back_max']=='19.5'
    assert 'eye_grab_feed_enable' not in w.drafts
    assert any(c.dirty and c.ed.text()=='19.5' for c in w.cards['eye_grab_back_max'] if w.approach_area.isAncestorOf(c))
pose(0,0,0);ui.record('origin')
pose(-18,0,0);ui.record('front')
assert not ui.samples
host.value_times['loc_x']-=10;ui.record('back')
assert not ui.samples
pose(18,0,0,0);ui.record('back');assert not ui.samples
host.link=None;ui.refresh();assert ui.origin is None
host.close()
print('PASS Qt: measured travel for 5 headings, no serial writes, draft only, reversed/stale/disconnected samples refused')
