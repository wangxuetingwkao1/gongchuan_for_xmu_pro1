"""Offline Qt check for the route lateral mode3 panel readback and apply path."""
import os
from pathlib import Path
import sys

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'pid_tuner'))
from PyQt5 import QtWidgets, sip
import dbg_panel
import mission_panel

app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host = dbg_panel.Main()
workspace = mission_panel.configure_mission_window(host)
app.processEvents()
assert mission_panel.RUN_POINT_IDS == (1,2,4,5,6,8,9,10,11)
editor = host.setup_panel.route_editor
assert tuple(row+1 for row in range(11) if not editor.points.isRowHidden(row)) == mission_panel.RUN_POINT_IDS
assert editor.tabs.tabText(0).startswith('9个运行点')
host.mission_values.update({'nav_command_yaw':180, 'mis_target_yaw':0})
host.mission_values.update({
    'nav_lat_enable': 0.0, 'nav_lat_active': 1.0,
    'nav_lat_p': 3.5, 'nav_lat_d': 0.18,
    'nav_lat_low_p': 4.0, 'nav_lat_low_d': 0.25,
    'nav_lat_share': 0.8, 'nav_lat_mix': 0.75,
    'nav_lat_ka1': 4.0, 'nav_lat_ka2': 4.0,
    'nav_lat_ka3': 0.0, 'nav_lat_ka4': 0.0,
    'nav_lat_turn': 0.5, 'nav_lat_error': -2.5,
})
workspace.tick()
assert '本段目标 yaw 180.0°' in workspace.heading.text()
text = workspace.nav_comp_actual.text()
assert 'Ka=4/4/0/0' in text and '低速P=4 D=0.25' in text
assert '本周期纠航=0.5 rad/s' in text
assert workspace.nav_comp_enable.isChecked() is False
# A user edit must survive the periodic board refresh until it is applied.
workspace.nav_comp_enable.setChecked(True)
workspace.tick()
assert workspace.nav_comp_enable.isChecked() is True

class FakePanel:
    operation_busy = False
    complete_snapshot = False
    def __init__(self):
        self.written = []
        self.queried = []
        self.ended = False
        self.failed = None
    def begin_operation(self):
        return True
    def commands(self, values):
        self.written.append(list(values))
        return ('CMD', list(values))
    def queries(self, names):
        self.queried.append(list(names))
        return ('QRY', list(names))
    def transact(self, request, done):
        # apply_nav_comp writes, then its readback callback queries.
        done()
    def end_operation(self):
        self.ended = True
    def fail(self, message):
        self.failed = message

original_panel = workspace.panel
fake = FakePanel()
workspace.panel = fake
workspace.apply_nav_comp()
assert fake.written == [[('nav_lat_enable', 1)]]
assert fake.failed is None and fake.ended
assert 'nav_lat_low_p' in fake.queried[-1] and 'nav_lat_ka4' in fake.queried[-1]
assert workspace.nav_comp_dirty is False
assert not hasattr(workspace, 'boundary_mode')
assert set(mission_panel.NAV_HEADING) <= set(mission_panel.TRACE_NAMES)
assert workspace.speed_fields['nav_yaw_P'].value() == 2
spec = {'nav_turn_dead': (2410, .2, 5, 1), 'nav_turn_ff': (2411, 0, .3, .1),
        'nav_drive_mix': (2412, 0, 1, .5)}
for name, (ident, low, high, default) in spec.items():
    field = workspace.speed_fields[name]
    assert (field.minimum(), field.maximum(), field.value()) == (low, high, default)
    host.table[ident] = {'id':ident, 'name':name}
host.mission_values.update(nav_turn_dead=1.5, nav_turn_ff=.12, nav_drive_mix=.6,
                           nav_conflict=1, field_limit=3, field_warn_only=1,
                           field_guard_enabled=1, field_hit=2, field_fault=4)
workspace.tick()
assert '冲突' not in workspace.nav_detail.text()
assert all(workspace.speed_fields[name].isEnabled() for name in spec)
assert '1.5°' in workspace.heading_actual.text() and '0.12 rad/s' in workspace.heading_actual.text()
workspace.speed_fields['nav_turn_ff'].setValue(.105)
workspace.tick()
workspace.apply_speed()
assert dict(fake.written[-1]).items() >= {'nav_turn_dead':1.5, 'nav_turn_ff':.105, 'nav_drive_mix':.6}.items()
assert set(fake.queried[-1]) >= set(spec)
for ident, *_ in spec.values():
    del host.table[ident]
workspace.tick()
assert all(not workspace.speed_fields[name].isEnabled() for name in spec)
workspace.apply_speed()
assert not set(spec).intersection(dict(fake.written[-1])) and not set(spec).intersection(fake.queried[-1])
assert dict(fake.written[-1])['nav_yaw_P'] == 2
workspace.panel = original_panel
host.close()
sip.delete(host)
print('PASS route mode3 panel: checkbox readback/dirty edit, full 1000 set display, apply/readback fields')
