"""Offline Qt check for the route lateral mode3 panel readback and apply path."""
import os
from pathlib import Path
import sys

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel
import mission_panel

app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host = dbg_panel.Main()
workspace = mission_panel.configure_mission_window(host)
app.processEvents()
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

fake = FakePanel()
workspace.panel = fake
workspace.apply_nav_comp()
assert fake.written == [[('nav_lat_enable', 1)]]
assert fake.failed is None and fake.ended
assert 'nav_lat_low_p' in fake.queried[-1] and 'nav_lat_ka4' in fake.queried[-1]
assert workspace.nav_comp_dirty is False
print('PASS route mode3 panel: checkbox readback/dirty edit, full 1000 set display, apply/readback fields')
