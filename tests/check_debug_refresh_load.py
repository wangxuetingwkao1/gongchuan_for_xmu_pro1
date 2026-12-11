"""Replay a telemetry burst and check UI work, hidden plots and newest data."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import sys
import time
from unittest.mock import patch
from PyQt5 import QtWidgets

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pid_tuner'))
import dbg_panel

app = QtWidgets.QApplication([])
ui = dbg_panel.Main()
ui.tmr.stop(); ui.live_timer.stop(); ui.plot_timer.stop()

class Board:
    def send(self, command): pass
    def set_nchan(self, count): pass

ui.link = Board()
names = ['loc_x', 'loc_y', 'loc_yaw', 'gyro_yaw', 'grab_test', 'p_st',
         'st_st', 'ext.Now_Speed']
for ident, name in enumerate(names, 1):
    ui.table[ident] = dict(id=ident, name=name, type='f32', unit='',
                           min=-50000, max=50000, rw=True, scope='S', desc='')
ui.fill_params()
stamp = time.monotonic()
with patch.object(dbg_panel.time, 'monotonic', return_value=stamp) as clock, \
     patch.object(ui, 'refresh_overview', wraps=ui.refresh_overview) as overview, \
     patch.object(ui, '_update_yaw_label', wraps=ui._update_yaw_label) as yaw, \
     patch.object(ui, '_update_step_label', wraps=ui._update_step_label) as step:
    for i in range(1000):
        clock.return_value = stamp + i / 1000
        frame = [float(i) if ui.id2name[ident] in ('loc_x', 'ext.Now_Speed') else 0.0
                 for ident in ui.sel]
        ui.on_frames(frame)
    counts = (overview.call_count, yaw.call_count, step.call_count)
    assert all(1 <= count <= 11 for count in counts), counts
assert ui.nframes == 1000 and ui.mission_values['loc_x'] == 999
assert len(ui.plotbuf['ext.Now_Speed'][0]) == 1000
ui.update_live_labels()
assert ui.tab[1][0].current_value == 999

curve = ui.plot_curves['ext.Now_Speed']
with patch.object(curve, 'setData', wraps=curve.setData) as draw:
    ui.show(); app.processEvents()
    ui.tabs.setCurrentWidget(ui.wg_over); app.processEvents()
    ui.redraw()
    assert draw.call_count == 0, 'Hidden chart consumed redraw work'
    ui.tabs.setCurrentWidget(ui.wg_mech); app.processEvents()
    ui.redraw()
    assert draw.call_count == 1, 'Newly visible chart did not catch up'
    for _ in range(20): ui.redraw()
    assert draw.call_count == 1, 'Chart without new samples was recalculated'
    ui.on_frames(frame); ui.redraw()
    assert draw.call_count == 2

row = ui.tab[1][0]
row.set_value(999)
with patch.object(row.ed, 'setText', wraps=row.ed.setText) as edits, \
     patch.object(row.actual, 'setText', wraps=row.actual.setText) as labels:
    for _ in range(100): row.set_value(999)
    assert edits.call_count == labels.call_count == 0
row.ed.setText('123'); row.dirty = True
row.set_value(1000)
assert row.current_value == 1000 and row.ed.text() == '123'
ui.link = None; ui.close(); app.processEvents()
print('PASS: 1000 telemetry samples preserved; overview/yaw/step refresh counts=%s; '
      'hidden/unchanged plots skipped, visible plots catch up, unchanged controls '
      'avoid layout work, draft edits preserved' % (counts,))
