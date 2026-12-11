"""Real Qt regression: bounded serial writes and telemetry repaint backpressure."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import sys
import time
from unittest.mock import patch
from PyQt5 import QtWidgets

D = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(D / 'pid_tuner'))
import dbg_panel
from agv_setup_panel import blank_config, validate_config

app = QtWidgets.QApplication([])
ui = dbg_panel.Main()
ui.tmr.stop(); ui.live_timer.stop(); ui.plot_timer.stop()

class Serial:
    def __init__(self): self.closed = False
    def close(self): self.closed = True
    def write(self, data): return len(data)

def until(condition,seconds=2):
    deadline=time.monotonic()+seconds
    while not condition() and time.monotonic()<deadline:app.processEvents();time.sleep(.002)
    assert condition()
serial = Serial()
with patch.object(dbg_panel.serial, 'Serial', return_value=serial) as constructor, \
     patch.object(dbg_panel.Link, 'start'):
    ui.cmb_port.setCurrentText('TEST')
    ui.toggle()
    until(lambda:ui.link is not None)
    assert constructor.call_args.kwargs['write_timeout'] == 0.1
    ui.toggle()
assert serial.closed

class BlockedSerial:
    def write(self, data): raise dbg_panel.serial.SerialTimeoutException('timed out')

errors = []
link = dbg_panel.Link(BlockedSerial())
link.got_line.connect(errors.append)
assert link.send('P') is True
link.write_pending()
assert link.tx_failed and 'timed out' in errors[-1]

class Board:
    def send(self, command): pass
    def set_nchan(self, count): pass

ui.link = Board()
names = ['loc_x', 'loc_y', 'loc_yaw'] + ['sample_%d' % i for i in range(40)]
for ident, name in enumerate(names, 1):
    ui.table[ident] = dict(id=ident, name=name, type='f32', unit='', min=-50000,
                           max=50000, rw=True, scope='S', desc='')
ui.fill_params()
assert len(ui.sel) == 3
flush = ui.flush_telemetry_rows
paint_calls = []
def counted_flush():
    paint_calls.append(1)
    flush()
ui.flush_telemetry_rows = counted_flush
stamp = time.monotonic()
with patch.object(dbg_panel.time, 'monotonic', return_value=stamp) as clock:
    for i in range(1000):
        clock.return_value = stamp + i / 1000
        ui.on_frames([i, -i, 0])
assert ui.nframes == 1000 and ui.mission_values['loc_x'] == 999
assert len(paint_calls) <= 11, len(paint_calls)
ui.update_live_labels()
assert ui.tab[1][0].current_value == 999
assert '999' in ui.tab[1][0].actual.text()
row = ui.tab[1][0]
row.ed.setText('123'); row.dirty = True
ui.on_frames([1000, -1000, 0]); ui.update_live_labels()
assert row.ed.text() == '123' and row.current_value == 1000

for i in range(500): ui.log('line %d' % i)
assert ui.logbox.document().blockCount() <= 200
assert 'line 499' in ui.logbox.toPlainText()
assert 'line 0\n' not in ui.logbox.toPlainText()

config = blank_config()
assert 'x_up_y_left' in config['frame']
config['frame'] = 'field_x_down_y_left_initial_body_center'
try: validate_config(config)
except ValueError: pass
else: raise AssertionError('Old X-down route silently accepted')
assert '向上挪车X变小' in (D / 'pid_tuner/agv_setup_panel.py').read_text(encoding='utf-8')
ui.link = None; ui.close(); app.processEvents()
print('PASS: bounded TX/failure reporting,1000 cached frames with <=11 parameter repaints, latest value flush, draft preservation,200-line log bound and X-up route convention')
