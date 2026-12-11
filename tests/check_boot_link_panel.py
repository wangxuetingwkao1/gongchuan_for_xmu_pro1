"""Replay boot telemetry and confirm it is visible before parameter subscription."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import random
import struct
import sys
from PyQt5 import QtWidgets

D = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(D / 'pid_tuner'))
import dbg_panel

app = QtWidgets.QApplication([])
ui = dbg_panel.Main()
ui.live_timer.stop(); ui.tmr.stop()
class Board:
    def __init__(self): self.sent = []
    def send(self, text): self.sent.append(text)
    def set_nchan(self, count): pass

board = Board(); ui.link = board
decoder = dbg_panel.Link(None, 1)
decoder.got_frames.connect(ui.on_frames)
decoder.got_line.connect(ui.on_line)
wire = (struct.pack('<12f', 0, 9, *([0] * 10)) + dbg_panel.TAIL) * 100
rng = random.Random(32); offset = 0
while offset < len(wire):
    n = rng.randint(1, 150)
    decoder.consume(wire[offset:offset+n]); offset += n
assert decoder.nraw_frames == 100 and ui.nframes == 100
assert not ui.parameters_loaded and not ui.mission_values

ui._handshake(); generation = ui.handshake_generation
assert board.sent == ['P']
ui._bootstrap_q(generation - 1)
assert board.sent == ['P']
ui._bootstrap_q(generation)
assert board.sent == ['P', 'Q'] and ui.q_loading
ui._bootstrap_q(generation)
assert board.sent == ['P', 'Q'], 'Duplicate automatic Q'
ui.on_line('ACK')
assert board.sent == ['P', 'Q'], 'Late ACK restarted the active Q'

class ShortSerial:
    def write(self, data): return len(data) - 1

short = dbg_panel.Link(ShortSerial(), 1)
errors = []; short.got_line.connect(errors.append)
assert short.send('P') is False and errors
ui.link = None; ui.close(); app.processEvents()
print('PASS: 100 default 12-channel boot frames counted before Q; automatic Q survives missing/late ACK; stale callback ignored; short serial write reported')
