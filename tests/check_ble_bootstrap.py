"""BLE首次先确认ACK再传大表，USB保留原来不依赖ACK的恢复流程。"""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import sys
from PyQt5 import QtWidgets
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pid_tuner'))
import dbg_panel

app = QtWidgets.QApplication([])
class Board:
    def __init__(self): self.sent = []
    def send(self, command): self.sent.append(command); return True
    def set_nchan(self, count): pass

for mode in (0, 2):
    ui = dbg_panel.Main()
    ui.cmb_transport.blockSignals(True); ui.cmb_transport.setCurrentIndex(mode); ui.cmb_transport.blockSignals(False)
    board = Board(); ui.link = board
    ui._handshake(); generation = ui.handshake_generation
    ui._bootstrap_q(generation)
    assert board.sent == (['P'] if mode == 2 else ['P', 'Q'])
    ui.on_line('ACK')
    assert board.sent == ['P', 'Q'], board.sent
    assert not ui.handshake_wait_ack and ui.q_loading
    ui.on_line('ACK'); ui._ack_check(generation, 2)
    assert board.sent == ['P', 'Q'], 'ACK must not restart Q or keep pinging during Q'
    ui.link = None; ui.close()
print('PASS: BLE waits for real ACK before Q; USB recovery unchanged; no duplicate Q/false ACK timeout')
