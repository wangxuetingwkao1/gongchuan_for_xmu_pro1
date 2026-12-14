"""四状态机面板真实按钮 + 模拟板端应答，不连接串口。"""
import os
import re
import sys
import time
from pathlib import Path

os.environ['QT_QPA_PLATFORM'] = 'offscreen'
root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'pid_tuner'))
from PyQt5 import QtCore, QtWidgets
import action_tuner
import dbg_panel

app = QtWidgets.QApplication([])
ui = dbg_panel.Main()
ws = action_tuner.configure_action_window(ui)
panel = ui.setup_panel
for filename in ('dbg_link.c', 'eye_debug_table.inc', 'route_debug_table.inc', 'mech_cal_debug_table.inc'):
    source = (root / 'USER' / filename).read_text(encoding='utf8')
    for ident, name in re.findall(r'U8R[WO]\(\s*(\d+)\s*,\s*"([^"]+)"', source):
        ui.table[int(ident)] = dict(id=int(ident), name=name, scope='S', type='u8')

sent = []
state = dict(mis_phase=1, mis_wait=2, route_estop=1)

class Board:
    def send(self, command):
        sent.append(command)
        parts = command.split()
        if command == 'CE 0':
            state['cal_enabled'] = 0
            reply = 'OK CAL 0'
        elif parts[0] == 'Q':
            name = ui.table[int(parts[1])]['name']
            reply = f'V {parts[1]} {state.get(name, 0)}'
        elif parts[0] == 'W':
            name = ui.table[int(parts[1])]['name']
            value = int(float(parts[2]))
            if (name, value) == ('mis_reset', 1):
                state['mis_reset'] = 1
                QtCore.QTimer.singleShot(15, lambda: state.update(
                    mis_reset=0, mis_phase=0, mis_stop=0, route_estop=1, mis_nav_running=0))
            elif (name, value) == ('eye_cmd', 3):
                state['eye_active'] = 0
            elif (name, value) == ('route_cmd', 5):
                assert not state['mis_reset'] and not state.get('eye_active')
                state['route_estop'] = 0
            else:
                raise AssertionError(command)
            reply = 'OK W'
        else:
            raise AssertionError(command)
        QtCore.QTimer.singleShot(0, lambda: ui.on_line(reply))
        return True

ui.link = Board()
ui.parameters_loaded = True

def run():
    sent.clear()
    ws.exit_route_button.click()
    start = time.monotonic()
    while panel.operation_busy and time.monotonic() - start < 4:
        app.processEvents()
        time.sleep(.001)
    assert not panel.operation_busy, sent
    assert all(s.startswith(('Q ', 'W ')) or s == 'CE 0' for s in sent)
    return [int(s.split()[1]) for s in sent if s.startswith('W ')]

assert run() == [2001, 9000], sent
assert '可以点动' in ws.jog_status.text()
state.update(mis_phase=4, mis_stop=1, eye_active=1, eye_step=250)
assert run() == [2001, 8000, 9000]
state.update(eye_active=1, eye_step=3)
assert run() == [] and 'CE 0' not in sent and '作业' in panel.transaction_error
state.update(eye_active=0, act_kind=2)
assert run() == [2001, 9000] and 'act_kind' in panel.transaction_error
state.update(act_kind=0, eye_test_active=1)
assert run() == [] and '单Case' in panel.transaction_error
state.update(eye_test_active=0, base_rel_active=1)
assert run() == [] and '相对移动' in panel.transaction_error
state.update(base_rel_active=0, cal_enabled=1, cal_state=1)
assert run() == [] and '采集' in panel.transaction_error
ui.table.pop(9000)
assert run() == [] and not sent and 'route_cmd' in panel.transaction_error
ui.link = None
ui.close()
print('PASS: route wait, stop latch, active work, busy readback, missing parameter')
