"""Real Qt controls + production firmware simulator, without physical serial ports."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import sys
from PyQt5 import QtWidgets as W

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'pid_tuner'))
from vision_command_panel import VisionCommandPanel
from simulation.runtime import Engine

app = W.QApplication([])
class Panel:
    def __init__(self):
        self.cache, self.writes, self.transactions = {}, [], []
    def write_one(self, name, value): self.writes.append((name, value))
    def begin_operation(self): return True
    def commands(self, values): return values
    def transact(self, commands, done): self.transactions.append(commands); done()
    def end_operation(self): pass
    def fail(self, message): raise AssertionError(message)
class Host(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setup_panel = Panel()
        self.table = {2200: dict(name='test_send_resp', max=6),
                      2504: dict(name='ring_shift_test_cmd', max=1),
                      2480: dict(name='mcu_heartbeat_state', max=3)}
        self.mission_values, self.logs = {}, []
    def visible_parameters(self): return [2200]
    def log(self, message): self.logs.append(message)
host = Host()
widget = VisionCommandPanel(host)
for code in [0x39,0x43,0x45,0x25,0x24]: widget.buttons[code].click()
assert host.setup_panel.writes == [('test_send_resp',v) for v in [1,3,4,5,6]]
assert not host.setup_panel.transactions
widget.shift_button.click()
assert not host.setup_panel.transactions and host.logs
widget.fields['ring_shift_test_dy'].setValue(-50)
widget.fields['ring_shift_test_id'].setValue(23)
widget.shift_button.click()
assert host.setup_panel.transactions[-1] == [
    ('ring_shift_test_dx',0),('ring_shift_test_dy',-50),('ring_shift_test_time',30),
    ('ring_shift_test_id',23),('ring_shift_test_cmd',1)]
host.mission_values.update(mcu_heartbeat_state=2,mcu_boot_id=7,mcu_heartbeat_sequence=19,
                           ring_shift_state=2,ring_shift_id=23,manual_send_state=1)
widget.refresh()
assert 'BUSY' in widget.status.text() and 'boot_id 7' in widget.status.text() and '下一序号 19' in widget.status.text()
assert widget.fields['ring_shift_test_dy'].value()==-50
assert 2480 in host.visible_parameters()
host.table[2200]['max']=3;widget.refresh()
assert not widget.buttons[0x45].isEnabled() and not widget.buttons[0x25].isEnabled()
widget.timer.stop();widget.close();host.close()
print('PASS: real Qt buttons, ordered 0x23 writes, input retention, status updates and old-firmware gating')

engine = Engine()
try:
    def write(name,value): engine.set(name,value);engine.tick(.005)
    boot=engine.get('mcu_boot_id');sequence=engine.get('mcu_heartbeat_sequence')
    count=engine.get('mcu_heartbeat_tx_count')
    write('test_send_resp',5)
    assert engine.get('mcu_boot_id')==boot and engine.get('mcu_heartbeat_sequence')==(sequence+1)%65536
    assert engine.get('mcu_heartbeat_tx_count')==count+1 and engine.get('mcu_heartbeat_state')==0
    assert engine.get('test_send_resp')==0 and engine.get('mis_phase')==0
    write('test_send_resp',4)
    assert engine.get('manual_tx45_count')==1 and engine.get('mis_count')==0
    assert engine.get('mis_skip_vision')==0 and engine.get('mis_auto_nav')==1
    assert engine.get('mis_phase')==0 and engine.get('mis_wait')==1
    write('test_send_resp',6)
    assert engine.get('manual_send_state')==2  # No fictitious 0x24 DONE before a real request.
    engine.sim_fault(1,0)
    engine.sim_pose(-1942.708,999.389,180)
    write('mis_skip_vision',0);write('mis_debug_station',3);write('mis_debug_enter',2)
    for name,value in [('ring_shift_test_dx',0),('ring_shift_test_dy',50),
                       ('ring_shift_test_time',10),('ring_shift_test_id',23)]: write(name,value)
    write('ring_shift_test_cmd',1)
    assert engine.get('ring_shift_state')==2
    target=engine.get('ring_shift_target_y')
    write('test_send_resp',6)
    assert engine.get('manual_send_state')==1 and engine.get('ring_shift_state')==2
    for _ in range(150):
        engine.tick(.02)
        if engine.get('ring_shift_state')==3:break
    assert engine.get('ring_shift_state')==3 and engine.get('mis_count')==0 and engine.get('act_kind')==0
    write('ring_shift_test_cmd',1)
    assert engine.get('ring_shift_state')==3 and engine.get('ring_shift_target_y')==target
finally:
    engine.close()
print('PASS: normal 0x45/0x25/0x24 via production dispatcher; guarded 0x23 movement and duplicate protection')
