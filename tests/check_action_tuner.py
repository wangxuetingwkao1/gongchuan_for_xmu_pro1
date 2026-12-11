"""用真实Qt控件和模拟ACK检查调参入口、点动互斥、参数回读及源码保存。"""
import hashlib
from pathlib import Path
import shutil
import tempfile
import time
from unittest.mock import patch

test = Path(__file__).with_name('check_setup_panel.py')
namespace = {'__file__': str(test)}
prefix = test.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0]
exec(compile(prefix, str(test), 'exec'), namespace)
ui, panel, board, sent, app, until, idle = (namespace[n] for n in ('ui', 'panel', 'board', 'sent', 'app', 'until', 'idle'))
import action_tuner
from action_tuning_data import MECHANICS, APPROACH, COMMON, MOTOR_GROUPS

before = len(sent)
ws = action_tuner.configure_action_window(ui)
# Configuring a previously loaded panel may change telemetry subscriptions, never actions.
assert not any(line.startswith(('W ', 'J', 'A', 'H')) for line in sent[before:])
assert ui.tabs.count() == 7 and ws.pages.count() == 7
assert ui.mission_workspace is not None
assert {'跑点与全流程','路线改表','相对移动'} <= {ui.tabs.tabText(i) for i in range(ui.tabs.count())}
assert not ui.btn_ping.isHidden() and not ui.btn_pull.isHidden()
assert len(ui.sel) <= 43
assert ws.steps.rowCount() == 14
assert len({item['id'] for item in ws.catalog.values()}) == len(ws.catalog)
for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]:
    assert all(name in ws.catalog for _, names in groups for name in names)


def writes(start):
    return [(ui.table[int(line.split()[1])]['name'], float(line.split()[2]))
            for line in sent[start:] if line.startswith('W ')]


# Full flow arms vision navigation once, clears debug-only skip/freeze, and waits for actual 0x21.
ws.skip_align.setChecked(True)
ws.freeze_start.setChecked(True)
ws.follow.setChecked(False)
before = len(sent)
ws.start_visual_flow()
until(idle)
flow_writes = writes(before)
assert flow_writes == [('test_send_resp', 4)]
assert not ws.skip_align.isChecked() and not ws.freeze_start.isChecked() and ws.follow.isChecked()
assert not any(line.startswith(('JD', 'JK', 'AG', 'X ')) for line in sent[before:])
assert len(set(action_tuner.LIVE)-set(action_tuner.FAST)) <= 44
# Manual response buttons are notification-only, not progress or action controls.
for code, entry in [(0x39, 1), (0x43, 3), (0x25, 5), (0x24, 6)]:
    before = len(sent)
    ws.send_visual_response(code)
    until(idle)
    assert writes(before) == [('test_send_resp', entry)]
before = len(sent)
ws.hold_selected()
until(idle)
assert writes(before) == [('hold_case', 9)]
# Selecting/following an action while flow runs must not set a debug entry or reset the mission.
ui.mission_values.update(act_kind=2, act_step=1, mis_station=3, mis_phase=2, mis_nav_point=4,
                         mis_allowed=2, mis_wait=4, mis_rx_code=0x21, mis_rx_zone=3)
ui.value_times.update({name: time.monotonic() for name in ui.mission_values})
before = len(sent)
ws.tick()
assert ws.selected_kind() == 2 and not writes(before)
assert '粗加工①' in ws.flow_status.text() and '0x31' in ws.flow_status.text()
ui.mission_values.update(act_kind=0, mis_nav_running=1)
before = len(sent)
ws.start_visual_flow()
until(idle)
assert writes(before) == [('test_send_resp', 4)]  # Firmware arbitrates busy; panel never resets it.
ui.mission_values.update(mis_nav_running=0, mis_auto_nav=0, mis_station=0, mis_phase=0)
ws.freeze_start.setChecked(True)

for kind in (1, 2, 4, 3):
    ws.kind.setCurrentIndex(ws.kind.findData(kind))
    before = len(sent)
    ws.batch_buttons[kind].click()
    until(idle)
    commands = writes(before)
    assert commands[0] == ('mis_reset', 1)
    assert ('mis_debug_action', kind) in commands
    assert ('hold_case', {1: 9, 2: 3, 3: 3, 4: 8}[kind]) in commands
    assert commands[-1] == ('mis_debug_visual_start', 1)
    assert not any(name in ('mis_next', 'mis_debug_enter', 'test_send_resp') for name, _ in commands)

ws.kind.setCurrentIndex(ws.kind.findData(1))
# Four error displays use their own protocol/targets, not drafts or the latest unrelated command.
import struct
for kind, code, target in [(1, 0x33, (12, -50)), (2, 0x31, (0, 0)),
                           (3, 0x33, (2, -40)), (4, 0x33, (4, -30))]:
    ws.kind.setCurrentIndex(ws.kind.findData(kind))
    tx, ty = action_tuner.TARGETS[kind]
    ui.mission_values.update({tx: target[0], ty: target[1]})
    ui.value_times.update({tx: time.monotonic(), ty: time.monotonic()})
    payload = struct.pack('<hhHf', 20, -45, 3, 0)
    ui.observe_panel.on_wire('EV 1 1000000 %d 10 %s 0 0' % (code, payload.hex()))
    text = ws.approach_difference_text()
    assert ('ΔX=%+.2f' % (20-target[0])) in text and ('ΔY=%+.2f' % (-45-target[1])) in text
ws.kind.setCurrentIndex(ws.kind.findData(1))
before = len(sent)
card = ws.cards['grab_place_gim'][0]
card.ed.setText('34.5')
card.do_write()
assert 'grab_place_gim' not in ws.confirmed
until(idle)
assert writes(before) == [('grab_place_gim', 34.5)]
assert any(line == 'Q %d' % card.item['id'] for line in sent[before:])
assert ws.confirmed['grab_place_gim'] == 34.5 and not card.dirty
for text in ('nan', '999', '-1'):
    before = len(sent)
    card.ed.setText(text)
    card.do_write()
    assert not sent[before:]

# An invalid/unconfirmed value must not become a source write.
before = len(sent)
ws.apply_values({'lift_k': 0})
assert not sent[before:]
ws.cards['grab_ext_mm'][0].ed.setText('88.8')
ws.cards['grab_ext_mm'][0].dirty = True
ws.kind.setCurrentIndex(ws.kind.findData(2))
ws.kind.setCurrentIndex(ws.kind.findData(1))
assert ws.cards['grab_ext_mm'][0].ed.text() == '88.8' and ws.cards['grab_ext_mm'][0].dirty

# Point motion is blocked while an action is moving; allowed only after a matching case freeze.
board.values.update(act_kind=1, act_step=9, hold_case=0, act_wait=0, mis_nav_running=0,
                    base_rel_active=0, mis_allowed=1, mis_stop=0)
before = len(sent)
ws.guarded_command('JD 5')
until(idle)
assert 'JD 5' not in sent[before:]
board.values['hold_case'] = 9
before = len(sent)
ws.guarded_command('JD 5')
until(idle)
assert sent[before:].count('JD 5') == 1, (sent[before:], {n:panel.cache.get(n) for n in action_tuner.GUARD}, ui.log_lines[-6:])
board.values['mis_nav_running'] = 1
before = len(sent)
ws.guarded_command('JK -5')
until(idle)
assert 'JK -5' not in sent[before:]
board.values.update(act_kind=0, mis_nav_running=0, mis_allowed=0, mis_stop=1)
before = len(sent)
ws.guarded_command('JK -5')
until(idle)
assert sent[before:].count('JK -5') == 1

# Each servo has its own relative step. Direction is encoded in the board command.
board.values.update(act_kind=0, mis_phase=0, mis_stop=0, mis_nav_running=0,
                    base_rel_active=0, mis_pending_station=0)
for code, step in [('G', 5.25), ('C', 4.0), ('T', 8.75)]:
    field = ws.findChild(action_tuner.W.QDoubleSpinBox, 'servo_step_' + code)
    before = len(sent)
    field.setValue(step)
    assert len(sent) == before
    for direction, sign in [('plus', 1), ('minus', -1)]:
        button = ws.findChild(action_tuner.W.QPushButton, 'servo_jog_%s_%s' % (code, direction))
        before = len(sent)
        button.click()
        until(idle)
        assert [line for line in sent[before:] if line.startswith('J')] == ['J%s %.6f' % (code, sign * step)]
        assert not writes(before)

# The firmware reserves the servos during navigation, visual work, a frozen Case and H.
gimbal_plus = ws.findChild(action_tuner.W.QPushButton, 'servo_jog_G_plus')
for state in (dict(mis_phase=1), dict(mis_phase=2), dict(mis_phase=2, act_kind=1, act_step=9, hold_case=9),
              dict(mis_phase=4, mis_stop=1), dict(base_rel_active=1), dict(mis_pending_station=1)):
    board.values.update(mis_phase=0, act_kind=0, mis_stop=0, base_rel_active=0, mis_pending_station=0)
    board.values.update(state)
    before = len(sent)
    gimbal_plus.click()
    until(idle)
    assert not any(line.startswith(('J', 'W ')) for line in sent[before:])

# Measured travel uses encoder feedback, never target values. Copying does not transmit.
now = time.monotonic()
values = {'ext.Now_Angle': 100, 'lift.Now_Angle': -200, 'ext_k': .1, 'lift_k': .1, 'ext_dir': 1, 'lift_dir': 1}
ui.mission_values.update(values)
ui.value_times.update({name: now for name in values})
ws.record_baseline()
assert ws.baseline == dict(ext=10, lift=-20)
ui.mission_values.update({'ext.Now_Angle': 150, 'lift.Now_Angle': -260})
before = len(sent)
ws.measure_field.setCurrentIndex(0)
ws.copy_measurement()
assert float(ws.drafts['grab_ext_mm']) == 5 and not sent[before:]
ws.measure_field.setCurrentIndex(1)
ws.copy_measurement()
assert float(ws.drafts['grab_down_mm']) == 6
ws.gim_angle.setValue(36)
ws.copy_gimbal()
assert ws.drafts['grab_place_gim'] == '36' and not sent[before:]

# Persist only confirmed tuning values; controls and unconfirmed drafts must not enter firmware.
temp = Path(tempfile.mkdtemp(prefix='agv-action-tuner-test-'))
(temp / 'USER').mkdir()
for name in ('agv_actions.c', 'action_localization.c', 'mechanism_control.c'):
    shutil.copy2(action_tuner.ROOT / 'USER' / name, temp / 'USER' / name)
ws.confirmed.update(hold_case=9, place_tx=7, lift_ang_P=19)
with patch.object(action_tuner, 'ROOT', temp):
    ws.write_confirmed_source()
assert b'grab_place_gim = 34.5f;' in (temp / 'USER/agv_actions.c').read_bytes()
assert b'place_tx = 7.0f;' in (temp / 'USER/action_localization.c').read_bytes()
assert b'lift_ang_pid.P = 19.0f;' in (temp / 'USER/mechanism_control.c').read_bytes()
assert b'dbg_hold_case = 0U;' in (temp / 'USER/agv_actions.c').read_bytes()
assert len(list((temp / 'USER').glob('*.bak'))) == 3

ui.resize(1550, 980)
ui.show()
app.processEvents()
loop = namespace['QtCore'].QEventLoop()
namespace['QtCore'].QTimer.singleShot(250, loop.quit)
loop.exec_()
assert ui.grab().save(str(temp / 'mechanics.png'))
assert len(ui.visible_parameters()) < len(ui.table) / 2
ws.pages.setCurrentIndex(2)
app.processEvents()
assert ui.grab().save(str(temp / 'jog.png'))
assert len(ui.visible_parameters()) <= 11 + len(action_tuner.FLOW_FIELDS), [ui.table[i]['name'] for i in ui.visible_parameters()]
ws.kind.setCurrentIndex(ws.kind.findData(2))
ws.pages.setCurrentIndex(1)
app.processEvents()
assert ui.grab().save(str(temp / 'place-approach.png'))
ui.close()
print('PASS: unified45 request; manual39/43 notification only; non-resetting hold; passive action following; 4 three-piece entries; ACK/readback; guarded jog and three signed servo jogs; measured copy; source backup; bounded polling')
print('PREVIEWS:', temp)
