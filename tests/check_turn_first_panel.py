"""Verify the real mission widgets, confirmed writes, mode readback and turn status."""
from pathlib import Path

test = Path(__file__).with_name('check_setup_panel.py')
namespace = {'__file__': str(test)}
prefix = test.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0]
exec(compile(prefix, str(test), 'exec'), namespace)
ui, panel, board, sent = (namespace[n] for n in ('ui', 'panel', 'board', 'sent'))
until, idle, app = (namespace[n] for n in ('until', 'idle', 'app'))
import mission_panel

board.values['nav_turn_first'] = 1
board.values['mis_nav_turn_speed'] = 2
workspace = mission_panel.configure_mission_window(ui)
assert workspace.turn_first.isChecked()
assert workspace.speed_fields['mis_nav_turn_speed'].value() == 2
panel.read_all()
until(lambda: panel.complete_snapshot and idle())
ui.mission_values.update(nav_turn_first=1, mis_nav_turn_speed=2, nav_yaw_P=6,
    mis_nav_running=0, act_kind=0, base_rel_active=0, nav_phase=5)
workspace.tick()
assert '先原地转向' in workspace.heading.text()
assert '先转后走' in workspace.speed_actual.text()

def writes_since(before):
    return [(ui.table[int(s.split()[1])]['name'], float(s.split()[2]))
            for s in sent[before:] if s.startswith('W ')]

workspace.turn_first.setChecked(False)
before = len(sent)
workspace.apply_speed(); until(idle)
assert writes_since(before)[-1] == ('nav_turn_first', 0)
assert board.values['nav_turn_first'] == 0 and not workspace.speed_dirty
workspace.tick()
assert not workspace.turn_first.isChecked() and '边走边转' in workspace.speed_actual.text()

ui.mission_values['mis_nav_running'] = 1
workspace.turn_first.setChecked(True)
before = len(sent)
workspace.apply_speed(); until(idle)
assert not writes_since(before), 'Mode/speed writes must wait until parked.'
ui.mission_values['mis_nav_running'] = 0
before = len(sent)
workspace.apply_speed(); until(idle)
assert writes_since(before)[-1] == ('nav_turn_first', 1)
assert board.values['nav_turn_first'] == 1 and not workspace.speed_dirty
ui.link = None; ui.close(); app.processEvents()
print('PASS: real Qt mode checkbox and 2rad/s default; confirmed writes/readback; turn-stage display; no mode change during navigation')
