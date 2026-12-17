"""真实Qt提示与卡点/恢复日志；只读缓存，不发运动或跳步命令。"""
import csv
from pathlib import Path
import tempfile
import time

fixture = Path(__file__).with_name('check_setup_panel.py')
ns = {'__file__': str(fixture)}
exec(compile(fixture.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0], str(fixture), 'exec'), ns)
ui, app = ns['ui'], ns['app']
from mission_panel import configure_mission_window

workspace = configure_mission_window(ui)
directory = Path(tempfile.mkdtemp(prefix='agv-blockers-'))
observer = ui.observe_panel
observer.start_session(directory)
ui.mission_values.update(mis_station=3, mis_phase=2, mis_wait=6, act_kind=2, act_step=5,
                        act_wait=0, act_slot=2, mis_rx_code=0x31, mis_rx_slot=2,
                        field_warn_only=0, loc_x=1600, loc_y=-1050, loc_yaw=180, nav_fault=0, field_limit=0)
ui.value_times['mis_phase'] = time.monotonic()
observer.latest = dict(reason=16, wait_ms=3500, kind=2, step=5, stage=2)
observer.received_at = time.monotonic()
before = len(ns['sent'])
diagnostics = workspace.motion_diagnostics
diagnostics.tick()
diagnostics.tick()
log = observer.directory/'blockers.csv'
rows = list(csv.DictReader(log.open(encoding='utf-8-sig')))
assert len(rows) == 1 and rows[0]['act_step'] == '5'
assert '升降' in rows[0]['check_note'] and '3秒' in rows[0]['event']
assert '升降' in diagnostics.advice.text()

ui.mission_values.update(act_kind=0, mis_phase=1, mis_wait=16, nav_fault=1, field_hit=4,
                         field_limit=3, field_guard_enabled=1, field_warn_only=1, nav_conflict=1)
observer.latest = dict(reason=0, wait_ms=0)
diagnostics.tick()
assert '目标未启用' in diagnostics.advice.text() and '冲突' not in diagnostics.advice.text()
ui.mission_values.update(mis_wait=3, nav_fault=0)
diagnostics.tick()
rows = list(csv.DictReader(log.open(encoding='utf-8-sig')))
assert len(rows) == 3 and rows[-1]['nav_fault'] == '0'
assert ns['sent'][before:] == [], 'Diagnostics must not write motor/start commands'
ui.link = None
diagnostics.tick()
assert diagnostics.journal_file is None
observer.close_files()
ui.close()
app.processEvents()
print('PASS: real Qt lift/path explanations; prolonged-wait, duplicate suppression and recovery CSV; no control writes')
