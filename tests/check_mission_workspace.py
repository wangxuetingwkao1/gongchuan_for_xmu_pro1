"""专用面板真实Qt控件、启动命令顺序、行应用与航向记录验证。"""
import csv
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

test = Path(__file__).with_name('check_setup_panel.py')
namespace = {'__file__': str(test)}
prefix = test.read_text(encoding='utf-8').split('before=len(sent);panel.read_all();')[0]
exec(compile(prefix, str(test), 'exec'), namespace)
ui, panel, board, sent = (namespace[n] for n in ('ui', 'panel', 'board', 'sent'))
until, idle = namespace['until'], namespace['idle']
app, QtWidgets = namespace['app'], namespace['QtWidgets']
import mission_panel

before = len(sent)
workspace = mission_panel.configure_mission_window(ui)
assert not sent[before:], 'Opening a workspace must not write commands.'
assert [ui.tabs.tabText(i) for i in range(ui.tabs.count())] == ['运行', '路线改表', '视觉记录', '视觉命令', '屏幕UART4记录', '相对移动', '离线仿真']
assert not panel.route_editor.tabs.tabBar().isHidden()
assert not ui.btn_rst.isVisible()
assert not ui.btn_ping.isHidden() and not ui.btn_pull.isHidden()
assert ui.btn_pull.text() == '重拉表 Q'
assert not ui._qpending
panel.read_all(); until(lambda: panel.complete_snapshot and idle())
before = len(sent)
ui.btn_ping.click()
assert sent[before:] == ['P']


def writes_since(before):
    return [(ui.table[int(s.split()[1])]['name'], float(s.split()[2]))
            for s in sent[before:] if s.startswith('W ')]


workspace.station.setCurrentIndex(4)
before = len(sent)
workspace.start_points(); until(idle)
writes = writes_since(before)
assert writes[0] == ('mis_reset', 1)
assert not any(n in ('field_guard_enabled', 'field_warn_only') for n, _ in writes)
assert ('mis_skip_vision', 1) in writes and ('mis_auto_nav', 0) in writes
assert writes[-3:] == [('mis_debug_station', 5), ('mis_debug_enter', 1), ('mis_next', 1)]
assert not any(n == 'test_send_resp' for n, _ in writes)

before = len(sent)
workspace.start_full_flow(); until(idle)
writes = writes_since(before)
assert writes == [('test_send_resp', 4)], writes

before = len(sent)
workspace.start_station_flow(); until(idle)
assert writes_since(before)[-2:] == [('mis_debug_station', 5), ('mis_debug_enter', 1)]
assert not any(n in ('field_guard_enabled', 'field_warn_only') for n, _ in writes_since(before))

for kind in range(1, 5):
    before = len(sent)
    workspace.start_batch(kind); until(idle)
    writes = writes_since(before)
    assert not any(n in ('field_guard_enabled', 'field_warn_only') for n, _ in writes)
    assert ('mis_debug_action', kind) in writes and writes[-1] == ('mis_debug_visual_start', 1)

# “下一点” preserves the board's visual mode, even if the hidden checkbox is stale.
ui.mission_values.update(mis_phase=1, mis_skip_vision=0, act_kind=0, base_rel_active=0)
blocked = panel.skip_vision.blockSignals(True)
panel.skip_vision.setChecked(True)
panel.skip_vision.blockSignals(blocked)
before = len(sent)
workspace.next_point(); until(idle)
assert writes_since(before) == [('mis_skip_vision', 0), ('mis_next', 1)]
ui.mission_values['mis_nav_running'] = 1
before = len(sent)
workspace.start_points()
assert not writes_since(before), 'Restart cannot interrupt a running navigation.'
workspace.apply_speed()
assert not writes_since(before), 'Speed apply must wait for a stop.'
ui.mission_values['mis_nav_running'] = 0

# Applying speeds confirms both actual values; it does not start/reset anything.
workspace.speed_fields['mis_nav_speed'].setValue(500)
workspace.speed_fields['mis_nav_turn_speed'].setValue(.7)
before = len(sent)
workspace.apply_speed(); until(idle)
tuning = [('nav_turn_dead', 1), ('nav_turn_ff', .1), ('nav_drive_mix', .5)]
available = [(name, val) for name, val in tuning if name in board.byname]
assert writes_since(before) == [('mis_nav_speed', 500), ('mis_nav_turn_speed', .7), ('nav_yaw_P', 2), *available, ('nav_turn_first', 1)]
assert not workspace.speed_dirty
workspace.tick()
assert '500.00 mm/s' in workspace.speed_actual.text()

# Selected row apply only touches its own groups, retaining the other row's draft.
editor = panel.route_editor
editor.points.item(7, 1).setText('123.5')
editor.points.item(8, 1).setText('222')
editor.points.selectRow(7)
ui.tabs.setCurrentIndex(1)
button = next(b for b in ui.tabs.widget(1).findChildren(QtWidgets.QPushButton) if b.text() == '应用本行')
before = len(sent)
button.click(); until(idle)
assert board.config['points'][7]['target'][0] == 123.5
assert board.config['points'][8]['target'][0] == 0
assert editor.dirty('point', 8)
assert not any(n in ('mis_reset', 'mis_next', 'mis_stop', 'field_guard_enabled') for n, _ in writes_since(before))

# Capture still uses the selected route row and the existing confirmed transaction.
panel.kind.setCurrentIndex(0)
button = next(b for b in ui.tabs.widget(1).findChildren(QtWidgets.QPushButton) if b.text() == '采集并应用这一组')
button.click(); until(idle)
assert board.config['points'][7]['target'][:2] == [123.4, 567.8]

# Display both yaw sources separately; identify a 17-degree reported heading error.
ui.mission_values.update(mis_station=5, mis_nav_point=8, nav_phase=2, nav_axis=1,
    mis_target_yaw=0, loc_yaw=17, gyro_yaw=-16, mis_wait=3, mis_phase=1,
    mis_skip_vision=1, field_guard_enabled=0, nav_fault=0)
workspace.tick()
assert '原料②' in workspace.progress.text()
assert '定位 yaw 17.0°' in workspace.heading.text() and '陀螺仪 Z -16.0°' in workspace.heading.text()
assert '第二轴' in workspace.heading.text()

# Both visits request region 4, but the first requires 0x31 and the second 0x33.
signal_column = editor.points.columnCount() - 1
assert '0x31平面放置' in editor.points.item(4, signal_column).text()
assert '0x33码垛' in editor.points.item(8, signal_column).text()
assert not editor.points.item(4, signal_column).flags() & mission_panel.QtCore.Qt.ItemIsEditable
ui.value_times['mis_phase'] = time.monotonic()
for station, point, allowed, expected in [(4, 5, 2, '0x31 放置'), (7, 9, 3, '0x33 码垛')]:
    ui.mission_values.update(mis_station=station, mis_nav_point=point, mis_allowed=allowed,
                             mis_phase=2, mis_wait=4, mis_skip_vision=0)
    workspace.tick()
    assert expected in workspace.expected_signal.text()
ui.mission_values.update(mis_station=8, mis_nav_point=10, mis_phase=1, mis_wait=3)
workspace.tick()
assert '到点11才回0x39' in workspace.expected_signal.text()

# The dedicated view must keep its read-only telemetry fresh even with no Param rows.
polled = {ui.table[i]['name'] for i in ui.visible_parameters()}
assert {'mis_nav_speed', 'mis_nav_turn_speed', 'gyro_yaw', 'nav_phase', 'mis_rx_x'} <= polled

out = Path(tempfile.mkdtemp(prefix='agv-mission-panel-'))
with patch.object(mission_panel, '__file__', str(out / 'mission_panel.py')):
    ui.ser = object()
    ui.value_times['loc_yaw'] = time.monotonic()
    workspace.write_trace()
    assert workspace.trace_file is not None
    trace_path = Path(workspace.trace_file.name)
    rows = list(csv.DictReader(trace_path.open(encoding='utf-8-sig', newline='')))
    assert rows[0]['loc_yaw'] == '17' and rows[0]['gyro_yaw'] == '-16'
    assert rows[0]['mis_target_yaw'] == '0'
    assert all(float(rows[0][name]) == value for name, value in available)
    # Stale pose and disabled recording must not fabricate fresh data.
    workspace.last_trace = 0
    ui.value_times['loc_yaw'] = 0
    workspace.write_trace()
    assert len(list(csv.DictReader(trace_path.open(encoding='utf-8-sig')))) == 1
    workspace.record.setChecked(False)
    workspace.write_trace()
    assert workspace.trace_file is None
    ui.ser = None

ui.resize(1450, 900)
ui.tabs.setCurrentIndex(0)
ui.show(); app.processEvents()
ui.grab().save(str(out / 'mission-panel.png'))
ui.tabs.setCurrentIndex(1); app.processEvents()
ui.grab().save(str(out / 'route-panel.png'))
workspace.close_trace()
ui.link = None
ui.close(); app.processEvents()
print('PASS: mission tabs; confirmed manual/full/station start sequences; no vision-mode override; busy gating; speed readback; point-only apply/capture; two yaw sources and fresh-pose CSV.')
print('SCREENSHOTS: ' + str(out))
