"""构造实际Qt调参窗口，遍历参数组和Case，不打开串口。"""
import os
from pathlib import Path
import sys

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'pid_tuner'))
from PyQt5 import QtWidgets
import dbg_panel
import action_tuner
import action_tuning_data as data

app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
host = dbg_panel.Main()
workspace = action_tuner.configure_action_window(host)
app.processEvents()
for kind in (1, 2, 3, 4):
    workspace.kind.setCurrentIndex(workspace.kind.findData(kind))
    workspace.rebuild()
    app.processEvents()
    for area in (workspace.mechanics_area, workspace.approach_area, workspace.motor_area):
        selector = area.findChild(QtWidgets.QComboBox)
        if selector:
            for index in range(selector.count()):
                selector.setCurrentIndex(index)
                app.processEvents()
    for index in range(workspace.steps.rowCount()):
        workspace.steps.selectRow(index)
        app.processEvents()  # 同名卡片存在于不同子面板，不能跨父控件mapTo。
        page = workspace.case_servos.area.widget()
        rendered = {name for name, cards in workspace.cards.items()
                    if any(page.isAncestorOf(card) for card in cards)}
        expected = {name for _, fields in data.case_parameter_groups(kind, index)
                    for name in fields}
        assert rendered == expected, (kind, index, expected - rendered, rendered - expected)
        assert workspace.mechanics_tabs.currentWidget() is workspace.case_servos
    assert workspace.steps.rowCount() == len(data.CASE_HELP[kind])
catalog = action_tuner.local_catalog()
names = {n for groups in list(data.MECHANICS.values()) + list(data.APPROACH.values()) +
         [data.COMMON, data.MOTOR_GROUPS] for _, fields in groups for n in fields}
assert not names - set(catalog), sorted(names - set(catalog))
assert data.TARGETS[2] == ('eye_align_y', 'eye_align_x')
# 点击同一个已选Case也能从全参数页切回；草稿不因换Case丢失。
workspace.kind.setCurrentIndex(workspace.kind.findData(1))
workspace.steps.selectRow(2)
app.processEvents()
assert {'eye_grab_contact_lift', 'eye_grab_gain_u', 'eye_grab_gain_v', 'eye_ext_max'} <= set(workspace.case_servos.shown_names)
page = workspace.case_servos.area.widget()
card = next(c for c in workspace.cards['eye_grab_contact_lift'] if page.isAncestorOf(c))
card.ed.setText('123')
card.ed.textEdited.emit('123')
workspace.steps.selectRow(6)
workspace.steps.selectRow(2)
app.processEvents()
page = workspace.case_servos.area.widget()
assert next(c for c in workspace.cards['eye_grab_contact_lift'] if page.isAncestorOf(c)).ed.text() == '123'
workspace.mechanics_tabs.setCurrentWidget(workspace.mechanics_area)
workspace.steps.cellClicked.emit(2, 0)
assert workspace.mechanics_tabs.currentWidget() is workspace.case_servos
# 同一个P3按站号展示两套独立参数，不能把暂存区写进粗加工参数。
workspace.follow.setChecked(False)
workspace.kind.setCurrentIndex(workspace.kind.findData(2))
workspace.steps.selectRow(3)
workspace.eye_station_box.setCurrentIndex(workspace.eye_station_box.findData(4))
app.processEvents()
assert 'eye_temp_ring_yaw_3' in workspace.case_servos.shown_names
assert 'eye_place_ring_yaw_3' not in workspace.case_servos.shown_names
workspace.eye_station_box.setCurrentIndex(workspace.eye_station_box.findData(2))
app.processEvents()
assert 'eye_place_ring_yaw_3' in workspace.case_servos.shown_names
for code in ('412+321+214+312', '452+321+254+312'):
    workspace._parse_task_code(code)
for code in ('111+123+111+321', '123+123+124+321'):
    try:
        workspace._parse_task_code(code)
        raise AssertionError('invalid task code accepted')
    except ValueError:
        pass
assert host.ser is None
# Diagnose the actual current grab blockers rather than equating received packets with visible objects.
workspace._update_eye_status(dict(eye_station=1,eye_active=1,eye_step=1,eye_wait=102,eye_disk_flags=0,eye_obs_flags=0),0)
assert '等有效新圆心' in workspace.eye_status.text()
assert '不可见' in workspace.eye_vision.text() and '不代表目标可见' in workspace.eye_vision.text()
workspace._update_eye_status(dict(eye_station=1,eye_active=0,eye_error=31,eye_setup_ready=0,eye_task_valid=1,eye_min_frames=3),0)
assert '机械确认=0' in workspace.eye_status.text() and '任务有效=1' in workspace.eye_status.text()
host.close()
app.processEvents()
print('PASS Qt calibration: all four pages/groups/cases, actual parameter IDs, task validation, safe same-name card scrolling; no serial opened')
