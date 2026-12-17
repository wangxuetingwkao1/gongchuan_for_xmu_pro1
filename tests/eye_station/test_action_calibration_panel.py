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
        expected = {name for _, fields in data.case_parameter_groups(kind, int(workspace.steps.item(index,0).text()))
                    for name in fields}
        assert rendered == expected, (kind, index, expected - rendered, rendered - expected)
        assert workspace.mechanics_tabs.currentWidget() is workspace.case_servos
    assert workspace.steps.rowCount() == len(action_tuner.case_comments(kind))
catalog = action_tuner.local_catalog()
for kind, step in ((1,1),(2,3),(3,0),(4,1)):
    fields = {n for _, names in data.case_parameter_groups(kind,step) for n in names}
    assert set(data.PD_GROUP[kind][1]) <= fields
assert catalog['eye_grab_min_ext']['id'] == 8522
assert catalog['eye_grab_pair_mm']['id'] == 8521
assert 'eye_grab_pair_mm' in {n for _, names in data.APPROACH[1] for n in names}
assert 'eye_grab_pair_mm' in {n for _, names in data.MECHANICS[1] for n in names}
for step in (1, 2):
    fields = {n for _, names in data.case_parameter_groups(1,step) for n in names}
    assert set(data.GRAB_FEED + data.GRAB_TRACK) - {'eye_grab_still_frames'} <= fields
    assert 'eye_grab_pair_mm' in fields and 'eye_grab_still_frames' not in fields and 'eye_grab_far_enable' not in fields
    assert all(n in catalog for n in fields)
back_deposit = {n for _,names in data.case_parameter_groups(4,5) for n in names}
back_tail = {n for _,names in data.case_parameter_groups(4,6) for n in names}
assert {'tray_id1_deg','tray_id2_deg','tray_id3_deg','eye_grab_last_clear_deg'} <= back_deposit
assert {'eye_tray_after_1','eye_tray_after_2','eye_tray_after_3','arm_work_yaw','eye_back_safe_lift'} <= back_tail
assert 'eye_stack_prepare_deg' not in {n for _,names in data.case_parameter_groups(3,1) for n in names}
assert {'eye_place_prepare_first','eye_place_prepare_next','eye_pick_prepare_ms'} <= {n for _,names in data.case_parameter_groups(3,1) for n in names}
stack = {n for _, names in data.case_parameter_groups(3,2) for n in names}
assert {'eye_stack_view_ext','eye_stack_contact_lift','eye_stack_safe_lift','arm_work_yaw'} <= stack
assert 'eye_stack_extra_mm' not in stack
assert not {'eye_stack_kp_u','eye_stack_ring_yaw_3','eye_stack_ring_ext_3'} & stack
blind = {n for _, names in data.case_parameter_groups(1,3) for n in names}
assert {'eye_grab_contact_lift','eye_grab_drop_speed','eye_grab_lift_rpm','eye_close_deg','eye_claw_close_ms'} <= blind
assert {'eye_grab_low_x','eye_grab_low_y','eye_grab_close_x','eye_grab_close_y','eye_grab_confirm_ms'} <= blind
assert {'eye_grab_drop_speed','eye_grab_drop_p','eye_grab_drop_i','eye_grab_drop_d','eye_grab_lift_rpm'} <= blind
assert not {'eye_back_yaw_speed','eye_back_window_u','eye_back_kp_u'} & stack
assert all(n in catalog for n, *_ in action_tuner.STACK_CSV_PARAMS)
from stack_approach_csv import StackCalibrationCsv
import tempfile, csv, time
with tempfile.TemporaryDirectory() as folder:
    p=Path(folder)/'points.csv'
    rec=StackCalibrationCsv(p)
    rec.append('observe','A',{'eye_wire_x':42},{'eye_wire_x':time.monotonic()-.1},'ring2')
    rec.close()
    with p.open(encoding='utf-8-sig') as f: row=next(csv.DictReader(f))
    assert row['group']=='ring2' and row['eye_wire_x']=='42' and float(row['eye_wire_x_pc_age_ms'])>=99
    assert row['eye_wire_y']==''
names = {n for groups in list(data.MECHANICS.values()) + list(data.APPROACH.values()) +
         [data.COMMON, data.MOTOR_GROUPS] for _, fields in groups for n in fields}
assert not names - set(catalog), sorted(names - set(catalog))
assert data.TARGETS[2] == ('eye_place_target_u', 'eye_place_target_v')
workspace.kind.setCurrentIndex(workspace.kind.findData(3))
workspace.steps.selectRow(0)
app.processEvents()
assert {'eye_stack_base_gain', 'eye_stack_base_speed'} <= set(workspace.case_servos.shown_names)
assert not {'eye_align_gain', 'eye_align_yaw_gain'} & set(workspace.case_servos.shown_names)
assert catalog['eye_stack_base_gain']['id'] == 8385
assert catalog['eye_stack_base_speed']['id'] == 8386
workspace._update_eye_status(dict(eye_station=5,eye_active=1,eye_step=0,eye_block=50,
                                 eye_block_actual=8,eye_block_limit=3),0)
assert '底盘XY还差8.00mm' in workspace.eye_status.text()
# 点击同一个已选Case也能从全参数页切回；草稿不因换Case丢失。
workspace.kind.setCurrentIndex(workspace.kind.findData(1))
workspace.steps.selectRow(3)
app.processEvents()
assert {'eye_grab_contact_lift', 'eye_close_deg', 'eye_ext_max'} <= set(workspace.case_servos.shown_names)
page = workspace.case_servos.area.widget()
card = next(c for c in workspace.cards['eye_grab_contact_lift'] if page.isAncestorOf(c))
card.ed.setText('123')
card.ed.textEdited.emit('123')
workspace.steps.selectRow(6)
workspace.steps.selectRow(3)
app.processEvents()
page = workspace.case_servos.area.widget()
assert next(c for c in workspace.cards['eye_grab_contact_lift'] if page.isAncestorOf(c)).ed.text() == '123'
workspace.mechanics_tabs.setCurrentWidget(workspace.mechanics_area)
workspace.steps.cellClicked.emit(3, 0)
assert workspace.mechanics_tabs.currentWidget() is workspace.case_servos
# 同一个P3按站号展示两套独立参数，不能把暂存区写进粗加工参数。
workspace.follow.setChecked(False)
workspace.kind.setCurrentIndex(workspace.kind.findData(2))
workspace.steps.selectRow(sorted(data.CASE_HELP[2]).index(3))
workspace.eye_station_box.setCurrentIndex(workspace.eye_station_box.findData(4))
app.processEvents()
assert 'eye_temp_target_v' in workspace.case_servos.shown_names
assert 'eye_place_target_v' not in workspace.case_servos.shown_names
workspace.eye_station_box.setCurrentIndex(workspace.eye_station_box.findData(2))
app.processEvents()
assert 'eye_place_target_v' in workspace.case_servos.shown_names
assert {'eye_place_fixed_ext','eye_place_min_ext','eye_place_observe_lift','eye_align_kp','eye_place_kp_v','eye_place_yaw_mode','eye_place_yaw_error'} <= set(workspace.case_servos.shown_names)
assert not {'eye_place_extra_mm','eye_place_ext_share','eye_stack_align_kp'} & set(workspace.case_servos.shown_names)
assert workspace.case_servos.case_test.run.isEnabled()
workspace.steps.selectRow(sorted(data.CASE_HELP[2]).index(4))
app.processEvents()
assert workspace.case_servos.case_test.run.isEnabled()
assert 'eye_place_contact_lift' in workspace.case_servos.shown_names
workspace.steps.selectRow(sorted(data.CASE_HELP[2]).index(2))
app.processEvents()
assert 'eye_pick_prepare_ms' in workspace.case_servos.shown_names
workspace.kind.setCurrentIndex(workspace.kind.findData(1))
workspace.steps.selectRow(sorted(data.CASE_HELP[1]).index(5))
app.processEvents()
assert 'eye_claw_close_ms' in workspace.case_servos.shown_names
assert 'eye_grab_close_ms' not in workspace.case_servos.shown_names
workspace.steps.selectRow(sorted(data.CASE_HELP[1]).index(10))
app.processEvents()
assert {'eye_grab_last_clear_deg','eye_grab_last_clear_ms'} <= set(workspace.case_servos.shown_names)
for code in ('412+321+214+312', '452+321+254+312'):
    workspace._parse_task_code(code)
for code in ('111+123+111+321', '123+123+124+321'):
    try:
        workspace._parse_task_code(code)
        raise AssertionError('invalid task code accepted')
    except ValueError:
        pass
assert host.ser is None
# Keep the complete pose and freshness set inside the 43/12 fast channels used by the state page.
assert {'loc_x','loc_y','loc_yaw','loc_valid','loc_zeroed','loc_age_ms'} <= set(action_tuner.LIVE[:43])
assert {'loc_x','loc_y','loc_yaw','loc_valid','loc_zeroed','loc_age_ms'} <= set(host.action_ble_fast)
# Diagnose the actual current grab blockers rather than equating received packets with visible objects.
workspace._update_eye_status(dict(eye_station=1,eye_active=1,eye_step=1,eye_wait=102,eye_disk_flags=0,eye_obs_flags=0),0)
assert '等有效新圆心' in workspace.eye_status.text()
assert '不可见' in workspace.eye_vision.text() and '不代表目标可见' in workspace.eye_vision.text()
workspace._update_eye_status(dict(eye_station=1,eye_active=0,eye_error=31,eye_setup_ready=0,eye_task_valid=1,eye_min_frames=3),0)
assert '机械确认=0' in workspace.eye_status.text() and '任务有效=1' in workspace.eye_status.text()
host.close()
app.processEvents()
print('PASS Qt calibration: all four pages/groups/cases, actual parameter IDs, task validation, safe same-name card scrolling; no serial opened')

assert workspace.pages.isTabEnabled(workspace.pages.indexOf(workspace.stack_csv))
assert set(data.STACK_ZERO_FIELDS) <= {n for _, names in data.case_parameter_groups(3,0) for n in names}
from stack_approach_csv import PARAMS as active_stack_params
assert not {"eye_stack_kp_u","eye_stack_ext_speed"} & {n for n,*_ in active_stack_params}

for kind,step,family in ((1,1,'grab'),(3,0,'stack')):
 fields={n for _,items in data.case_parameter_groups(kind,step) for n in items}
 assert {'eye_'+family+'_slew_mix','eye_'+family+'_ka1','eye_'+family+'_kv1'} <= fields
