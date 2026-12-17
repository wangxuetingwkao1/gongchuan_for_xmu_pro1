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
# 抓回转前、侧环下降、中环下降分别检查伸出。
for ident,n in enumerate(('eye_back_center_limit_mm','eye_back_min_frames','eye_back_close_ms',
                          'eye_back_side_deg','eye_back_min_ext_mm'),8666):
    assert catalog[n]['id']==ident and catalog[n]['rw']
assert [step for step,_ in action_tuner.case_comments(4)] == [7,0,1,2,3,4,5,6]
back = {step:{n for _,fields in data.case_parameter_groups(4,step) for n in fields} for step in range(8)}
assert set(data.BACK_CENTER + data.BACK_CONFIRM + data.CENTER_PD) <= back[7]
assert not set(data.BACK_RING + data.BACK_TRACK[2:]) & back[7]
assert set(data.BACK_RING) <= back[0] and 'eye_back_open_deg' in back[0]
assert set(data.BACK_CONFIRM + data.BACK_TRACK) <= back[1]
assert not set(data.CENTER_PD) & back[1]
assert set(data.BACK_SIDE[1]) <= back[0] & back[1] & back[2]
assert set(data.BACK_TURN[1]) <= back[5] & back[6] & back[7]
assert 'eye_back_center_min_ext_mm' in back[7] and 'eye_back_min_ext_mm' not in back[7]
assert set(data.BACK_LOWER[1]) <= back[3] & back[4]
for ident, name in enumerate(('eye_back_center_min_ext_mm','eye_back_turn_min_ext_mm'),8674):
    assert catalog[name]['id']==ident and catalog[name]['rw'] and name in action_tuner.BACK_LIVE
    assert (name,'ext','absolute') in data.MEASURE_FIELDS[4]
assert {'eye_back_close_ms','eye_close_deg'} <= back[4] and 'eye_claw_close_ms' not in back[4]
assert all(not n.startswith('eye_back_assist_') and n != 'eye_min_frames' for step in back.values() for n in step)
assert workspace.gim_field.findData('eye_back_ring_yaw_3')>=0
assert ('eye_back_side_deg','yaw','work_gap') in [
    workspace.measure_field.itemData(i) for i in range(workspace.measure_field.count())]
workspace._update_eye_status(dict(eye_active=1,eye_station=3,eye_step=7,eye_block=126,eye_rx_reason=11,
                                  eye_block_actual=1,eye_block_limit=2,eye_back_side_deg=0,eye_back_min_ext_mm=0),0)
assert '1/2张新图' in workspace.eye_status.text() and '8669' in workspace.eye_status.text()
assert '抓回未到观察位' in workspace.eye_vision.text()
workspace._update_eye_status(dict(eye_active=1,eye_station=3,eye_step=0,eye_block=130,eye_ring=3,
                                  eye_block_actual=14.4,eye_block_limit=20,eye_back_side_deg=20,
                                  eye_back_open_deg=70,eye_back_open_ms=600,eye_back_turn_min_ext_mm=20,
                                  eye_back_center_min_ext_mm=20,eye_back_min_ext_mm=84.27),0)
assert all(v in workspace.eye_status.text() for v in ('14.40','20.00','84.27','70.0°','600 ms','8675'))
workspace._update_eye_status(dict(eye_active=1,eye_station=2,eye_step=3,eye_rx_reason=10,
                                  eye_align_dead=4,eye_stack_align_dead=3),0)
assert '半径 4.00 mm' in workspace.eye_status.text() and '放置未进入观察窗口' in workspace.eye_vision.text()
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
p3_drive = ('eye_place_yaw_share','eye_place_lat_min','eye_place_yaw_min','eye_place_turn_first')
for ident, name in zip((8671,8672,8673,8676),p3_drive):
    assert catalog[name]['id']==ident and catalog[name]['rw']
    assert name in workspace.case_servos.shown_names and name in action_tuner.REAR_LIVE
assert set(p3_drive).intersection(back[7]) == {'eye_place_yaw_share'}
assert 'eye_place_yaw_share' in action_tuner.BACK_LIVE
assert '单测保持启动航向' in data.HELP['eye_work_yaw'][1] and '自动用本站路线角' in data.CASE_HELP[3][0]
assert 'eye_align_min_speed' in back[7] and 'eye_align_min_speed' in workspace.case_servos.shown_names
assert '无视觉单Case' in data.HELP['eye_timeout_ms'][0]
assert 'eye_place_target_v' not in workspace.case_servos.shown_names
workspace.eye_station_box.setCurrentIndex(workspace.eye_station_box.findData(2))
app.processEvents()
assert 'eye_place_target_v' in workspace.case_servos.shown_names
assert set(p3_drive) <= set(workspace.case_servos.shown_names)
assert {'eye_place_fixed_ext','eye_place_min_ext','eye_place_observe_lift','eye_align_kp','eye_place_kp_v','eye_place_yaw_mode','eye_place_yaw_error'} <= set(workspace.case_servos.shown_names)
assert not {'eye_place_extra_mm','eye_place_ext_share','eye_stack_align_kp'} & set(workspace.case_servos.shown_names)
assert workspace.case_servos.case_test.run.isEnabled()
workspace.steps.selectRow(sorted(data.CASE_HELP[2]).index(4))
app.processEvents()
assert workspace.case_servos.case_test.run.isEnabled()
assert 'eye_place_contact_lift' in workspace.case_servos.shown_names
assert not set(p3_drive).intersection(workspace.case_servos.shown_names)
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
workspace._update_eye_status(dict(eye_station=0,eye_active=0,eye_error=20,eye_step=0,
                                  eye_block=66,eye_block_actual=113,eye_block_limit=0),0)
assert '拒绝启动' in workspace.eye_status.text() and '伸缩 ID6' in workspace.eye_status.text()
# 用真实参数表生成命令，回读由内存模拟，不发送到串口。
from unittest.mock import patch
updates = dict(zip(p3_drive[:3], (0.45,12,0.025)))
updates.update(eye_back_center_min_ext_mm=21, eye_back_turn_min_ext_mm=22, eye_place_turn_first=1.5)
writes = []
def respond(commands, done):
    writes.extend(commands)
    workspace.panel.cache.update(updates)
    done()
with patch.object(host, 'table', {v['id']:v for v in catalog.values()}), \
     patch.object(workspace.panel, 'begin_operation', return_value=True), \
     patch.object(workspace.panel, 'end_operation'), \
     patch.object(workspace.panel, 'transact', side_effect=respond):
    assert workspace.apply_values(updates)
    assert all(workspace.confirmed[n]==value for n,value in updates.items())
assert writes == ['W %d %.9f' % (ident,v) for ident,v in enumerate(updates.values(),8671)] + ['Q %d'%ident for ident in range(8671,8677)]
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
