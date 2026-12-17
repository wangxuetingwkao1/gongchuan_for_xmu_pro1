"""机构与四状态机专用入口。通信复用原面板，写入必须ACK后回读。"""
import csv
import json
import math
from pathlib import Path
import re
import shutil
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets as W
import pyqtgraph as pg
import dbg_panel
from numeric_inputs import unlimit_numeric_input
from agv_observe_panel import KINDS, STEP_TEXT
from agv_setup_panel import STATIONS
from mission_panel import WAIT_TEXT, STATION_ZONES, NAV_HEADING
from grab_diagnostics import grab_condition_text
from chassis_csv import CORE as CHASSIS_CORE, FAST as CHASSIS_FAST, FIELDS as CHASSIS_FIELDS, HEADER as CHASSIS_HEADER, P3_DRIVE, sample as chassis_csv_sample
from back_approach_csv import BackApproachPage, FIELDS as BACK_CSV_FIELDS, PARAMS as BACK_CSV_PARAMS
from stack_approach_csv import StackApproachPage, PARAMS as STACK_CSV_PARAMS, FIELDS as STACK_CSV_FIELDS, CAL_FIELDS
from action_tuning_data import (HELP, MECHANICS, APPROACH, COMMON, MOTOR_GROUPS,
                                TARGETS, MEASURE_FIELDS, CASE_HELP, description)

ROOT = Path(__file__).resolve().parents[1]
CHASSIS_CSV_DIR = ROOT / 'pid_tuner' / 'logs' / 'chassis'
# 眼在手上固件(eye_station.c)：站内四动作状态/视觉/定位字段名，全部来自 USER/eye_debug_table.inc。
MECHANISM_LIVE = [
    'arm_ext_now', 'arm_lift_now', 'arm_yaw_now', 'eye_tray_soft', 'eye_claw_soft']
# CH343的43路包含最前限位、目标X和下列前41项，B7两轴速度与卡点必须同帧。
FAST = MECHANISM_LIVE + [
    'loc_x', 'loc_y', 'loc_yaw', 'loc_valid', 'loc_zeroed', 'loc_age_ms',
    'eye_active', 'eye_step', 'eye_substep', 'eye_station', 'eye_error', 'eye_disk_u', 'eye_disk_v',
    'eye_back_cmd_yaw', 'eye_back_cmd_ext', 'eye_back_goal_yaw', 'eye_back_goal_ext',
    'eye_du', 'eye_dv', 'eye_disk_flags', 'eye_wait', 'eye_home_done', 'eye_stable',
    'eye_block', 'eye_block_actual', 'eye_block_limit', 'eye_obs_u', 'eye_obs_v', 'eye_obs_flags',
    'eye_obs_seq', 'eye_rx_reason', 'eye_ext_error', 'eye_lift_error',
    'base_body_right', 'base_body_front', 'base_body_turn',
    'eye_hold_case', 'eye_front_valid', 'eye_target_type', 'eye_target_label',
    'eye_obs_job', 'eye_state_ms', 'eye_wire_count', 'eye_slot', 'eye_test_active', 'eye_test_state', 'eye_test_error']
# 机构与圆心优先进入R/B；剩余字段由后台Q持续读回。
LIVE = FAST + [
    'eye_disk_count', 'arm_feedback_ok', 'eye_ext_error', 'eye_lift_error', 'eye_yaw_target_legacy',
    'eye_tray_target', 'eye_claw_target', 'eye_wait', 'eye_done', 'eye_missing', 'eye_batch',
    'eye_slot', 'eye_ring', 'eye_label', 'eye_stable', 'eye_du', 'eye_dv', 'loc_x', 'loc_y',
    'loc_yaw', 'loc_valid', 'loc_age_ms', 'loc_src', 'eye_wire_count', 'eye_wire_x', 'eye_wire_y',
    'eye_target_type', 'eye_target_label', 'eye_rx_reason', 'eye_cmd', 'eye_item', 'eye_home_done',
    'eye_teach_mask', 'eye_state_ms', 'eye_complete_count', 'eye_rx_count', 'eye_rx_bad',
    'eye_rx_old', 'eye_tx26_count', 'eye_obs_seq', 'eye_obs_job', 'eye_obs_flags', 'eye_obs_u',
    'eye_obs_v', 'eye_queue_drops', 'arm_zeroed', 'loc_zeroed', 'loc_result', 'field_reverse_x',
    'field_reverse_y', 'field_axes_confirmed', 'zone2_x', 'zone2_y', 'zone2_yaw', 'eye_yaw_error',
    'eye_wire_color', 'eye_wire_slot', 'eye_wire_ring', 'eye_wire_job', 'eye_wire_station',
    'eye_qr_count', 'eye_qr_bad', 'eye_qr_result', 'arm_work_yaw',
    'eye_setup_ready', 'eye_task_valid', 'eye_min_frames']
BACK_LIVE = ['eye_place_yaw_share','eye_back_observe_ext','eye_back_approach_lift','eye_back_contact_lift','eye_back_center_limit_mm',
             'eye_back_min_frames','eye_back_target_v','eye_back_target_u','eye_back_window_v','eye_back_window_u',
             'eye_back_kp_v','eye_back_kp_u','eye_align_kp','eye_ring','eye_back_side_deg','eye_back_min_ext_mm',
             'eye_back_center_min_ext_mm','eye_back_turn_min_ext_mm','eye_back_open_deg','eye_back_open_ms','eye_ext_max']
REAR_LIVE = P3_DRIVE + ['eye_place_yaw_mode','eye_place_yaw_error','eye_work_yaw','eye_place_fixed_ext','eye_place_min_ext',
             'eye_align_dead','eye_stack_min_frames','eye_stack_yaw_dead','eye_align_yaw_dead'] + [
    'eye_'+area+'_'+suffix for area in ('place','temp')
    for suffix in ('target_v','target_u','observe_lift','observe_ext','contact_lift')]
LIVE += ['eye_verify_state','eye_verify_seq','eye_verify_result','eye_verify_seen','eye_verify_retries']
LIVE += ['eye_test_station', 'eye_test_case', 'eye_test_slot', 'eye_test_ring', 'eye_test_active', 'eye_test_state', 'eye_test_error', 'eye_test_phase', 'eye_test_ms', 'eye_test_mask']
LIVE += ['manual_send_state', 'manual_tx39_count', 'manual_tx43_count', 'manual_tx45_count']
LIVE += ['motor_can_bus', 'base_rel_axes_version', 'base_rel_block',
    'base_wheel_lf_id', 'base_wheel_rf_id', 'base_wheel_rr_id', 'base_wheel_lr_id']
LIVE += ['agv_sp%d_%s' % (i, axis) for i in range(4) for axis in 'PID']
LIVE += ['agv_w%d_%s' % (i, axis) for i in range(4) for axis in ('t', 'a')]
LIVE += ['base_rx_%d' % i for i in range(1,5)] + ['arm_rx_5', 'arm_rx_6', 'arm_rx_7']
LIVE += BACK_CSV_FIELDS
LIVE = list(dict.fromkeys(['eye_front_x','eye_grab_goal_x']+LIVE))
FLOW_FIELDS = ['eye_active', 'eye_station', 'eye_batch', 'eye_cmd', 'eye_step', 'eye_substep',
               'eye_wait', 'eye_error', 'eye_done', 'eye_missing']
GUARD = ['eye_active', 'eye_step', 'eye_wait', 'eye_error']
SERVO_JOG_GUARD = ['eye_active', 'eye_step', 'eye_wait', 'arm_feedback_ok']

# kind -> eye_station 值；eye_station 1抓取 2放置 3抓回 4平放 5码垛。平放(4)与放置同算法。
KIND_STATION = {1: 1, 2: 2, 3: 5, 4: 3}
STATION_KIND = {1: 1, 2: 2, 3: 4, 4: 2, 5: 3}
KIND_FAMILY = {1: 'grab', 2: 'place', 3: 'stack', 4: 'back'}


def local_catalog():
    """断开时只预览源码初值，不冒充板上实测值。ID/名称从本工程枚举与 *.inc 解析。"""
    header = (ROOT / 'USER/dbg_link.h').read_text(encoding='utf-8-sig')
    ids, value = {}, -1
    enum = re.search(r'typedef enum\s*\{([^{}]*)\}\s*DbgId;', header, re.S)
    if enum:
        block = re.sub(r'/\*.*?\*/|//[^\n]*', '', enum[1], flags=re.S)
        for part in block.split(','):
            match = re.fullmatch(r'\s*(DBG_\w+)(?:\s*=\s*(\d+))?\s*', part)
            if match:
                value = int(match[2]) if match[2] else value + 1
                ids[match[1]] = value
    result = {}
    # 眼在手上固件的参数表拆在多个 .inc 里(dbg_link.c 逐个 #include)，逐个解析。
    sources = [ROOT / 'USER/dbg_link.c', ROOT / 'USER/eye_debug_table.inc',
               ROOT / 'USER/route_debug_table.inc', ROOT / 'USER/mech_cal_debug_table.inc']
    for path in sources:
        if not path.is_file():
            continue
        source = path.read_text(encoding='utf-8-sig')
        for match in re.finditer(r'^\s*(F32RW|F32RO|U8RW|U8RO|U32RO|U32RW)\s*\(([^\n]+)\),?', source, re.M):
            args = next(csv.reader([match[2]], skipinitialspace=True))
            if len(args) not in (6, 8):
                continue
            ident = int(args[0]) if args[0].isdigit() else ids.get(args[0])
            if ident is None:
                continue
            rw = match[1].endswith('RW')
            result[args[1]] = dict(id=ident, name=args[1], ptr=args[2], rw=rw,
                type='f32' if match[1].startswith('F32') else 'u8',
                min=float(args[3].rstrip('fFuU')) if rw else 0,
                max=float(args[4].rstrip('fFuU')) if rw else 0,
                unit=args[5] if rw else args[3], scope=(args[6] if rw else args[4]).strip("'"),
                desc=args[7] if rw else args[5])
    return result


def case_comments(kind):
    """读取 USER/eye_station.c 的 EyeStation_<Grab/Place/Back/Stack> 全部 case。"""
    if kind in (2, 3):  # P/S复用CarryStation，不再按函数内switch提取。
        return sorted(CASE_HELP[kind].items())
    name = {1: 'Grab', 2: 'Place', 3: 'Stack', 4: 'Back'}[kind]
    source = (ROOT / 'USER/eye_station.c').read_text(encoding='utf-8-sig')
    block = source.split('void EyeStation_' + name + '(void)', 1)[1].split('\nvoid ', 1)[0]
    result = []
    for m in re.finditer(r'case\s+(\d+)\s*:\s*(?:/\*\s*(.*?)\s*\*/)?', block):
        step, text = int(m[1]), (m[2] or '').strip()
        result.append((step, CASE_HELP.get(kind, {}).get(step) or text or
                       'EyeStation_%s 步骤 %d（见 USER/eye_station.c）' % (name, step)))
    # B7只在进站时执行一次，单Case按同样顺序走到B0。
    if kind == 4:
        return sorted(result, key=lambda item: -1 if item[0] == 7 else item[0])
    return sorted(result)


class ParameterCard(dbg_panel.TuningParam):
    def __init__(self, item, workspace, online):
        super().__init__(item, workspace.host, workspace.host.log)
        self.workspace, self.online = workspace, online
        title, help_text = description(item['name'], item['desc'])
        self.layout().itemAt(0).widget().setText(title + ('  ' + item['unit'] if item['unit'] else ''))
        variable = W.QLabel(item['name'] + '  ｜  ' + title)
        variable.setStyleSheet('color:#697786;font-size:12px')
        self.layout().insertWidget(1, variable)
        self.lbl_desc.setText(help_text)
        self.setMinimumWidth(300)
        self.lbl_desc.setStyleSheet("font-size:14px;color:#5a6570")
        self.actual.setStyleSheet("font-size:15px")
        self.ed.setMinimumHeight(38)
        self.ed.setStyleSheet("font-size:18px;font-weight:bold")
        self.layout().itemAt(0).widget().setStyleSheet("font-size:16px;font-weight:bold")
        self.setStyleSheet('ParameterCard{border:1px solid #d9e0e6;border-radius:5px;background:#fff;}')
        for button in self.findChildren(W.QPushButton):
            button.setEnabled(online)
            if button.text() == '写入':
                button.setText('应用并回读')
        default = workspace.host.code.get(item.get('ptr', workspace.host.n2v.get(item['name'], '')))
        if default is not None:
            self.ed.setText(str(default))
        if not online:
            self.actual.setText('源码初值：%s（未读取板子）' % (default if default is not None else '--'))
        draft = workspace.drafts.get(item['name'])
        if draft is not None:
            self.ed.setText(draft)
            self.dirty = True

    def do_write(self):
        self.workspace.apply_values({self.item['name']: self.ed.text()})

    def update_age(self, now, disconnected=False):
        if getattr(self, 'online', True):
            super().update_age(now, disconnected)


class ChassisPidPage(W.QWidget):
    """四轮底盘速度环 PID + 逼近 CSV 记录（旧版底盘伺服页的简化版）。"""

    WHEELS = ['左前', '右前', '右后', '左后']

    def __init__(self, workspace):
        super().__init__()
        self.workspace = workspace
        self.host = workspace.host
        self.csv_file = None
        self.csv_writer = None
        self.csv_count = 0
        self.csv_t0 = 0.0
        self.csv_stamp = None
        self.csv_profile_saved = None
        self.wheel_file = None
        self.wheel_writer = None
        self.wheel_count = 0
        self.wheel_t0 = 0.0
        W.QApplication.instance().aboutToQuit.connect(self.close_csv)
        W.QApplication.instance().aboutToQuit.connect(self.close_wheel_csv)
        layout = W.QVBoxLayout(self)
        note = W.QLabel(
            '四轮速度环 PID。逼近时主要看 base_body_right/front/turn、loc_x/y/yaw、'
            '四轮目标/实际。开始CSV后将底盘指令和八路轮速放入同一遥测帧；不同步或陈旧的核心值留空，sample_valid=0。应用只写RAM。')
        note.setWordWrap(True)
        layout.addWidget(note)

        self.pid_edits = {}
        pid_row = W.QHBoxLayout()
        for axis in 'PID':
            pid_row.addWidget(W.QLabel(axis))
            edit = W.QLineEdit()
            edit.setPlaceholderText('统一 %s' % axis)
            edit.setMinimumWidth(110)
            pid_row.addWidget(edit)
            self.pid_edits[axis] = edit
        layout.addLayout(pid_row)

        bar = W.QHBoxLayout()
        self.button(bar, '读取四轮 PID', self.read_pid)
        self.button(bar, '整体写入四轮 PID（RAM）', self.write_pid)
        self.csv_button = W.QPushButton('开始 CSV')
        self.csv_button.setCheckable(True)
        self.csv_button.toggled.connect(self.toggle_csv)
        bar.addWidget(self.csv_button)
        self.csv_label = W.QLabel('CSV 未开始')
        self.csv_label.setStyleSheet('color:#176276')
        bar.addWidget(self.csv_label, 1)
        layout.addLayout(bar)

        wheel_bar = W.QHBoxLayout()
        self.wheel_button = W.QPushButton('四轮速度曲线 CSV')
        self.wheel_button.setCheckable(True)
        self.wheel_button.toggled.connect(self.toggle_wheel_csv)
        wheel_bar.addWidget(self.wheel_button)
        self.wheel_label = W.QLabel('四轮速度 CSV 未开始')
        self.wheel_label.setStyleSheet('color:#176276')
        wheel_bar.addWidget(self.wheel_label, 1)
        layout.addLayout(wheel_bar)

        hist = W.QTableWidget(0, 3)
        hist.setHorizontalHeaderLabels(['时间', '字段', '值'])
        hist.horizontalHeader().setStretchLastSection(True)
        hist.setMinimumHeight(150)
        self.history = hist
        layout.addWidget(hist)
        self.refresh_pid()

    @staticmethod
    def names(axis):
        return ['agv_sp%d_%s' % (i, axis) for i in range(4)]

    def refresh_pid(self):
        for axis in 'PID':
            value = self.host.mission_values.get('agv_sp0_' + axis)
            text = '' if value is None else ('%.6g' % float(value))
            self.pid_edits[axis].setText(text)

    def read_pid(self):
        self.refresh_pid()
        self.host.log('已读取四轮统一 PID；显示值为第1轮，写入会覆盖四轮。')

    def write_pid(self):
        values = {}
        try:
            for axis in 'PID':
                text = self.pid_edits[axis].text().strip()
                if not text:
                    self.host.log('P/I/D 有空值，未写入。')
                    return
                v = float(text)
                for i in range(4):
                    values['agv_sp%d_%s' % (i, axis)] = v
        except ValueError:
            self.host.log('PID 里有非法数字，未写入。')
            return
        self.workspace.apply_values(values)

    def csv_profile(self, enabled, owner='chassis'):
        current = getattr(self.host,'wheel_csv_owner',None)
        if enabled and current:
            if current == owner: return
            raise ValueError('已有底盘或码垛同帧CSV在记录，请先停止。')
        if not enabled and current != owner: return
        if enabled:
            if getattr(getattr(self.host,'lateral_page',None),'file',None):
                raise ValueError('请先结束横移专项 CSV。')
            if not self.host.link or not self.host.parameters_loaded:
                raise ValueError('先连接并完成参数配置，再开始CSV。')
            present = {it['name'] for it in self.host.table.values()}
            missing = set(CHASSIS_CORE) - present
            if missing:
                raise ValueError('固件缺少轮速字段：' + '、'.join(sorted(missing)))
            self.csv_profile_saved = (self.host.telemetry_names, self.host.fast_telemetry_names)
            self.host.telemetry_names = list(dict.fromkeys(CHASSIS_FAST + CHASSIS_FIELDS + self.host.telemetry_names))
            self.host.fast_telemetry_names = list(CHASSIS_FAST)
            if owner == 'stack':
                # CH343同帧带电流/定位/卡点；蓝牙前12路仍保留完整轮速核心。
                self.host.fast_telemetry_names += ['lat_out%d'%i for i in range(1,5)] + ['lat_can%d'%i for i in range(1,5)] + ['loc_yaw','eye_station','eye_obs_flags','eye_du','eye_dv','eye_block','eye_active','eye_stable']
            self.host.chassis_csv_active = True
            self.host.wheel_csv_owner = owner
        elif self.csv_profile_saved is not None:
            self.host.telemetry_names, self.host.fast_telemetry_names = self.csv_profile_saved
            self.csv_profile_saved = None
            self.host.chassis_csv_active = False
            self.host.wheel_csv_owner = None
        else:
            return
        if self.host.parameters_loaded:
            self.host.fill_params()  # 仅切R/B订阅，不发运动和PID命令。
        if not enabled:
            self.host.tabs.currentChanged.emit(self.host.tabs.currentIndex())

    def toggle_csv(self, checked):
        if checked:
            try:
                self.csv_profile(True)
                folder = CHASSIS_CSV_DIR
                folder.mkdir(parents=True, exist_ok=True)
                path = folder / ('chassis_pid_' + time.strftime('%Y%m%d_%H%M%S') + '.csv')
                self.csv_file = path.open('w', encoding='utf-8-sig', newline='')
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow(CHASSIS_HEADER)
                self.csv_count = 0
                self.csv_stamp = None
                self.csv_t0 = time.monotonic()
                self.csv_label.setText('同帧CSV: %s' % path)
                self.host.log('底盘CSV已启用同帧轮速；统计只用sample_valid=1的行：%s' % path)
                self.csv_timer = QtCore.QTimer(self)
                self.csv_timer.setInterval(50)
                self.csv_timer.timeout.connect(self.csv_sample)
                self.csv_timer.start()
            except (OSError, ValueError) as exc:
                self.host.log('CSV未开始：%s' % exc)
                self.csv_button.setChecked(False)
        else:
            self.close_csv()
            self.csv_profile(False)

    def close_csv(self):
        if getattr(self, 'csv_timer', None) is not None:
            self.csv_timer.stop()
        if self.csv_file is not None:
            self.csv_file.close()
        self.csv_file = self.csv_writer = None
        self.csv_label.setText('CSV已保存：%d行；统计前筛选sample_valid=1' % self.csv_count)

    def toggle_wheel_csv(self, checked):
        if checked:
            try:
                if not self.host.link or not self.host.parameters_loaded:
                    raise ValueError('未连接或参数未加载，不能开始四轮速度CSV')
                folder = CHASSIS_CSV_DIR.parent / 'wheel_speed'
                folder.mkdir(parents=True, exist_ok=True)
                path = folder / ('wheel_speed_' + time.strftime('%Y%m%d_%H%M%S') + '.csv')
                self.wheel_file = path.open('w', encoding='utf-8-sig', newline='')
                self.wheel_writer = csv.writer(self.wheel_file)
                header = ['t',
                          'agv_w0_t', 'agv_w0_a', 'agv_w1_t', 'agv_w1_a',
                          'agv_w2_t', 'agv_w2_a', 'agv_w3_t', 'agv_w3_a',
                          'base_body_right', 'base_body_front', 'base_body_turn',
                          'loc_x', 'loc_y', 'loc_yaw',
                          'agv_sp0_P', 'agv_sp0_I', 'agv_sp0_D',
                          'agv_sp1_P', 'agv_sp1_I', 'agv_sp1_D',
                          'agv_sp2_P', 'agv_sp2_I', 'agv_sp2_D',
                          'agv_sp3_P', 'agv_sp3_I', 'agv_sp3_D']
                self.wheel_writer.writerow(header)
                self.wheel_count = 0
                self.wheel_t0 = time.monotonic()
                self.wheel_label.setText('四轮速度 CSV: %s' % path)
                self.host.log('四轮速度曲线 CSV 开始：%s' % path)
                self.wheel_timer = QtCore.QTimer(self)
                self.wheel_timer.setInterval(50)
                self.wheel_timer.timeout.connect(self.wheel_sample)
                self.wheel_timer.start()
            except (OSError, ValueError) as exc:
                self.host.log('四轮速度 CSV 未开始：%s' % exc)
                self.wheel_button.setChecked(False)
        else:
            self.close_wheel_csv()

    def close_wheel_csv(self):
        if getattr(self, 'wheel_timer', None) is not None:
            self.wheel_timer.stop()
        if getattr(self, 'wheel_file', None) is not None:
            self.wheel_file.close()
        self.wheel_file = None
        self.wheel_writer = None
        self.wheel_label.setText('四轮速度 CSV 已保存：%d行' % getattr(self, 'wheel_count', 0))

    def wheel_sample(self):
        if getattr(self, 'wheel_writer', None) is None:
            return
        d = self.host.mission_values
        def v(name):
            return d.get(name, '')
        row = ['%.4f' % (time.monotonic() - self.wheel_t0),
               v('agv_w0_t'), v('agv_w0_a'), v('agv_w1_t'), v('agv_w1_a'),
               v('agv_w2_t'), v('agv_w2_a'), v('agv_w3_t'), v('agv_w3_a'),
               v('base_body_right'), v('base_body_front'), v('base_body_turn'),
               v('loc_x'), v('loc_y'), v('loc_yaw'),
               v('agv_sp0_P'), v('agv_sp0_I'), v('agv_sp0_D'),
               v('agv_sp1_P'), v('agv_sp1_I'), v('agv_sp1_D'),
               v('agv_sp2_P'), v('agv_sp2_I'), v('agv_sp2_D'),
               v('agv_sp3_P'), v('agv_sp3_I'), v('agv_sp3_D')]
        self.wheel_writer.writerow(row)
        self.wheel_count += 1
        if self.wheel_count % 20 == 0:
            self.wheel_file.flush()

    def csv_sample(self):
        if self.csv_writer is None:
            return
        row, stamp = chassis_csv_sample(self.host.mission_values, self.host.value_times,
                                        time.monotonic() - self.csv_t0)
        if stamp is not None and stamp == self.csv_stamp:
            return  # 同一帧只记一次，不能把重复缓存算成多次实测。
        self.csv_stamp = stamp
        self.csv_writer.writerow(row)
        self.csv_count += 1
        if self.csv_count % 20 == 0:
            self.csv_file.flush()

    @staticmethod
    def button(layout, text, callback):
        b = W.QPushButton(text)
        b.clicked.connect(callback)
        layout.addWidget(b)
        return b


class GrabTravel(W.QGroupBox):
    """用与固件 GrabPosition 相同的进站航向计算前后余量，只填面板草稿。"""
    def __init__(self, workspace):
        super().__init__('原料区前后行程采集 · 不发运动命令')
        self.workspace = workspace
        self.origin = self.link = None
        self.samples = {}
        layout = W.QVBoxLayout(self)
        tip = W.QLabel('在抓取停车点记基准。前限朝转盘（地图+X），后限远离转盘（地图−X），与车头无关。'
                       '全程不归零、不切换定位。两边采完再填草稿，前后补偿开关仍需手动设为1。')
        tip.setWordWrap(True)
        layout.addWidget(tip)
        self.live = W.QLabel()
        self.result = W.QLabel()
        for line in (self.live, self.result):
            line.setWordWrap(True)
            line.setStyleSheet('font-size:15px;color:#006064')
        layout.addWidget(self.live)
        row = W.QHBoxLayout()
        for key, caption in [('origin','① 记进站点'), ('front','② 记前停点'), ('back','③ 记后停点'), ('fill','④ 填入前后行程')]:
            workspace.button(row, caption, lambda checked=False, k=key: self.record(k))
        layout.addLayout(row)
        layout.addWidget(self.result)
        self.refresh()

    def pose(self):
        host = self.workspace.host
        d = host.mission_values
        now = time.monotonic()
        names = ('loc_x','loc_y','loc_yaw','loc_valid')
        if not host.link or any(n not in d or not math.isfinite(d[n]) or
                                now - host.value_times.get(n, 0) > 0.75 for n in names):
            return None
        if not d['loc_valid'] or (now - host.value_times.get('loc_age_ms', 0) < 1 and d.get('loc_age_ms', 0) > 500):
            return None
        return tuple(d[n] for n in names[:3])

    def offset(self, pose):
        x, y, yaw = self.origin
        dx, dy = pose[0] - x, pose[1] - y
        a = math.radians(yaw)
        return (dx, -math.sin(a)*dx + math.cos(a)*dy)

    def refresh(self):
        if self.origin is not None and self.link is not self.workspace.host.link:
            self.origin = self.link = None
            self.samples.clear()
            self.result.setText('连接已变更，请重记进站点。')
        pos = self.pose()
        if pos is None:
            self.live.setText('等待有效的全场定位 X、Y、yaw。')
            return
        text = '当前 X %.1f  Y %.1f mm  航向 %.1f°' % pos
        if self.origin is not None:
            text += '  ｜  相对进站  地图ΔX %+.1f mm  车右 %+.1f mm' % self.offset(pos)
        self.live.setText(text)

    def record(self, key):
        self.refresh()
        pose = self.pose()
        if pose is None:
            self.result.setText('定位无效或未刷新，本次未采集。')
            return
        if key == 'origin':
            self.origin = pose
            self.link = self.workspace.host.link
            self.samples.clear()
        elif self.origin is None:
            self.result.setText('请先记进站点。')
            return
        elif key == 'fill':
            if len(self.samples) != 2:
                self.result.setText('还需要分别记录前停点和后停点。')
                return
            self.workspace.draft_value('eye_grab_forward_max', self.samples['front'])
            self.workspace.draft_value('eye_grab_back_max', self.samples['back'])
            self.result.setText('前 %.1f / 后 %.1f mm 已填入草稿。核对开关和数值，点“应用本页改动”，再重新启动本站。' %
                                (self.samples['front'], self.samples['back']))
            return
        else:
            front, side = self.offset(pose)
            distance = math.floor((front if key == 'front' else -front)*10 + 1e-6)/10
            if not 0 < distance <= 300:
                self.samples.pop(key, None)
                self.result.setText('当前前向位移 %+.1f mm。请核对前后方向和进站点，固件行程参数范围为 0～300 mm。' % front)
                return
            self.samples[key] = distance
        self.result.setText(('基准 X %.1f  Y %.1f  航向 %.1f°' % self.origin) +
                            '  ｜  前 %s mm  后 %s mm' % (self.samples.get('front','未采'), self.samples.get('back','未采')))
        self.refresh()


class ActionWorkspace(W.QWidget):
    def __init__(self, host):
        super().__init__()
        self.host, self.panel = host, host.setup_panel
        self.catalog = local_catalog()
        self.drafts, self.cards, self.baseline = {}, {}, None
        self.confirmed = {}
        self.last_actual_kind = 0
        self.last_plot = 0
        self.plot_points = 0
        layout = W.QVBoxLayout(self)
        from start_area_panel import StartAreaSelector
        self.area_selector=StartAreaSelector(host)
        layout.addWidget(self.area_selector)
        self.summary = W.QLabel('未连接：可以查看源码参数和每个Case说明；连接后显示实际值。')
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet('font-size:18px;font-weight:bold;color:#176276')
        layout.addWidget(self.summary)
        self.mechanism = W.QLabel('机构反馈：伸缩 -- mm ｜ 升降 -- mm ｜ 云台 --°\n舵机软件角：料盘 --° ｜ 夹爪 --°\n圆心：相机X向右 -- mm ｜ 相机Y向下 -- mm')
        self.mechanism.setWordWrap(True)
        self.mechanism.setStyleSheet('font-size:17px')
        layout.addWidget(self.mechanism)
        self.close_diagnosis = W.QLabel("闭爪核查：等待新数据")
        self.close_diagnosis.setWordWrap(True)
        self.close_diagnosis.setStyleSheet("color:#8a5300;font-size:15px")
        layout.addWidget(self.close_diagnosis)
        self.close_diagnosis.hide()
        self.visual = W.QLabel('眼在手上 · 站内四动作 G/P/B/S。抓回先 B7 对中，再 B0~B6 逐件取物。选中Case查看该步参数。')
        self.visual.setWordWrap(True)
        layout.addWidget(self.visual)
        # 眼在手上入口：站/轮次/命令 + 实时状态 + 收帧摘要（常驻，不随“展开设置”收起）
        self._build_eye_entry(layout)
        flow = W.QHBoxLayout()
        self.flow_start_button = self.button(flow, '启动本站（eye_cmd=1）', self.eye_start)
        self.flow_start_button.setToolTip('先写 eye_setup_ready/eye_task_valid(见勾选) + eye_station + eye_batch，再写 eye_cmd=1。运行中重复启动不重置。')
        self.button(flow, '停止（eye_cmd=2）', self.eye_stop)
        self.button(flow, '暂停（eye_cmd=4）', self.eye_pause)
        self.button(flow, '继续（eye_cmd=5）', self.eye_continue)
        self.button(flow, '复位（eye_cmd=3）', self.eye_reset)
        self.button(flow, '回读眼状态', self.read_eye_status)
        self.button(flow, '手动发0x43（只通知视觉）', lambda: self.send_visual_response(0x43))
        self.button(flow, '手动发0x39（到站通知）', lambda: self.send_visual_response(0x39))
        self.button(flow, '0x45启动视觉全流程', self.start_visual_flow)
        layout.addLayout(flow)
        self.flow_status = W.QLabel('眼状态：启动后由 eye_station/eye_batch 推进；当前未连接。')
        self.flow_status.setWordWrap(True)
        self.flow_status.setStyleSheet('color:#176276')
        layout.addWidget(self.flow_status)
        bar = W.QHBoxLayout()
        bar.addWidget(W.QLabel('本次要调：'))
        self.kind = W.QComboBox()
        for kind in (1, 2, 4, 3):
            self.kind.addItem(KINDS[kind], kind)
        bar.addWidget(self.kind)
        self.follow = W.QCheckBox('跟随正在运行的状态机')
        self.follow.setChecked(True)
        bar.addWidget(self.follow)
        self.skip_align = W.QCheckBox('本次只调机构，跳过逼近')
        self.skip_align.setToolTip('眼状态机不支持跳过逼近（不伪造视觉）；此选项保留但无效。')
        self.skip_align.setVisible(False)
        bar.addWidget(self.skip_align)
        self.freeze_start = W.QCheckBox('到所选Case先暂停')
        self.freeze_start.setToolTip('启动本站/所选动作时写入eye_hold_case：到所选Case执行前冻结；继续、停止或复位会清除暂停点。')
        bar.addWidget(self.freeze_start)
        self.button(bar, '启动所选动作（eye_cmd=1）', self.start_batch)
        self.button(bar, '停止（eye_cmd=2）', self.eye_stop)
        layout.addLayout(bar)
        quick = W.QHBoxLayout()
        self.batch_buttons = {}
        for value, name, code in [(1, '抓取', '站1'), (2, '放置', '站2'), (4, '抓回', '站3'), (3, '码垛', '站5')]:
            self.batch_buttons[value] = self.button(quick, name + '三件（' + code + '）',
                lambda checked=False, k=value: self.start_kind(k))
        self.reset_button = self.button(quick, '复位（eye_cmd=3）', self.eye_reset)
        self.points_button = self.button(quick, '清状态（eye_cmd=3）', self.eye_reset)
        layout.addLayout(quick)
        row = W.QHBoxLayout()
        self.button(row, '停止（eye_cmd=2）', self.eye_stop)
        self.button(row, '复位（eye_cmd=3）', self.eye_reset)
        self.button(row, '停止 H（保持位置）', self.panel.stop)
        self.button(row, '回读当前页参数', self.read_visible)
        self.button(row, '应用本页改动', self.apply_dirty)
        self.page_source_button = self.button(row, '本页改动写回源码', self.write_page_source)
        self.button(row, '保存已回读参数 JSON', self.save_parameters)
        self.button(row, '加载参数到输入框', self.load_parameters)
        layout.addLayout(row)
        save_row = W.QHBoxLayout()
        self.button(save_row, '将本窗口已确认改动写回源码（需重编烧录）', self.write_confirmed_source)
        save_row.addWidget(W.QLabel('本页可存待写值；全窗口只存已确认项。自动备份，重编烧录生效。'), 1)
        layout.addLayout(save_row)
        self.notice = W.QLabel('应用只改板上RAM；断电会恢复源码值。参数在对应Case下发时读取：改等待步里的参数不会重发已下发的目标。')
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet('color:#8a5300')
        layout.addWidget(self.notice)
        self.pages = W.QTabWidget()
        layout.addWidget(self.pages, 1)
        mechanics_page = W.QWidget()
        mechanics_layout = W.QVBoxLayout(mechanics_page)
        mechanics_layout.setContentsMargins(2, 2, 2, 2)
        self.case_splitter = W.QSplitter(QtCore.Qt.Horizontal)
        self.case_splitter.setChildrenCollapsible(False)
        self.case_splitter.setHandleWidth(8)
        mechanics_layout.addWidget(self.case_splitter)
        left_widget = W.QWidget()
        left = W.QVBoxLayout(left_widget)
        left.setContentsMargins(2, 2, 5, 2)
        left.addWidget(W.QLabel('选择Case查看右侧参数；中间竖条可拖动。'))
        self.steps = W.QTableWidget(0, 2)
        self.steps.setHorizontalHeaderLabels(['Case', '实际代码步骤 / 等待条件'])
        self.steps.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.steps.setSelectionBehavior(W.QAbstractItemView.SelectRows)
        self.steps.setWordWrap(True)
        self.steps.setTextElideMode(QtCore.Qt.ElideNone)
        self.steps.horizontalHeader().setStretchLastSection(True)
        self.steps.horizontalHeader().sectionResized.connect(lambda: self.steps.resizeRowsToContents())
        self.steps.setColumnWidth(0, 55)
        self.steps.setMinimumWidth(320)
        self.steps.setStyleSheet("QTableWidget{font-size:16px;} QHeaderView::section{font-size:15px;padding:6px;}")
        self.steps.verticalHeader().setMinimumSectionSize(52)
        self.case_splitter.splitterMoved.connect(lambda *args: QtCore.QTimer.singleShot(0, self.steps.resizeRowsToContents))
        left.addWidget(self.steps, 1)
        self.step_detail = W.QLabel('选择Case后在这里查看完整步骤说明。')
        self.step_detail.setWordWrap(True)
        self.step_detail.setMinimumHeight(70)
        self.step_detail.setStyleSheet("font-size:15px")
        self.step_detail.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        left.addWidget(self.step_detail)
        self.case_splitter.addWidget(left_widget)
        self.mechanics_area = self.area()
        from case_servo_panel import CaseServoPanel
        self.mechanics_tabs = W.QTabWidget()
        self.case_servos = CaseServoPanel(self)
        self.mechanics_tabs.addTab(self.case_servos, "所选Case相关参数（直接改）")
        self.mechanics_tabs.addTab(self.mechanics_area, "全部机构参数")
        self.mechanics_tabs.setMinimumWidth(650)
        self.case_splitter.addWidget(self.mechanics_tabs)
        self.case_splitter.setStretchFactor(0, 2)
        self.case_splitter.setStretchFactor(1, 3)
        self.case_splitter.setSizes([560, 900])
        self.pages.addTab(mechanics_page, '①机构步骤 / 回盘放料')
        self.travel = GrabTravel(self)
        self.approach_area = self.area()
        self.pages.addTab(self.approach_area, '②视觉PD / 目标')
        self.back_csv = BackApproachPage(self)
        self.pages.addTab(self.back_csv, '抓回 B7 / B1 / CSV')
        self.stack_csv = StackApproachPage(self)
        self.pages.addTab(self.stack_csv, '码垛PD / CSV')
        self.build_jog()
        self.chassis_pid = ChassisPidPage(self)
        self.pages.addTab(self.chassis_pid, '④底盘PID / CSV')
        from lateral_panel import LateralPanel
        self.lateral = LateralPanel(self)
        self.pages.addTab(self.lateral, '横移专项 / 高速CSV')
        self.motor_area = self.area()
        self.pages.addTab(self.motor_area, '⑤伸缩升降PID')
        records = self.area()
        records.setWidget(host.observe_panel)
        self.pages.addTab(records, '⑤视觉HEX / 卡步记录')
        self.plot = pg.PlotWidget(title='伸缩 / 升降：实际与目标（mm）')
        self.plot.addLegend()
        self.plot.showGrid(x=True, y=True, alpha=.25)
        self.plot.setLabel('left', '机构位置', units='mm')
        self.plot.setLabel('bottom', '时间', units='s')
        self.lines = {name: self.plot.plot(name=name, pen=pg.mkPen(color, width=2)) for name, color in
                      [('伸缩实际', '#1768b8'), ('伸缩目标', '#76b1e6'), ('升降实际', '#c44e34'), ('升降目标', '#e6ac71')]}
        self.history = {name: [] for name in self.lines}
        self.plot_times = []
        self.pages.addTab(self.plot, '⑥机构曲线')
        help_page = W.QTextBrowser()
        help_page.setHtml('''<h2>眼在手上 · 建议顺序</h2><ol>
        <li>先“应用任务码”：输入 15 字符任务码（如 452+321+254+312 = 批1色·批1环·批2色·批2环），
        会写 eye_colors/eye_rings(批1/批2)+eye_task_valid=1；若真实扫码走 0x81，固件会自行填好。</li>
        <li>入口选定“站/轮次”，勾选“已核对零位方向”，点“启动”即可自动写 eye_station/eye_batch/eye_cmd=1，无需逐项手填。</li>
        <li>抓取 G1高位两帧入窗就下降；G3下降继续低位跟随，实际高度和当前图低位XY到位立即闭爪。②视觉PD / 目标里选择行程组采点。</li>
        <li>后爪放置和暂存从P2回车盘取料。P3观察位到位后只采纳新图，首件用视觉校正航向，后两件保持。单测取启动航向，自动用路线角。P4先伸出再下降松爪。</li>
        <li>抓回单Case先测B7中环观察，再选地面环号测B0预定位和B2下降。开爪默认70°等600 ms。云台相对作业角左右达到20°前，先确认实测伸出≥20 mm。下降前按地面环检查，1、3号≥84.27 mm，2号≥20 mm。转角和转前伸出调8669、8675，侧环和中环最低伸出调8670、8674。</li>
        <li>正式抓回B7用底盘对中间物块，job0确认后发0x43，不计件。随后按任务码抓三件。B1用云台和伸缩对齐，B2下降，B4闭爪，B5/B6回盘存料再避碰。每件完成再发一次0x43。</li></ol>
        <h3>状态与视觉</h3><p>状态看 eye_active/eye_step/eye_substep/eye_wait/eye_error/eye_done/eye_missing；
        收帧看 eye_rx_count/bad/old、eye_obs_seq/job/flags/u/v、eye_disk_u/v（圆心X/Y），rx_count 2 秒不涨显示“停”。</p>
        <h3>全场定位</h3><p>loc_* 实时；field_reverse_x/y 与 field_axes_confirmed 决定车体X/Y翻转与方向确认；
        loc_request(1Action/2G431)、loc_zero_cmd(1停区1清零/2停区2对齐)、zone2_x/y/yaw。</p>
        <h3>Case暂停/复位</h3><p>“当前Case”在下一个调度周期冻结当前Case；“所选Case”把暂停点设到左侧选中的Case执行前，不重启流程。
        “继续/取消”清除Case暂停并恢复继续，不重置进度；“复位进度”复位本站并清暂停。启动时勾选“到所选Case先暂停”会把暂停点随启动写入。</p>
        <h3>点动与保存</h3><p>跑点后到③机构点动 / 测距离，点“退出跑点，切换机构点动”，等回读确认后再点动。
        应用并回读=写板上RAM；保存JSON=备份已回读参数；加载JSON仅填输入框；写回源码需重编烧录。</p>''')
        self.pages.addTab(help_page, '怎么调 / 参数保存')
        self.build_collapsed_tools(layout, flow, quick, save_row, bar, row)
        self.kind.setMinimumWidth(140)
        self.kind.setMaximumWidth(220)
        self.kind.currentIndexChanged.connect(self.rebuild)
        self.steps.itemSelectionChanged.connect(self.select_step)
        self.steps.cellClicked.connect(lambda *_: self.mechanics_tabs.setCurrentWidget(self.case_servos))
        self.eye_station_box.currentIndexChanged.connect(self.select_step)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(150)
        self.rebuild()

    def build_collapsed_tools(self, layout, flow, quick, save_row, bar, actions):
        """常用暂停/改参常驻，启动、视觉通知和文件操作收起，让Case与参数占主区域。"""
        self.tools_toggle = W.QToolButton()
        self.tools_toggle.setText('展开启动 / 视觉发送 / 保存 / 启停区设置')
        self.tools_toggle.setCheckable(True)
        self.tools_toggle.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon)
        self.tools_toggle.setArrowType(QtCore.Qt.RightArrow)
        self.tools_toggle.setMinimumHeight(30)
        self.tools_toggle.setStyleSheet('font-size:14px')
        self.tools_area = self.area()
        self.tools_area.setMaximumHeight(250)
        self.tools_area.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        body = W.QWidget()
        tools = W.QVBoxLayout(body)
        for widget in (self.area_selector, self.visual, self.flow_status, self.notice):
            layout.removeWidget(widget)
            tools.addWidget(widget)
        for source in (flow, quick):
            layout.removeItem(source)
            source.setParent(None)
            grid = W.QGridLayout()
            index = 0
            while source.count():
                item = source.takeAt(0)
                if item.widget():
                    grid.addWidget(item.widget(), index // 3, index % 3)
                    index += 1
            tools.addLayout(grid)
        options = W.QHBoxLayout()
        bar.removeWidget(self.skip_align)
        options.addWidget(self.skip_align)
        options.addStretch(1)
        tools.addLayout(options)
        files = W.QHBoxLayout()
        for index in reversed(range(actions.count())):
            item = actions.itemAt(index)
            button = item.widget()
            if isinstance(button, W.QPushButton) and any(word in button.text() for word in ('JSON', '加载参数')):
                actions.removeWidget(button)
                files.insertWidget(0, button)
        tools.addLayout(files)
        layout.removeItem(save_row)
        save_row.setParent(None)
        tools.addLayout(save_row)
        for label in body.findChildren(W.QLabel): label.setWordWrap(True)
        self.tools_area.setWidget(body)
        self.tools_area.hide()
        def toggle(expanded):
            self.tools_area.setVisible(expanded)
            self.tools_toggle.setText("收起设置（扩大Case / 参数区）" if expanded else "展开启动 / 视觉发送 / 保存 / 启停区设置")
            self.tools_toggle.setArrowType(QtCore.Qt.DownArrow if expanded else QtCore.Qt.RightArrow)
        self.tools_toggle.toggled.connect(toggle)
        layout.insertWidget(0, self.tools_toggle)
        layout.insertWidget(1, self.tools_area)

    @staticmethod
    def button(layout, text, callback):
        button = W.QPushButton(text)
        button.setMinimumHeight(31)
        button.clicked.connect(callback)
        layout.addWidget(button)
        return button

    @staticmethod
    def area():
        area = W.QScrollArea()
        area.setWidgetResizable(True)
        return area

    # ---------- 眼在手上入口 / 状态 / 收帧 ----------
    def _build_eye_entry(self, layout):
        row = W.QHBoxLayout()
        row.addWidget(W.QLabel('站'))
        self.eye_station_box = W.QComboBox()
        for n in range(1, 6):
            self.eye_station_box.addItem('站%d' % n, n)
        row.addWidget(self.eye_station_box)
        row.addWidget(W.QLabel('轮次'))
        self.eye_batch_box = W.QComboBox()
        for n in (1, 2):
            self.eye_batch_box.addItem('%d' % n, n)
        row.addWidget(self.eye_batch_box)
        self.button(row, '写站', lambda: self.eye_write([('eye_station', self.eye_station_box.currentData())]))
        self.button(row, '写轮次', lambda: self.eye_write([('eye_batch', self.eye_batch_box.currentData())]))
        self.button(row, '启动', self.eye_start)
        self.button(row, '停止', self.eye_stop)
        self.button(row, '复位', self.eye_reset)
        self.eye_setup_chk = W.QCheckBox('已核对零位方向(eye_setup_ready=1)')
        self.eye_setup_chk.setToolTip('勾选后启动会同时写 eye_setup_ready=1（现场已核对机械零位/方向/姿态）。')
        row.addWidget(self.eye_setup_chk)
        self.eye_task_chk = W.QCheckBox('任务码有效(eye_task_valid=1)')
        self.eye_task_chk.setToolTip('勾选后启动会同时写 eye_task_valid=1（颜色/环已手填或已扫码）。')
        row.addWidget(self.eye_task_chk)
        row.addStretch(1)
        if hasattr(layout, 'addLayout'):
            layout.addLayout(row)
        case_row = W.QHBoxLayout()
        case_row.addWidget(W.QLabel('Case暂停/复位：'))
        self.case_hold_current_button = self.button(case_row, '当前Case', self.hold_current)
        self.case_hold_current_button.setToolTip('请求在当前眼状态机Case执行前冻结；到点后底盘停车、机构保持，点“继续/取消”恢复。')
        self.case_hold_selected_button = self.button(case_row, '所选Case', self.hold_selected)
        self.case_hold_selected_button.setToolTip('请求到左侧所选Case执行前冻结；不重启流程，点“继续/取消”恢复。')
        self.case_continue_button = self.button(case_row, '继续/取消', self.eye_continue)
        self.case_continue_button.setToolTip('清除Case暂停并继续；也恢复eye_paused，不重置进度。')
        self.case_reset_button = self.button(case_row, '复位进度', self.reset_progress)
        self.case_reset_button.setToolTip('复位本站进度并清除Case暂停；不启动。')
        case_row.addStretch(1)
        layout.addLayout(case_row)
        # 任务码：15字符 "CCC+RRR+CCC+RRR"（批1颜色+批1环+批2颜色+批2环）。
        code_row = W.QHBoxLayout()
        code_row.addWidget(W.QLabel('任务码'))
        self.eye_code_edit = W.QLineEdit()
        self.eye_code_edit.setPlaceholderText('如 452+321+254+312（批1色·批1环·批2色·批2环）')
        self.eye_code_edit.setMinimumWidth(260)
        code_row.addWidget(self.eye_code_edit)
        self.button(code_row, '应用任务码', self.apply_task_code)
        code_row.addWidget(W.QLabel('优先走 0x81 扫码路径；调试口无 0x81 注入时等效写 eye_colors/eye_rings/eye_task_valid=1。'))
        code_row.addStretch(1)
        layout.addLayout(code_row)
        self.eye_status = W.QLabel('眼状态：未连接')
        self.eye_status.setWordWrap(True)
        self.eye_status.setStyleSheet('font-size:15px;font-weight:bold;color:#167')
        layout.addWidget(self.eye_status)
        self.eye_vision = W.QLabel('视觉收帧：--')
        self.eye_vision.setWordWrap(True)
        self.eye_vision.setStyleSheet('font-size:14px;color:#06c')
        layout.addWidget(self.eye_vision)
        self._eye_rx_last = None
        self._eye_rx_at = 0.0

    def eye_write(self, values, note=''):
        """写眼入口命令：只发 W 并等 OK W，不强行回读(eye_cmd 是瞬时命令，读回会被固件清零)。"""
        if not self.panel.begin_operation():
            return False
        try:
            self.panel.transact(self.panel.commands(values), self.panel.end_operation)
            self.host.log('眼入口(%s)：' % note + '、'.join('%s=%g' % (n, float(v)) for n, v in values))
            return True
        except ValueError as error:
            self.panel.fail(str(error))
            return False

    def supports_case_hold(self):
        if any(item['name'] == 'eye_hold_case' for item in self.host.table.values()):
            return True
        if not self.host.link:
            # 离线时按本工程源码预览；正式连接后只认板上参数表。
            try:
                return 'eye_hold_case' in local_catalog()
            except Exception:
                return False
        return False

    def selected_case_step(self):
        row = self.steps.currentRow() if hasattr(self, 'steps') else -1
        if row < 0:
            return None
        item = self.steps.item(row, 0)
        if item is None:
            return None
        try:
            return int(item.text())
        except ValueError:
            return None

    def selected_hold_payload(self):
        if not getattr(self, 'freeze_start', None) or not self.freeze_start.isChecked():
            return 0
        step = self.selected_case_step()
        return 0 if step is None else step + 1

    def eye_start(self):
        values = []
        if getattr(self, 'eye_setup_chk', None) is not None and self.eye_setup_chk.isChecked():
            values.append(('eye_setup_ready', 1))
        if getattr(self, 'eye_task_chk', None) is not None and self.eye_task_chk.isChecked():
            values.append(('eye_task_valid', 1))
        values += [('eye_station', self.eye_station_box.currentData()),
                   ('eye_batch', self.eye_batch_box.currentData())]
        if self.supports_case_hold():
            values.append(('eye_hold_case', self.selected_hold_payload()))
        elif getattr(self, 'freeze_start', None) and self.freeze_start.isChecked():
            self.host.log('当前固件没有eye_hold_case，Case启动暂停未写入；请重烧新固件')
        values.append(('eye_cmd', 1))
        self.eye_write(values, '启动')

    def eye_stop(self):
        self.eye_write([('eye_cmd', 2)], '停止')

    def eye_pause(self):
        self.eye_write([('eye_cmd', 4)], '暂停')

    def eye_continue(self):
        self.eye_write([('eye_cmd', 5)], '继续/清除Case暂停')

    def eye_reset(self):
        self.eye_write([('eye_cmd', 3)], '复位/清除Case暂停')

    def read_eye_status(self):
        if not self.panel.begin_operation():
            return
        wanted = ['eye_active', 'eye_paused', 'eye_hold_case', 'eye_step', 'eye_substep', 'eye_error', 'eye_wait', 'eye_done', 'eye_missing',
                  'eye_station', 'eye_batch', 'loc_valid', 'arm_feedback_ok',
                  'eye_rx_count', 'eye_rx_bad', 'eye_rx_old', 'eye_obs_seq', 'eye_obs_job', 'eye_obs_flags',
                  'eye_obs_u', 'eye_obs_v', 'eye_disk_u', 'eye_disk_v', 'eye_wire_count', 'eye_rx_reason',
                  'eye_wire_color', 'eye_wire_slot', 'eye_wire_ring', 'eye_wire_x', 'eye_wire_y',
                  'eye_wire_job', 'eye_wire_station', 'eye_target_type', 'eye_target_label']
        wanted += ['eye_block', 'eye_block_actual', 'eye_block_limit', 'eye_home_done', 'eye_front_valid',
                   'eye_circle_stop_v', 'eye_circle_stop_u', 'eye_circle_dead', 'eye_min_frames', 'eye_frame_ms',
                   'eye_front_x', 'eye_front_y', 'eye_front_yaw',
                   'base_body_right', 'base_body_front', 'base_body_turn', 'eye_ext_error', 'eye_lift_error']
        wanted += MECHANISM_LIVE + REAR_LIVE + BACK_LIVE
        present = {item['name'] for item in self.host.table.values()}
        names = [name for name in wanted if name in present]
        try:
            self.panel.transact(self.panel.queries(list(dict.fromkeys(names))), self.panel.end_operation)
        except ValueError as error:
            self.panel.fail(str(error))

    @staticmethod
    def _parse_task_code(text):
        """解析 15字符任务码 "CCC+RRR+CCC+RRR"；也接受 12 位纯数字。返回 (批1色,批1环,批2色,批2环)。"""
        raw = (text or '').strip().replace(' ', '')
        if len(raw) == 12 and raw.isdigit():
            raw = raw[0:3] + '+' + raw[3:6] + '+' + raw[6:9] + '+' + raw[9:12]
        if len(raw) != 15 or raw[3] != '+' or raw[7] != '+' or raw[11] != '+':
            raise ValueError('任务码应为15字符 CCC+RRR+CCC+RRR，例如 452+321+254+312')
        groups = raw.split('+')
        if len(groups) != 4 or any(len(g) != 3 or not g.isdigit() for g in groups):
            raise ValueError('任务码每组须为3位数字')
        colors1 = [int(c) for c in groups[0]]
        rings1 = [int(c) for c in groups[1]]
        colors2 = [int(c) for c in groups[2]]
        rings2 = [int(c) for c in groups[3]]
        if any(c < 1 or c > 6 for c in colors1 + colors2):
            raise ValueError('颜色须为1~6')
        if any(r < 1 or r > 3 for r in rings1 + rings2):
            raise ValueError('环号须为1~3')
        for batch, rings in ((1, rings1), (2, rings2)):
            if len(set(rings)) != 3:
                raise ValueError('批%d 三个环号必须互不相同' % batch)
        if len(set(colors1)) != 3 or len(set(colors2)) != 3 or set(colors1) != set(colors2):
            raise ValueError('每批三种颜色不能重复，两批必须是相同三种颜色；与视觉任务码规则一致')
        return colors1, rings1, colors2, rings2

    def apply_task_code(self):
        """应用任务码：优先发 0x81 二维码帧；无注入路径时等效写 eye_colors/eye_rings/eye_task_valid=1。"""
        text = self.eye_code_edit.text().strip() if hasattr(self, 'eye_code_edit') else ''
        try:
            colors1, rings1, colors2, rings2 = self._parse_task_code(text)
        except ValueError as error:
            self.host.log(str(error))
            return
        values = []
        for i in range(3):
            values.append(('eye_colors_1_%d' % (i + 1), colors1[i]))
            values.append(('eye_rings_1_%d' % (i + 1), rings1[i]))
            values.append(('eye_colors_2_%d' % (i + 1), colors2[i]))
            values.append(('eye_rings_2_%d' % (i + 1), rings2[i]))
        values.append(('eye_task_valid', 1))
        # 调试口无法把 0x81 帧转发到视觉 USART6（固件只收不注入）；直接按扫码结果写参数，等价 EyeStation_OnQr。
        self.eye_write(values, '任务码')
        self.host.log('任务码 %s 已写入 eye_colors/eye_rings(批1/批2)+eye_task_valid=1（0x81 扫码路径结果等效）。' % text)

    def _update_eye_status(self, d, now):
        """实时状态 + 视觉收帧摘要；eye_rx_count 2 秒不涨显示“停”，否则“在收”。"""
        if not hasattr(self, 'eye_status'):
            return
        def num(name, dec=0):
            if name not in d:
                return '--'
            return ('%.*f' % (dec, d[name])) if dec else ('%d' % int(round(d[name])))
        self.eye_status.setText(
            '眼状态：active %s  step %s  substep %s  wait %s  done %s  missing %s  error %s'
            '  ｜  站 %s 轮 %s  ｜  loc_valid %s  arm_feedback_ok %s' % (
                num('eye_active'), num('eye_step'), num('eye_substep'), num('eye_wait'),
                num('eye_done'), num('eye_missing'), num('eye_error'),
                num('eye_station'), num('eye_batch'), num('loc_valid'), num('arm_feedback_ok')))
        grab_wait = {100:'回初始位：抬高、收回0、转作业角', 101:'到观察伸出/高度',
                     102:'等有效新圆心：type6/label0', 103:'圆心XY或航向尚未对准',
                     104:'等底盘回到记录位置', 105:'等本件有效新物块：type1/对应槽',
                     106:'高位确认相对稳定', 107:'下降继续低位跟随，高度和XY到位立即闭爪',
                     108:'等实际伸缩到当前目标', 109:'闭爪保持等待',
                     110:'底盘原位停车，机构回车盘放料', 111:'抓稳后抬高', 112:'高位跟随物块，等XY进窗'}
        hold = int(d.get('eye_hold_case', 0))
        if hold:
            if int(d.get('eye_active', 0)) and int(d.get('eye_step', 0)) == hold - 1:
                self.eye_status.setText(self.eye_status.text() + '\nCase暂停：已冻结在 Case%d，点“继续/取消”恢复。' % (hold - 1))
            else:
                self.eye_status.setText(self.eye_status.text() + '\nCase暂停：计划在 Case%d 执行前冻结。' % (hold - 1))
        if int(d.get('eye_station', 0)) == 1 and int(d.get('eye_active', 0)) and int(d.get('eye_step', 0)) < 250:
            self.eye_status.setText(self.eye_status.text() + '\n抓取正在等：' + grab_wait.get(int(d.get('eye_wait', 0)), '本步执行/切换'))
        if int(d.get('eye_station', 0)) in (2,4):
            area = 'eye_temp_' if int(d['eye_station']) == 4 else 'eye_place_'
            self.eye_status.setText(self.eye_status.text() + '\nP3 伸出 %s mm，观察高度 %s mm，到位后等新图。目标 XY=(%s, %s)，半径 %s mm，%s 张确认。首件视觉纠航，后两件保持。P4 伸到 %s mm，再下降到 %s mm。' % (
                num(area+'observe_ext',2),num(area+'observe_lift',2),num(area+'target_v',2),num(area+'target_u',2),
                num('eye_align_dead',2),num('eye_stack_min_frames'),num('eye_place_fixed_ext',2),num(area+'contact_lift',2)))
        if int(d.get('eye_station', 0)) == 3:
            step = int(d.get('eye_step', -1))
            if step in (7, 0, 1):
                phase = ('B7 底盘对中2号物块，伸%s mm，最多走%s mm' % (
                    num('eye_back_observe_ext',2),num('eye_back_center_limit_mm',1)) if step == 7 else
                    'B0 地面%s号环预定位，开爪%s°等%s ms' % (num('eye_ring'),num('eye_back_open_deg',1),num('eye_back_open_ms')) if step == 0 else
                    'B1 地面%s号环，X调云台，Y调伸缩，底盘不补' % num('eye_ring'))
                self.eye_status.setText(self.eye_status.text() + '\n%s。观察高度%s mm，目标 XY=(%s, %s)，窗口±(%s, %s) mm，%s 张确认。' % (
                    phase, num('eye_back_approach_lift',2), num('eye_back_target_v',2), num('eye_back_target_u',2),
                    num('eye_back_window_v',2),num('eye_back_window_u',2),num('eye_back_min_frames')))
            if step in (7, 0, 1, 2, 3, 4, 5, 6):
                status = '\n实测伸出%s mm。' % num('arm_ext_now',2)
                if step not in (3,4):
                    status += '转到相对作业角±%s°或更远前，需伸出≥%s mm。' % (
                        num('eye_back_side_deg',2), num('eye_back_turn_min_ext_mm',2))
                if step not in (5,6):
                    status += '下降最低伸出，地面1、3号环%s mm，2号环%s mm。' % (
                        num('eye_back_min_ext_mm',2), num('eye_back_center_min_ext_mm',2))
                if 'eye_back_side_deg' in d and not 0 < d['eye_back_side_deg'] <= 20:
                    status += ' 请检查8669，转角门槛应大于0且不超过20°。'
                self.eye_status.setText(self.eye_status.text() + status)
        if (d.get('eye_error') == 20 or int(d.get('eye_step', 0)) == 251
                or int(d.get('eye_station', 0)) in (1,2,3,4)
                or (int(d.get('eye_station', 0)) == 5 and int(d.get('eye_step', 0)) in (0, 250))):
            self.eye_status.setText(self.eye_status.text() + '\n【当前条件】' + grab_condition_text(d))
        if int(d.get('eye_error', 0)) == 31:
            frames = '' if d.get('eye_station') == 3 else '，连续帧数=' + num('eye_min_frames')
            self.eye_status.setText(self.eye_status.text() + '\n启动条件未齐，机械确认=%s，任务有效=%s%s。还需有效站号1～5、轮次1～2。' % (num('eye_setup_ready'), num('eye_task_valid'), frames))
        rx = d.get('eye_wire_count', d.get('eye_rx_count'))
        state = '--'
        if rx is not None:
            if self._eye_rx_last is None or rx != self._eye_rx_last:
                self._eye_rx_last = rx
                self._eye_rx_at = now
            state = '在收' if (now - self._eye_rx_at) <= 2.0 else '停'
        reasons = {0: '已采用', 1: '未启动，仅记录', 2: '字段/范围错误', 3: '还没任务码',
                   4: 'job不符', 5: '站号不符', 6: 'type不符', 7: '槽号/环号不符',
                   8: '重复或旧帧', 9: '任务码映射失败', 10: '放置未进入观察窗口，仅记录',
                   11: '抓回未到观察位，仅记录'}
        reason = reasons.get(int(d.get('eye_rx_reason', -1)), '等待回读')
        self.eye_vision.setText(
            '35原始收帧：%s / %s帧；任务缓存%s帧（不代表目标可见）；%s\n'
            '线上站%s / job%s；任务码查出颜色%s → 车盘槽%s → 地面环%s；'
            '相机X向右=%s，Y向下=%s mm；MCU当前等type%s / label%s' % (
                state, num('eye_wire_count'), num('eye_rx_count'), reason,
                num('eye_wire_station'), num('eye_wire_job'), num('eye_wire_color'),
                num('eye_wire_slot'), num('eye_wire_ring'), num('eye_wire_x', 2), num('eye_wire_y', 2),
                num('eye_target_type'), num('eye_target_label')))
        def flag_text(name):
            if name not in d: return '--'
            flags = int(d[name])
            edge = '贴边，P3可纠偏并确认下降' if d.get('eye_station') in (2,4) else '贴边，抓回不采用' if d.get('eye_station') == 3 else '画面贴边'
            return '%d（%s）' % (flags, '不可见' if not flags & 1 else '同色多目标' if flags & 4 else edge if flags & 2 else '标记可见，仍需新帧与任务匹配')
        self.eye_vision.setText(self.eye_vision.text() + '\n圆心原帧标志=%s；本件物块缓存标志=%s。' % (flag_text('eye_disk_flags'), flag_text('eye_obs_flags')))


    def selected_kind(self):
        return self.kind.currentData()

    def remember_drafts(self):
        for name, cards in self.cards.items():
            for card in cards:
                if card.dirty:
                    self.drafts[name] = card.ed.text()

    def fill_groups(self, area, groups, show_all=False):
        old = area.widget()
        if old:
            for name, cards in list(self.cards.items()):
                removed = [card for card in cards if old.isAncestorOf(card)]
                for card in removed:
                    registered = self.host.tab.get(card.item["id"], [])
                    if card in registered: registered.remove(card)
                self.cards[name] = [card for card in cards if card not in removed]
                if not self.cards[name]: del self.cards[name]
        page = W.QWidget()
        outer = W.QVBoxLayout(page)
        online_items = {item['name']: item for item in self.host.table.values()}
        if not groups:
            outer.addStretch(1)
            old = area.takeWidget()
            area.setWidget(page)
            if old:
                old.deleteLater()
            return

        def drop_box(box):
            if box is None:
                return
            for name, cards in list(self.cards.items()):
                removed = [card for card in cards if box.isAncestorOf(card)]
                for card in removed:
                    registered = self.host.tab.get(card.item["id"], [])
                    if card in registered: registered.remove(card)
                cards = [card for card in cards if card not in removed]
                if cards:
                    self.cards[name] = cards
                else:
                    self.cards.pop(name, None)

        combo = None
        if not show_all:
            combo = W.QComboBox()
            for heading, _names in groups:
                combo.addItem(heading)
            outer.addWidget(combo)
        is_grab = area is self.approach_area and self.selected_kind() == 1
        if is_grab:
            outer.addWidget(self.travel)
            self.travel.show()
        elif area is self.approach_area:
            self.travel.setParent(self)
            self.travel.hide()
        holder = W.QWidget()
        holder_layout = W.QVBoxLayout(holder)
        outer.addWidget(holder)
        outer.addStretch(1)
        state = {}

        def show_group(index):
            if is_grab:
                self.travel.setVisible('eye_grab_forward_max' in groups[index][1])
            if not show_all:
                box = state.pop('box', None)
                if box is not None:
                    drop_box(box)
                    holder_layout.removeWidget(box)
                    box.deleteLater()
            heading, names = groups[index]
            box = W.QGroupBox(heading if show_all else '')
            if show_all:
                box.setStyleSheet('QGroupBox{font-size:15px;font-weight:bold;margin-top:10px;padding-top:12px;}')
            grid = W.QGridLayout(box)
            for item_index, name in enumerate(names):
                item = online_items.get(name) or self.catalog.get(name)
                if item is None:
                    continue
                online = name in online_items and self.host.parameters_loaded
                card = ParameterCard(item, self, online)
                self.cards.setdefault(name, []).append(card)
                if online:
                    self.host.tab.setdefault(item['id'], []).append(card)
                    if name in self.host.mission_values:
                        card.set_value(self.host.mission_values[name])
                        card.last_value_time = self.host.value_times.get(name)
                span = 2 if item_index == len(names)-1 and item_index % 2 == 0 else 1
                grid.addWidget(card, item_index // 2, item_index % 2, 1, span)
                card.ed.textEdited.connect(lambda text, n=name, c=card: self.parameter_edited(n, text, c))
                if self.host.parameters_loaded and not online:
                    card.actual.setText('板端缺少本参数：需烧录本次固件')
            grid.setColumnStretch(0, 1)
            grid.setColumnStretch(1, 1)
            holder_layout.addWidget(box)
            state['box'] = box

        if show_all:
            for index in range(len(groups)):
                show_group(index)
        else:
            combo.currentIndexChanged.connect(show_group)
            show_group(0)
        old = area.takeWidget()
        area.setWidget(page)
        if old:
            old.deleteLater()

    def parameter_edited(self, name, text, source):
        self.drafts[name] = text
        for card in self.cards.get(name, []):
            if card is not source:
                card.ed.setText(text)
                card.dirty = True

    def rebuild(self):
        self.remember_drafts()
        self.host.tab.clear()
        self.cards = {}
        kind = self.selected_kind()
        self.steps.blockSignals(True)
        comments = case_comments(kind)
        self.steps.setRowCount(len(comments))
        for row, (step, text) in enumerate(comments):
            self.steps.setItem(row, 0, W.QTableWidgetItem(str(step)))
            description_item = W.QTableWidgetItem(text)
            description_item.setToolTip(text)
            self.steps.setItem(row, 1, description_item)
        self.steps.resizeRowsToContents()
        self.steps.blockSignals(False)
        self.fill_groups(self.mechanics_area, MECHANICS[kind] + COMMON)
        self.fill_groups(self.approach_area, APPROACH[kind])
        self.fill_groups(self.motor_area, MOTOR_GROUPS)
        self.measure_field.clear()
        for name, axis, mode in MEASURE_FIELDS[kind]:
            title = description(name)[0]
            self.measure_field.addItem(title + ' · ' + name, (name, axis, mode))
        self.gim_field.clear()
        fam = KIND_FAMILY[kind]
        self.gim_field.addItem('选择三环偏移（实测绝对角减作业角）', None)
        for family in {2: ('place','temp'), 3: ('stack',), 4: ('back',)}.get(kind, ()):
            for i in range(1,4):
                name = f'eye_{family}_ring_yaw_{i}'
                self.gim_field.addItem(description(name)[0], name)
        defaults = {1: 1, 2: 0, 3: 2, 4: 7}
        row = next((i for i, (step, _) in enumerate(comments) if step == defaults.get(kind)), 0)
        if comments:
            # 重拉表后即使还是同一行，也要把参数卡重新注册到新表。
            self.steps.blockSignals(True)
            self.steps.selectRow(row)
            self.steps.blockSignals(False)
            self.select_step()
        self.host._qpending = []

    def select_step(self):
        row = self.steps.currentRow()
        if row < 0:
            return
        self.steps.setToolTip('Case%s流程说明；选择这一行不会执行或暂停动作。%s' %
                              (self.steps.item(row, 0).text(), self.steps.item(row, 1).text()))
        self.step_detail.setText('所选Case%s（说明与参数；不代表单步执行）：\n%s' %
                                (self.steps.item(row, 0).text(), self.steps.item(row, 1).text()))
        step = int(self.steps.item(row, 0).text())
        self.case_servos.render(self.selected_kind(), step)
        self.mechanics_tabs.setCurrentWidget(self.case_servos)

    def scroll_to_parameter(self, name):
        if name not in self.cards:
            return
        page = self.mechanics_area.widget()
        cards = [card for card in self.cards[name] if page.isAncestorOf(card)]
        if not cards:
            return  # 所选Case子面板也有同名卡片，不能跨无关父控件mapTo。
        card = cards[0]
        y = card.mapTo(page, QtCore.QPoint(0, 0)).y()
        self.mechanics_area.verticalScrollBar().setValue(max(0, y - 35))

    def set_axis_dir(self, name, checked):
        """快捷轴反向：勾选写 -1，取消写 +1；只写 RAM。"""
        self.apply_values({name: '-1' if checked else '1'})

    def apply_values(self, values):
        items = {item['name']: item for item in self.host.table.values()}
        try:
            parsed = []
            for name, value in values.items():
                item = items.get(name)
                value = float(value)
                if item is None or not item['rw']:
                    raise ValueError('板端缺少可写参数：' + name)
                if not math.isfinite(value):
                    raise ValueError(name + '请输入有限数值')
                if (item['type'] in ('u8', 'u32') and value != int(value)) or (name.endswith('_dir') and value not in (-1, 1)):
                    raise ValueError(name + '需要填写有效整数方向或枚举值')
                if name in ('ext_k', 'lift_k') and abs(value) < 1e-6:
                    raise ValueError(name + '不能为0')
                parsed.append((name, value))
            if not parsed or not self.panel.begin_operation():
                return
            names = [name for name, _ in parsed]
            def confirmed():
                errors = [name for name, value in parsed if not math.isclose(self.panel.cache.get(name, math.nan), value, rel_tol=1e-5, abs_tol=1e-6)]
                if errors:
                    self.panel.fail('回读值不一致：' + '、'.join(errors))
                    return
                for name, value in parsed:
                    self.confirmed[name] = value
                    self.drafts.pop(name, None)
                    for card in self.cards.get(name, []):
                        card.dirty = False
                        card.set_value(value)
                self.panel.end_operation()
                self.host.log('已应用并回读：' + '、'.join(names) + '（RAM，断电恢复源码值）')
                self.notice.setText('已应用并回读：' + '、'.join(names) + '。已下发的机构目标不自动重发，下轮进入对应Case时使用新值。')
            self.panel.transact(self.panel.commands(parsed) + self.panel.queries(names), confirmed)
            return True
        except (ValueError, TypeError) as error:
            self.host.log(str(error))

    def read_visible(self):
        if not self.panel.begin_operation():
            return
        names = [self.host.table[i]['name'] for i in self.host.visible_parameters() if i in self.host.table]
        self.panel.transact(self.panel.queries(list(dict.fromkeys(names))), self.panel.end_operation)

    def apply_dirty(self):
        page = self.pages.currentWidget()
        dirty = {name: card.ed.text() for name, cards in self.cards.items() for card in cards
                 if page.isAncestorOf(card) and card.dirty}
        if dirty:
            self.apply_values(dirty)
        else:
            self.host.log('当前页没有改动项；修改后点本项“应用并回读”。')

    def start_batch(self):
        """启动所选动作对应 eye_station：1抓取 2放置 5码垛 3抓回（写 eye_station/eye_batch/eye_cmd=1）。"""
        kind = self.selected_kind()
        station = self.eye_station_box.currentData() if kind == 2 and self.eye_station_box.currentData() in (2, 4) else KIND_STATION.get(kind, 1)
        self.eye_station_box.setCurrentIndex(self.eye_station_box.findData(station))
        self.eye_start()

    def start_kind(self, kind):
        self.kind.setCurrentIndex(self.kind.findData(kind))
        self.start_batch()

    def reset_progress(self):
        self.eye_reset()

    def return_points(self):
        self.eye_reset()

    def start_visual_flow(self):
        self.eye_write([('test_send_resp', 4)], '启动全流程并发45')

    def send_visual_response(self, code):
        value = {0x39: 1, 0x43: 3}.get(code)
        if value is not None:
            self.eye_write([('test_send_resp', value)], '发0x%02X；不改变板端进度' % code)

    def hold_selected(self):
        if not self.supports_case_hold():
            self.host.log('当前固件没有eye_hold_case；请重烧新固件后再用Case暂停')
            return
        step = self.selected_case_step()
        if step is None:
            self.host.log('没有选中Case，无法设置Case暂停')
            return
        self.eye_write([('eye_hold_case', step + 1)], '到所选Case暂停')
        self.notice.setText('已设置到 Case%d 执行前冻结（不重启流程）；点“继续/取消”清除暂停并继续。' % step)

    def visual_flow_text(self):
        d, now = self.host.mission_values, time.monotonic()
        station = int(d.get('eye_station', 0)); batch = int(d.get('eye_batch', 0))
        active = int(d.get('eye_active', 0)); step = int(d.get('eye_step', 0)); sub = int(d.get('eye_substep', 0))
        wait = int(d.get('eye_wait', 0)); err = int(d.get('eye_error', 0))
        done = int(d.get('eye_done', 0)); miss = int(d.get('eye_missing', 0))
        fam = {1: '抓取', 2: '放置', 3: '抓回', 4: '平放', 5: '码垛'}.get(station, '未启动')
        fresh = now - self.host.value_times.get('eye_step', 0) <= 3
        if wait == 55:
            fam += '·旧版等待码55，请核对固件'
        elif wait == 54:
            fam += '·补伸超限，保持夹持，请核对补伸和伸缩行程'
        return ('%s眼状态｜站%d(%s) 轮%d｜Case %d 子步 %d｜完成 %d 缺 %d｜等待 %d 错误 %d｜%s' % (
            '' if fresh else '【状态待回传/过期】', station, fam, batch, step, sub,
            done, miss, wait, err, ('已停止，需复位' if step == 250 else '故障锁定，需复位' if step == 251 else '运行中') if active else '空闲'))

    def hold_current(self):
        if not self.supports_case_hold():
            self.host.log('当前固件没有eye_hold_case；请重烧新固件后再用Case暂停')
            return
        if not self.panel.begin_operation():
            return
        def checked():
            d = self.panel.cache
            if not int(d.get('eye_active', 0)) or int(d.get('eye_step', 0)) >= 250:
                self.panel.fail('当前没有正在执行的眼动作Case')
                return
            step = int(d.get('eye_step', 0))
            try:
                self.panel.transact(
                    self.panel.commands([('eye_hold_case', step + 1)]) + self.panel.queries(['eye_hold_case']),
                    self.panel.end_operation)
            except ValueError as error:
                self.panel.fail(str(error))
                return
            self.host.log('已请求在当前Case%d执行前冻结；点“继续/取消”清除暂停并继续' % step)
            self.notice.setText('已请求在当前 Case%d 执行前冻结；机构已下发的目标继续到位，点“继续/取消”恢复。' % step)
        try:
            self.panel.transact(self.panel.queries(['eye_active', 'eye_step']), checked)
        except ValueError as error:
            self.panel.fail(str(error))

    def guarded_command(self, command, *, idle_only=False):
        """新版先在板端结束其他任务，再发一次点动。"""
        if not self.panel.begin_operation():
            return
        if self.panel.takeover():
            def move():
                self.panel.end_operation()
                self.host.send(command)
            self.panel.transact(self.panel.takeover(),move)
            return

        def checked():
            d = self.panel.cache
            active = int(d.get('eye_active', 0))
            wait = int(d.get('eye_wait', 0))
            error = int(d.get('eye_error', 0))
            allowed = (not active) or bool(wait) or error > 0
            if not allowed:
                self.panel.fail('眼状态机运行中且未停在等待步；先在入口“停止(eye_cmd=2)”后再点动')
                return
            self.panel.end_operation()
            if self.host.send(command):
                self.host.log('已发送点动 ' + command + '。请核对位置变化。')

        try:
            self.panel.transact(self.panel.queries(SERVO_JOG_GUARD if idle_only else GUARD), checked)
        except ValueError as error:
            self.panel.fail(str(error))

    def exit_route_for_jog(self):
        """先结束逐点任务，再清路线停止锁。只切换控制权，不下发点动。"""
        panel = self.panel
        if not panel.begin_operation():
            return
        generation = self.jog_switch_generation = panel.generation
        self.jog_status.setText('正在核对板端状态，请等切换完成…')
        guards = ['eye_test_active', 'base_rel_active', 'cal_enabled', 'cal_state',
                  'eye_active', 'eye_step']
        checks = ['mis_reset', 'mis_phase', 'mis_stop', 'mis_nav_running', 'route_cmd',
                  'route_busy', 'route_estop', 'eye_cmd', 'eye_active', 'eye_test_active',
                  'act_kind', 'base_rel_active', 'cal_enabled', 'ring_shift_state']
        # 先核对完整参数表，避免旧固件只有部分指令可用。
        try:
            verify = panel.queries(checks)
            reset = ['CE 0'] + panel.commands([('mis_reset', 1)])
            reset_eye = panel.commands([('eye_cmd', 3)])
            release = panel.commands([('route_cmd', 5)])
            preflight = panel.queries(guards)
        except ValueError as error:
            panel.fail(str(error))
            return

        def wait_clear(names, done):
            # OK W 只表示写入成功，需等下位机调度执行并自动清零。
            deadline = time.monotonic() + 3
            def poll():
                if generation == panel.generation and panel.operation_busy:
                    panel.transact(panel.queries(names), checked)
            def checked():
                busy = [name for name in names if panel.cache[name] != 0]
                if not busy:
                    done()
                elif time.monotonic() >= deadline:
                    panel.fail('未完成复位：' + '、'.join(busy))
                else:
                    QtCore.QTimer.singleShot(40, poll)
            poll()

        def finish():
            busy = [f'{n}={panel.cache[n]:g}' for n in checks
                    if n != 'ring_shift_state' and panel.cache[n] != 0]
            if panel.cache['ring_shift_state'] in (1, 2):
                busy.append('环间粗移')
            if busy:
                panel.fail('仍被占用：' + '、'.join(busy))
                return
            self.jog_switch_generation = None
            panel.end_operation()
            message = '跑点已退出，可以点动。已清任务进度，保留定位原点和路线。'
            self.jog_status.setText(message)
            self.host.log(message)

        def clear_stop():
            panel.transact(release, lambda: wait_clear(['route_cmd', 'route_estop'],
                                                       lambda: panel.transact(verify, finish)))

        def after_reset():
            if panel.cache['eye_active']:
                panel.transact(reset_eye, lambda: wait_clear(['eye_cmd', 'eye_active'], clear_stop))
            else:
                clear_stop()

        def start():
            d = panel.cache
            if d['eye_test_active']:
                panel.fail('请先停止单Case测试')
            elif d['base_rel_active']:
                panel.fail('请先在相对移动页停止底盘单测')
            elif d['cal_enabled'] and d['cal_state'] == 1:
                panel.fail('请先停止机构采集动作')
            elif d['eye_active'] and d['eye_step'] < 250:
                panel.fail('四状态机正在作业，请先停止本站动作')
            else:
                self.jog_status.setText('正在退出跑点、清除停止锁并回读…')
                panel.transact(reset, lambda: wait_clear(['mis_reset', 'mis_phase'], after_reset))
        panel.transact(preflight, start)

    def build_jog(self):
        page = W.QWidget()
        layout = W.QVBoxLayout(page)
        self.jog_switch_generation = None
        self.exit_route_button = self.button(layout, '退出跑点，切换机构点动', self.exit_route_for_jog)
        self.exit_route_button.setMinimumHeight(40)
        self.jog_status = W.QLabel('新版直接点动即取消其他任务，保留原点。上方按钮供手动复位使用。')
        self.jog_status.setWordWrap(True)
        layout.addWidget(self.jog_status)
        note = W.QLabel('相对伸缩、升降从编码器位置计算。伸缩正向为伸出，升降正向为上升。\n'
                        '云台当前角来自RM2006编码器；料盘、夹爪显示软件角。')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.jog_fields = {}
        for axis, title, command in [('ext', '伸缩', 'JD'), ('lift', '升降', 'JK')]:
            box = W.QGroupBox(title + '相对点动（毫米）')
            row = W.QHBoxLayout(box)
            step = W.QDoubleSpinBox()
            unlimit_numeric_input(step)
            step.setDecimals(2)
            step.setValue(5)
            step.setSuffix(' mm')
            self.jog_fields[axis] = step
            row.addWidget(step)
            self.button(row, title + ' +（' + ('伸出' if axis == 'ext' else '上升') + '）',
                        lambda _, c=command, e=step: self.guarded_command('%s %.6f' % (c, e.value())))
            self.button(row, title + ' −（' + ('收回' if axis == 'ext' else '下降') + '）',
                        lambda _, c=command, e=step: self.guarded_command('%s %.6f' % (c, -e.value())))
            layout.addWidget(box)
        servo_box = W.QGroupBox('舵机点动')
        servo_grid = W.QGridLayout(servo_box)
        servo_grid.addWidget(W.QLabel('绝对角度'), 0, 1)
        servo_grid.addWidget(W.QLabel('相对步长'), 0, 3)
        for index, (title, code) in enumerate([('云台', 'G'), ('料盘', 'T'), ('夹爪', 'C')], 1):
            servo_grid.addWidget(W.QLabel(title), index, 0)
            value = W.QDoubleSpinBox()
            unlimit_numeric_input(value)
            value.setValue(30 if code == 'G' else 0)
            value.setSuffix(' °')
            if code == 'G':
                self.gim_angle = value
            servo_grid.addWidget(value, index, 1)
            absolute = W.QPushButton('转到填写角度')
            absolute.clicked.connect(lambda _, c=code, e=value: self.guarded_command('A%s %.6f' % (c, e.value())))
            servo_grid.addWidget(absolute, index, 2)

            step = W.QDoubleSpinBox()
            step.setObjectName('servo_step_' + code)
            step.setDecimals(2)
            unlimit_numeric_input(step)
            step.setValue(5)
            step.setSuffix(' °')
            servo_grid.addWidget(step, index, 3)
            for col, sign, direction in ((4, 1, 'plus'), (5, -1, 'minus')):
                relative = W.QPushButton('相对 +' if sign > 0 else '相对 −')
                relative.setObjectName('servo_jog_%s_%s' % (code, direction))
                relative.clicked.connect(lambda _, c=code, e=step, s=sign:
                    self.guarded_command('J%s %.6f' % (c, s * e.value()), idle_only=True))
                servo_grid.addWidget(relative, index, col)
        note = W.QLabel('相对点动从当前软件角计算。按 H 后请先点本页顶部“退出跑点，切换机构点动”。')
        note.setWordWrap(True)
        servo_grid.addWidget(note, 4, 0, 1, 6)
        layout.addWidget(servo_box)
        row = W.QHBoxLayout()
        self.button(row, '读取当前伸缩/升降/云台 → 单料盘姿态并写源码', self.record_tray)
        layout.addLayout(row)
        row = W.QHBoxLayout()
        self.gim_field = W.QComboBox()
        row.addWidget(self.gim_field, 1)
        self.button(row, '将试好的云台角填入参数（暂不写板）', self.copy_gimbal)
        layout.addLayout(row)
        row = W.QHBoxLayout()
        self.button(row, '记录现在位置为本步起点', self.record_baseline)
        self.measure_field = W.QComboBox()
        row.addWidget(self.measure_field, 1)
        self.button(row, '将测量填入参数（暂不写板）', self.copy_measurement)
        layout.addLayout(row)
        self.measurement = W.QLabel('尚未记录起点；记录后显示伸缩、升降实际位移差。')
        self.measurement.setWordWrap(True)
        self.measurement.setStyleSheet('font-size:18px;color:#176276')
        layout.addWidget(self.measurement)
        self.build_wheel_test(layout)
        layout.addStretch(1)
        area = self.area()
        area.setWidget(page)
        self.pages.addTab(area, '③机构点动 / 测距离')

    def build_wheel_test(self, layout):
        box = W.QGroupBox('四轮同时转（机构采集，CE1 占用底盘）')
        grid = W.QGridLayout(box)
        note = W.QLabel('勾选 CAN ID 后启动。ID1+ID4 / ID2+ID3 是常用对角轮；先架空或顶起，低速短时测试。\n'
                        '启动会自动发 CE 1 进入机构采集，停止发 CE 0 释放底盘。')
        note.setWordWrap(True)
        grid.addWidget(note, 0, 0, 1, 7)
        grid.addWidget(W.QLabel('转速 rpm'), 1, 0)
        self.wheel_speed = W.QDoubleSpinBox()
        unlimit_numeric_input(self.wheel_speed)
        self.wheel_speed.setRange(-500, 500)
        self.wheel_speed.setDecimals(0)
        self.wheel_speed.setValue(150)
        self.wheel_speed.setSuffix(' rpm')
        grid.addWidget(self.wheel_speed, 1, 1)
        grid.addWidget(W.QLabel('时间 ms'), 1, 2)
        self.wheel_duration = W.QSpinBox()
        self.wheel_duration.setRange(20, 2000)
        self.wheel_duration.setSingleStep(50)
        self.wheel_duration.setValue(800)
        self.wheel_duration.setSuffix(' ms')
        grid.addWidget(self.wheel_duration, 1, 3)
        self.wheel_checks = {}
        for index, wheel_id in enumerate((1, 2, 3, 4)):
            check = W.QCheckBox('ID%d' % wheel_id)
            check.setChecked(False)
            self.wheel_checks[wheel_id] = check
            grid.addWidget(check, 1, 4 + index)
        row = W.QHBoxLayout()
        self.button(row, 'ID1 + ID4', lambda: self.wheel_select((1, 4)))
        self.button(row, 'ID2 + ID3', lambda: self.wheel_select((2, 3)))
        self.button(row, '四轮', lambda: self.wheel_select((1, 2, 3, 4)))
        self.button(row, '启动', self.wheel_start)
        self.button(row, '停止 / CE0', self.wheel_stop)
        row.addStretch(1)
        grid.addLayout(row, 2, 0, 1, 8)
        layout.addWidget(box)

    def wheel_select(self, ids):
        for wheel_id, check in self.wheel_checks.items():
            check.setChecked(wheel_id in ids)

    def wheel_mask_for_ids(self, ids):
        values = self.host.mission_values
        by_id = {}
        for side, bit in (('lf', 0), ('rf', 1), ('rr', 2), ('lr', 3)):
            try:
                value = int(values.get('base_wheel_%s_id' % side))
            except (TypeError, ValueError):
                continue
            if value > 0:
                by_id[value] = bit
        # Current board convention if telemetry not present: node0..3 = ID3,4,1,2.
        fallback = {1: 2, 2: 3, 3: 0, 4: 1}
        mask = 0
        for wheel_id in ids:
            bit = by_id.get(wheel_id)
            if bit is None:
                bit = fallback.get(wheel_id)
            if bit is None:
                raise ValueError('没有找到 ID%d 的轮位映射' % wheel_id)
            mask |= 1 << bit
        return mask

    def wheel_start(self):
        ids = tuple(i for i, check in self.wheel_checks.items() if check.isChecked())
        if not ids:
            self.host.log('四轮测试：先勾选至少一个 ID')
            return
        try:
            mask = self.wheel_mask_for_ids(ids)
            rpm = int(self.wheel_speed.value())
            duration = int(self.wheel_duration.value())
        except ValueError as error:
            self.host.log(str(error))
            return
        if rpm == 0:
            self.host.log('四轮测试：转速不能为 0')
            return
        self.host.log('四轮测试 ID%s mask=0x%X rpm=%d ms=%d，先发 CE 1' %
                      ('+'.join(str(i) for i in ids), mask, rpm, duration))
        if self.host.send('CE 1') is False:
            self.host.log('CE 1 发送失败：串口/蓝牙未连接')
            return
        command = 'MW %d %d %d' % (mask, rpm, duration)
        QtCore.QTimer.singleShot(200, lambda: self._wheel_send(command))

    def _wheel_send(self, command):
        if self.host.send(command) is False:
            self.host.log('四轮测试启动失败：' + command)
        else:
            self.host.log('四轮测试 >> ' + command)

    def wheel_stop(self):
        if self.host.send('CE 0') is False:
            self.host.log('CE 0 发送失败：串口/蓝牙未连接')
        else:
            self.host.log('四轮测试 >> CE 0（停止并释放底盘）')

    def position(self, axis):
        """眼固件直接回传 arm_ext_now / arm_lift_now（mm），不再用转子度换算。"""
        d = self.host.mission_values
        key = {'ext': 'arm_ext_now', 'lift': 'arm_lift_now', 'yaw': 'arm_yaw_now'}.get(axis)
        if key is None:
            return None
        if not self.host.link or time.monotonic() - self.host.value_times.get(key, 0) > 3:
            return None
        return d.get(key)

    def record_baseline(self):
        positions = {axis: self.position(axis) for axis in ('ext', 'lift')}
        if None in positions.values():
            self.host.log('位置或标定值未回传/过期，不能记录起点')
            return
        self.baseline = positions
        self.host.log('已记录实际起点：伸缩%.3fmm，升降%.3fmm' % (positions['ext'], positions['lift']))

    def draft_value(self, name, value):
        self.drafts[name] = '%.6g' % value
        for card in self.cards.get(name, []):
            card.ed.setText(self.drafts[name])
            card.dirty = True
        self.notice.setText('已填入 %s = %.6g；尚未写板，请到参数页点“应用并回读”。' % (name, value))

    def copy_gimbal(self):
        name = self.gim_field.currentData()
        if not name:
            self.host.log('请先选择抓回、放置、暂存或码垛的环号。')
            return
        work = self.host.mission_values.get('arm_work_yaw')
        if work is None or time.monotonic() - self.host.value_times.get('arm_work_yaw', 0) > 3:
            self.host.log('请先回读arm_work_yaw；记录绝对角时需要减去作业角，不能直接填入偏移参数。')
            return
        self.draft_value(name, self.gim_angle.value() - work)

    def copy_measurement(self):
        name, axis, mode = self.measure_field.currentData()
        now = self.position(axis)
        if mode == 'work_gap':
            work = self.host.mission_values.get('arm_work_yaw')
            if now is None or work is None or time.monotonic() - self.host.value_times.get('arm_work_yaw',0) > 3:
                self.host.log('请先回读作业角与云台实测角，再记录转云台前的角差门槛。')
                return
            self.draft_value(name, abs(math.remainder(now - work, 360.0)))
            return
        if now is None or (mode != 'absolute' and self.baseline is None):
            self.host.log('请先连接并记录起点，再点动测量')
            return
        value = now if mode == 'absolute' else now - self.baseline[axis]
        if mode == 'down':
            value = -value
        self.draft_value(name, value)

    def record_tray(self):
        values = {axis: self.position(axis) for axis in ('yaw', 'ext', 'lift')}
        if not bool(self.host.mission_values.get('arm_feedback_ok', 0)):
            self.host.log('料盘记录失败：三轴反馈未就绪')
            return
        if None in values.values():
            self.host.log('料盘记录失败：arm_yaw_now / arm_ext_now / arm_lift_now 不新鲜')
            return
        for axis, value in values.items():
            self.draft_value('eye_tray_%s' % axis, value)
        try:
            path = ROOT / 'USER' / 'eye_params.c'
            data = path.read_bytes()
            line = ('volatile ArmPose eye_tray_pose = {%.6g, %.6g, %.6g};' % (
                values['yaw'], values['ext'], values['lift'])).encode('ascii')
            data2, count = re.subn(rb'volatile\s+ArmPose\s+eye_tray_pose[^;\r\n]*;', line, data, count=1)
            if count:
                path.write_bytes(data2)
                self.notice.setText('已写入源码 eye_tray_pose={%.3f, %.3f, %.3f}；请重编固件' % (
                    values['yaw'], values['ext'], values['lift']))
            else:
                self.notice.setText('已填入参数卡；源码未找到 eye_tray_pose，未写源码')
        except Exception as error:
            self.host.log('写源码失败: %s' % error)

    def save_parameters(self):
        names = {name for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]
                 for _, fields in groups for name in fields}
        values = {name: self.host.mission_values[name] for name in names if name in self.host.value_times and name in self.host.mission_values}
        if not values:
            self.host.log('还没有板端回读值；源码预览不当作实车参数保存')
            return
        path, _ = W.QFileDialog.getSaveFileName(self, '保存板端已回读参数', '四状态机参数.json', 'JSON (*.json)')
        if path:
            Path(path).write_text(json.dumps(dict(schema=1, parameters=values), ensure_ascii=False, indent=2), encoding='utf-8')
            self.host.log('已保存回读参数：' + path)

    def persist_source(self, values, title):
        from source_defaults import write_defaults
        try:
            saved, missing = write_defaults(ROOT, self.catalog, values)
        except (ValueError, OSError) as error:
            self.host.log('写源码失败：' + str(error))
            return
        self.host.code = self.host.load_code_vals()
        if saved:
            text = title + '已写回源码：' + '、'.join(saved) + '。已备份原文件；需重新编译烧录，不自动下发RAM。'
            self.host.log(text)
            self.notice.setText(text)
        if missing:
            self.host.log('源码初值无法唯一定位，未写入：' + '、'.join(missing))

    def write_page_source(self):
        """当前Case/参数子页，保存待写改动或本窗口已应用的对应参数。"""
        page = self.pages.currentWidget()
        if page and page.isAncestorOf(self.mechanics_tabs):
            page = self.mechanics_tabs.currentWidget()
        values = {}
        if page in (self.back_csv, self.stack_csv):
            params = STACK_CSV_PARAMS if page is self.stack_csv else BACK_CSV_PARAMS
            for row, (name, *_rest) in enumerate(params):
                text = page.table.item(row, 1).text().strip()
                if text:
                    try:
                        values[name] = float(text)
                    except ValueError:
                        self.host.log(name + '：请输入数字')
                        return
            self.persist_source(values, '码垛XY页' if page is self.stack_csv else '抓回XY页')
            return
        for name, cards in self.cards.items():
            current = [card for card in cards if page and page.isAncestorOf(card) and card.item['rw']]
            if not current:
                continue
            dirty = next((card for card in current if card.dirty), None)
            if dirty:
                try:
                    values[name] = float(dirty.ed.text())
                except ValueError:
                    self.host.log(name + '：请输入有限数值')
                    return
            elif name in self.confirmed:
                values[name] = self.confirmed[name]
        if not values:
            self.host.log('本页没有修改的可写参数。')
            return
        self.persist_source(values, '本页')

    def write_confirmed_source(self):
        """保留原有全窗口入口；同样支持结构体字段及数组初值。"""
        allowed = {name for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]
                   for _, fields in groups for name in fields}
        values = {name: value for name, value in self.confirmed.items() if name in allowed}
        if not values:
            self.host.log('本窗口还没有成功应用并回读的调参改动')
            return
        self.persist_source(values, '本窗口')

    def load_parameters(self):
        path, _ = W.QFileDialog.getOpenFileName(self, '加载到待写输入框', '', 'JSON (*.json)')
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
            if data.get('schema') != 1:
                raise ValueError('参数文件版本不符')
            allowed = {name for groups in list(MECHANICS.values()) + list(APPROACH.values()) + [COMMON, MOTOR_GROUPS]
                       for _, fields in groups for name in fields}
            for name, value in data['parameters'].items():
                if name in allowed and math.isfinite(float(value)):
                    self.draft_value(name, float(value))
            self.notice.setText('参数已填入待写框，尚未下发；切到相应页面核对，再应用本页改动。')
        except (ValueError, KeyError, TypeError, OSError) as error:
            self.host.log('参数未加载：' + str(error))

    def approach_difference_text(self):
        """显示所选动作的像点目标/接触点、当前 du/dv 误差与窗口（eye_debug_table.inc）。"""
        kind, d = self.selected_kind(), self.host.mission_values
        tx, ty = TARGETS[kind]
        fam = KIND_FAMILY[kind]
        def val(name, dec=3):
            return '--' if name not in self.host.value_times or name not in d else ('%.*f' % (dec, d[name]))
        if kind == 3:
            text = 'S0 空爪对当前底块，相机目标XY=(%s, %s) mm。单测保持启动航向，自动用本站路线角。合距≤%s mm且航向合格，连续%s帧才取料。' % (
                val('eye_stack_align_x'), val('eye_stack_align_y'), val('eye_stack_align_dead'), val('eye_stack_min_frames', 0))
            text += '\n平移P=%s×%s，D=%s×%s，窗外最低%s、合速上限%s mm/s，加速度上限%s mm/s²。' % (
                val('eye_stack_align_kp'), val('eye_stack_base_gain'), val('eye_stack_align_kd'), val('eye_stack_base_gain'),
                val('eye_stack_align_min_speed'), val('eye_stack_base_speed'), val('eye_stack_align_accel'))
            text += '\n取料后固定伸出%s mm，下降至%s mm。' % (val('eye_stack_view_ext'), val('eye_stack_contact_lift'))
        elif kind == 2:
            area = 'eye_temp_' if self.eye_station_box.currentData() == 4 else 'eye_place_'
            text = 'P3 目标 X向右=%s / Y向下=%s mm。观察伸出%s、高度%s mm。到位后按新图调底盘XY，半径%s mm，确认%s张。P4先伸至%s mm，再下降至%s mm。' % (
                val(area+'target_v'), val(area+'target_u'), val(area+'observe_ext'),val(area+'observe_lift'),
                val('eye_align_dead'),val('eye_stack_min_frames',0),val('eye_place_fixed_ext'),val(area+'contact_lift'))
            text += '\nP3横移起步%s mm/s，窗边减速。平移纠航占比%s（与B7共用），慢转补偿%s rad/s。' % (
                val('eye_place_lat_min',1), val('eye_place_yaw_share'), val('eye_place_yaw_min'))
            if 'eye_place_turn_first' in d:
                if d['eye_place_turn_first'] > 0:
                    text += '\n距目标≤24 mm且角差>%s°时先回正，再按新图补XY。' % val('eye_place_turn_first',2)
                else:
                    text += '\n近环提前回正已关闭，最终XY和航向仍须合格。'
        elif kind == 1:
            text = '抓取 G1高位目标 X/Y=%s/%s mm，窗口 ±%s/±%s mm。' % (
                val(ty,1), val(tx,1), val('eye_grab_window_v',1), val('eye_grab_window_u',1))
            text += '\nG3低位目标 X/Y=%s/%s mm，窗口 ±%s/±%s mm。下降中按实际高度过渡，闭爪不等yaw。' % (
                val('eye_grab_low_x',1), val('eye_grab_low_y',1), val('eye_grab_close_x',1), val('eye_grab_close_y',1))
        else:
            text = '%s：相机目标 X向右=%s / Y向下=%s mm' % (KINDS[kind], val(ty), val(tx))
        flags = int(d.get('eye_obs_flags', 0))
        usable = bool(flags & 1) and not bool(flags & {1:0,2:4}.get(kind,6))
        if kind == 1 and int(d.get('eye_station',0)) == 1:
            usable = usable and int(d.get('eye_step',0)) in (1,2,3) and int(d.get('eye_block',0)) not in (11,12,13,16,26,44)
        if kind in (2,4):
            usable = usable and d.get('eye_rx_reason') not in (10,11) and (
                int(d.get('eye_step',-1)) in ((7,1) if kind == 4 else (3,)))
        if kind in (2,3): text += '\n定位保持yaw=%s°，容差=%s°。' % (val('eye_work_yaw'),val('eye_stack_yaw_dead'))
        if kind == 2:
            text += '\n航向来源=%s（0单测启动角或自动路线角 / 1首件视觉 / 2记录定位），误差=%s°，首件视觉容差=%s°。' % (
                val('eye_place_yaw_mode',0),val('eye_place_yaw_error'),val('eye_align_yaw_dead'))
        if not d.get('eye_active') or int(d.get('eye_step', 0)) >= 250 or not usable:
            text += '\n当前没有有效逼近，以下为最后控制误差。'
        text += '\n控制误差 Y=%s / X=%s mm' % (val('eye_du'), val('eye_dv'))
        if kind == 4:
            text += '\nB7 伸%s mm，升降%s mm。底盘对中 P=%s，最多走%s mm。对中与回找纠航占比%s（与P3共用）。' % (
                val('eye_back_observe_ext'), val('eye_back_approach_lift'), val('eye_align_kp'),
                val('eye_back_center_limit_mm'), val('eye_place_yaw_share'))
            text += '\nB1 X修云台P=%s，Y修伸缩P=%s。B7/B1窗口±(%s, %s) mm，确认%s张。B2锁定后下降至%s mm。' % (
                val('eye_back_kp_u'),val('eye_back_kp_v'),val('eye_back_window_v'),val('eye_back_window_u'),
                val('eye_back_min_frames',0), val('eye_back_contact_lift'))
            text += '\n转至±%s°前伸出≥%s mm。1、3号环下降≥%s mm，2号环下降≥%s mm。开爪%s°等%s ms。' % (
                val('eye_back_side_deg',2), val('eye_back_turn_min_ext_mm',2), val('eye_back_min_ext_mm',2),
                val('eye_back_center_min_ext_mm',2), val('eye_back_open_deg',1), val('eye_back_open_ms',0))
        if kind == 1:
            text += '\n横移P=%s，伸缩P=%s，纠航占比=%s。' % (
                val('eye_grab_kp_v',2), val('eye_grab_kp_u',2), val('eye_grab_yaw_share',2))
            if 'eye_grab_yaw_ff' in d:
                text += '横移纠航前馈=%s，纠航开关=%s。' % (val('eye_grab_yaw_ff',2), val('eye_grab_yaw_enable',0))
            text += '\nG1最小伸出=%s mm，前后补偿=%s，前/后行程=%s/%s mm。打开后重启本站。' % (
                val('eye_grab_min_ext'), val('eye_grab_feed_enable',0), val('eye_grab_forward_max'), val('eye_grab_back_max'))
        if 'arm_ext_now' in self.host.value_times:
            text += '\n机构：伸缩相对原点 %s mm，升降相对原点 %s mm，云台 %s°' % (
                val('arm_ext_now', 2), val('arm_lift_now', 2), val('arm_yaw_now', 2))
        return text

    def mechanism_status_text(self, d, now):
        """每项独立标注刷新时间；显示板端反馈/软件角，不拿源码初值充当实测。"""
        def value(name):
            if name in ('eye_disk_u', 'eye_disk_v') and d.get('eye_disk_count') == 0:
                return '--〔尚未收到圆心帧〕'
            if name not in d or not math.isfinite(d[name]):
                return '--'
            text = '%.2f' % d[name]
            age = now - self.host.value_times.get(name, 0)
            if not self.host.link:
                return text + '〔断开〕'
            if age > 1.5:
                return text + '〔%.1fs前〕' % age
            return text
        return ('机构反馈：伸缩 %s mm ｜ 升降 %s mm ｜ 云台 %s°\n'
                '舵机软件角：料盘 %s° ｜ 夹爪 %s°\n'
                '圆心：相机X向右 %s mm ｜ 相机Y向下 %s mm') % (
                    value('arm_ext_now'), value('arm_lift_now'), value('arm_yaw_now'),
                    value('eye_tray_soft'), value('eye_claw_soft'),
                    value('eye_disk_u'), value('eye_disk_v'))

    def tick(self):
        d, now = self.host.mission_values, time.monotonic()
        if self.jog_switch_generation is not None and self.jog_switch_generation != self.panel.generation:
            self.jog_switch_generation = None
            self.jog_status.setText('切换未完成：' + (self.panel.transaction_error or '操作已取消'))
        if self.travel.isVisible():
            self.travel.refresh()
        self._update_eye_status(d, now)
        self.case_servos.case_test.tick(d, now)
        self.mechanism.setText(self.mechanism_status_text(d, now))
        fresh = bool(self.host.link) and now - self.host.value_times.get('eye_step', 0) <= 1.5
        self.close_diagnosis.hide()
        if self.host.link and self.host.parameters_loaded:
            self.flow_status.setText(self.visual_flow_text())
            station = int(d.get('eye_station', 0))
            kind = STATION_KIND.get(station, 0)
            if self.follow.isChecked() and kind in KINDS and kind and kind != self.last_actual_kind:
                self.kind.setCurrentIndex(self.kind.findData(kind))
            self.last_actual_kind = kind
            if kind == 2 and self.follow.isChecked() and self.case_servos.current:
                wanted_station = 4 if station == 4 else 2
                if self.case_servos.current[0] == 2 and self.case_servos.display_station != wanted_station:
                    self.case_servos.render(2, self.case_servos.current[1])
            def num(name, dec=2):
                return '--' if name not in d else ('%.*f' % (dec, d[name]))
            summary = ('%s 站%d 轮%d｜Case %s 子步 %s｜完成 %s 缺 %s｜等待 %s 错误 %s' % (
                KINDS.get(kind, '空闲'), station, int(d.get('eye_batch', 0)),
                num('eye_step', 0), num('eye_substep', 0), num('eye_done', 0), num('eye_missing', 0),
                num('eye_wait', 0), num('eye_error', 0)))
            self.summary.setText(('' if fresh else '【状态已过期】') + summary)
            self.visual.setText(self.approach_difference_text())
            actual_ext, actual_lift = self.position('ext'), self.position('lift')
            err_ext, err_lift = d.get('eye_ext_error'), d.get('eye_lift_error')
            def target(actual, error):
                if actual is not None and isinstance(error, (int, float)) and math.isfinite(error):
                    return actual + error
                return actual
            values = {'ext': (actual_ext, target(actual_ext, err_ext)),
                      'lift': (actual_lift, target(actual_lift, err_lift))}
            fmt = lambda value: '--' if value is None or not math.isfinite(value) else '%.2f' % value
            if self.baseline and actual_ext is not None and actual_lift is not None:
                self.measurement.setText('从记录起点到现在：伸缩 Δ%.3fmm，升降 Δ%.3fmm（下降为负）' %
                                         (actual_ext - self.baseline['ext'], actual_lift - self.baseline['lift']))
            if self.pages.currentWidget() is self.plot and now - self.last_plot >= .1 and fresh:
                self.last_plot = now
                self.plot_times = (self.plot_times + [now])[-500:]
                feeds = [values['ext'][0], values['ext'][1], values['lift'][0], values['lift'][1]]
                for name, value in zip(self.lines, feeds):
                    good = value if (value is not None and math.isfinite(value)) else math.nan
                    self.history[name] = (self.history[name] + [good])[-500:]
                    self.lines[name].setData([t - self.plot_times[0] for t in self.plot_times], self.history[name])
        elif not self.host.link:
            self.summary.setText('未连接：当前是源码参数预览；点应用或启动不会操作板子。')
            self.flow_status.setText('眼在手上：连接后在顶部选择站/轮次并“启动”，会自动写 eye_station/eye_batch/eye_cmd。')


def configure_action_window(host):
    """四状态机主面板复用完整跑点页；共用一条串口和同一套确认回读事务。"""
    from mission_panel import configure_mission_window
    host.task_only = True
    host.fixed_telemetry = True
    host.telemetry_names = LIVE
    host.fast_telemetry_names = FAST
    # BLE每帧12路。采行程时位置和航向必须来自同一帧，不能等慢通道轮询。
    host.action_ble_fast = MECHANISM_LIVE + ['loc_x','loc_y','loc_yaw','loc_valid',
                                             'loc_zeroed','loc_age_ms','eye_step']
    blocked = host.tabs.blockSignals(True)
    navigation = configure_mission_window(host)
    host.tabs.setTabText(host.tabs.indexOf(navigation), '跑点与全流程')
    mission_visible = host.visible_parameters
    workspace = ActionWorkspace(host)
    host.action_workspace = workspace
    scroll = W.QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
    scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
    scroll.setWidget(workspace)
    host.action_scroll = scroll
    avail = W.QApplication.primaryScreen().availableGeometry()
    if avail.width() > 0:
        host.resize(min(1280, max(900, avail.width() - 40)),
                    min(820, max(600, avail.height() - 80)))
    host.tabs.insertTab(0, scroll, '四状态机与机构调参')
    host.tabs.setCurrentWidget(scroll)
    host.cmb_curve_group.hide()
    original_fill = host.fill_params
    def fill():
        was_case_view = workspace.mechanics_tabs.currentWidget() is workspace.case_servos
        row = workspace.steps.currentRow()
        step = workspace.steps.item(row, 0).text() if row >= 0 else None
        choices = [(box, box.currentData()) for box in (workspace.measure_field, workspace.gim_field)]
        original_fill()
        workspace.rebuild()
        if step is not None:
            for row in range(workspace.steps.rowCount()):
                if workspace.steps.item(row, 0).text() == step:
                    workspace.steps.selectRow(row)
                    break
        for box, value in choices:
            index = box.findData(value)
            if index >= 0:
                box.setCurrentIndex(index)
        if not was_case_view:
            workspace.mechanics_tabs.setCurrentWidget(workspace.mechanics_area)
    host.fill_params = fill
    def visible_parameters():
        if host.tabs.currentWidget() not in (workspace, scroll):
            return mission_visible()
        visible = [ident for ident, cards in host.tab.items()
                   if any(card.isVisibleTo(workspace) for card in cards)]
        targets = set(TARGETS[workspace.selected_kind()]) | set(FLOW_FIELDS) | {'loc_x', 'loc_y', 'mis_loc_age_ms', 'dbg_err', 'ring_shift_id', 'ring_shift_state', 'ring_shift_reason', 'ring_shift_wait_cause', 'ring_shift_wait_ms'}
        if workspace.selected_kind() == 2:
            targets.update(REAR_LIVE)
        if workspace.selected_kind() == 4:
            targets.update(BACK_LIVE)
        if workspace.selected_kind() == 3:
            targets.update(['eye_work_yaw','eye_stack_align_x','eye_stack_align_y','eye_stack_contact_lift','eye_stack_view_ext',
                            'eye_stack_base_gain','eye_stack_base_speed','eye_stack_align_kp','eye_stack_align_kd','eye_stack_align_dead',
                            'eye_stack_align_accel','eye_stack_align_min_speed','eye_stack_yaw_dead','eye_stack_min_frames'])
        if workspace.pages.currentWidget() is workspace.back_csv:
            targets.update(BACK_CSV_FIELDS)
        if workspace.pages.currentWidget() is workspace.stack_csv:
            targets.update(STACK_CSV_FIELDS)
            targets.update(CAL_FIELDS)
        byname = {item['name']: ident for ident, item in host.table.items()}
        return list(set(visible) | {byname[name] for name in targets if name in byname})
    host.visible_parameters = visible_parameters

    # 按可见页面切换遥测；导航页与机构页各自保留高速字段，不增加无线通道上限。
    nav_fast = MECHANISM_LIVE + ['loc_x', 'loc_y', 'loc_yaw', 'mis_phase', 'mis_wait', 'mis_nav_point', 'mis_nav_running',
                'action_raw_x', 'action_raw_y', 'action_raw_yaw',
                'base_rel_target_x', 'base_rel_target_y', 'base_rel_target_yaw',
                'base_body_right', 'base_body_front', 'base_body_turn',
                'agv_w0_t', 'agv_w1_t', 'agv_w2_t', 'agv_w3_t']
    nav_live = nav_fast + ['action_raw_frames', 'action_offset_x', 'action_offset_y',
                'base_wheel_lf_id', 'base_wheel_rf_id', 'base_wheel_rr_id', 'base_wheel_lr_id', 'eye_disk_u', 'eye_disk_v', 'mis_station', 'act_kind', 'act_step', 'act_slot', 'act_wait',
                'mis_target_x', 'mis_target_y', 'mis_target_yaw', 'nav_command_x', 'nav_command_y', 'nav_command_yaw',
                'nav_fault', 'nav_stage', 'nav_conflict', 'nav_conflict_hit', 'field_fault', 'field_hit', 'field_limit',
                'field_guard_enabled', 'field_warn_only', 'mis_loc_age_ms', 'mis_skip_vision', 'mis_auto_nav',
                'mis_nav_speed', 'mis_nav_turn_speed', 'nav_yaw_P', 'nav_yaw_error', 'nav_turn_first', 'nav_start_area', *NAV_HEADING,
                'mis_rx_zone', 'mis_rx_code', 'mis_rx_slot', 'mis_rx_x', 'mis_rx_y', 'mis_rx_yaw', 'mis_vision_age_ms',
                'mis_tx39_count', 'act_tx43_count', 'mis_stop', 'mis_allowed', 'base_rel_state', 'base_rel_axes_version', 'base_rel_block', 'base_rel_active', 'cal_enabled', 'loc_valid', 'loc_zeroed', 'loc_age_ms', 'motor_can_bus', 'base_rx_1', 'base_rx_2', 'base_rx_3', 'base_rx_4', 'hold_case']
    host.navigation_fast_names = nav_fast
    host.navigation_live_names = nav_live
    host.action_navigation_profile = False
    def select_telemetry(index):
        if getattr(host, 'chassis_csv_active', False):
            return  # CSV期间维持八路轮速同帧，切页不能退回逐项Q缓存。
        action_page = host.tabs.currentWidget() in (workspace, scroll, host.observe_panel, host.vision_commands, host.screen_uart4_panel)
        use_navigation = not action_page
        if use_navigation == host.action_navigation_profile:
            return
        host.action_navigation_profile = use_navigation
        host.telemetry_names = nav_live if use_navigation else LIVE
        host.fast_telemetry_names = nav_fast if use_navigation else FAST
        if host.parameters_loaded:
            host.fill_params()  # 仅重配R/B和控件；不启动、不复位，也不新建串口。
    host.tabs.currentChanged.connect(select_telemetry)
    host.tabs.blockSignals(blocked)
    if host.parameters_loaded:
        host.fill_params()
    W.QApplication.instance().aboutToQuit.connect(navigation.close_trace)
    host.setWindowTitle('AGV · 四状态机调参 / 跑点与全流程')
    screen = host.screen() or W.QApplication.primaryScreen()
    bounds = screen.availableGeometry() if screen else None
    if bounds and bounds.width() >= 1100 and bounds.height() >= 700:
        host.resize(min(1550, bounds.width()-24), min(980, bounds.height()-40))
    else:
        host.resize(1550, 980)
    return workspace


def main():
    # 默认 CH343 / 460800，传入 --ble 可选蓝牙。
    app = W.QApplication(sys.argv)
    font_id = QtGui.QFontDatabase.addApplicationFont('C:/Windows/Fonts/msyh.ttc')
    families = QtGui.QFontDatabase.applicationFontFamilies(font_id)
    app.setFont(QtGui.QFont(families[0] if families else 'Microsoft YaHei', 10))
    pg.setConfigOptions(antialias=False)
    host = dbg_panel.Main()
    configure_action_window(host)
    host.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
