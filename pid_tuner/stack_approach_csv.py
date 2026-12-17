"""码垛S0 XY、全程0度和固定放料CSV；独立于抓回。"""
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from PyQt5 import QtCore, QtWidgets as W
from chassis_csv import CORE as WHEEL_CORE

PARAMS = [
    ('eye_stack_align_x', 'S0 XY目标X', 'mm', '码垛S0独立目标，不再用放置 eye_align_x'),
    ('eye_stack_align_y', 'S0 XY目标Y', 'mm', '码垛S0独立目标，不再用放置 eye_align_y'),
    ('eye_stack_align_x_dir', 'S0 X反向', '', '+1/-1'),
    ('eye_stack_align_y_dir', 'S0 Y反向', '', '+1/-1'),
    ('eye_stack_align_dead', 'S0 XY窗口', 'mm', '码垛S0独立窗口'),
    ('eye_stack_base_gain', 'S0底盘XY修正力度', '', '码垛S0专用，不影响抓回/放置'),
    ('eye_stack_align_kp', 'S0底盘P', '1/s', '与XY修正倍率相乘'),
    ('eye_stack_align_kd', 'S0底盘D', '', '按新图间隔计算'),
    ('eye_stack_align_accel', 'S0加速度', 'mm/s²', '限制平移速度变化'),
    ('eye_stack_base_speed', 'S0底盘XY最大速度', 'mm/s', '码垛S0专用，XY入窗停车'),
    ('eye_stack_min_frames', 'XY/yaw确认新帧数', '', '当前2帧，XY 3mm且yaw≤0.5°'),
    ('eye_stack_align_min_speed', '窗外最低微移', 'mm/s', '当前12，入窗停'),
    ('eye_stack_align_filter_ms', 'D项平滑', 'ms', '当前60，仅滤D'),
    ('eye_stack_yaw_p', '全程0度 P', '', '只用全场定位'),
    ('eye_stack_yaw_d', '全程0度 D', '', 'yaw角速度阻尼'),
    ('eye_stack_yaw_max', '全程0度限速', 'rad/s', '不作为到位门槛'),
    ('eye_stack_yaw_dead', '0度停修死区', 'deg', '不挡取料'),
    ('eye_stack_view_ext', '固定绝对放料伸出', 'mm', '沿用现场值，不是相对补伸'),
    ('eye_stack_contact_lift', '固定放料下降高度', 'mm', '沿用现场值'),
]
PARAMS += [
    ('eye_stack_move_yaw_p', 'S0平移纠航P', '', '只用定位0度，参考3.5'),
    ('eye_stack_move_yaw_d', 'S0平移纠航D', '', '定位角速度阻尼0.18'),
    ('eye_stack_yaw_share', '转向占轮速余量', '', '默认0.5，避免抵消其余轮平移'),
    ('eye_stack_move_yaw_max', '平移纠航最大', 'rad/s', '默认0.4，受轮速余量限幅'),
    ('eye_stack_slew_mix', '高速纠航斜坡优先', '', '默认0.75，100以下不触发'),
    ('stack_sp_P', 'S0四轮速度环P', '', '默认6，实际生效'),
    ('stack_sp_I', 'S0四轮速度环I', '', '默认0.15'),
    ('stack_sp_D', 'S0四轮速度环D', '', '默认0.20'),
    ('eye_stack_kv1', '左前速度前馈Kv', '', '默认0'),
    ('eye_stack_ka1', '左前起步前馈Ka', '', '默认仅左前4，右前0'),
    ('eye_stack_kv2', '右前速度前馈Kv', '', '默认0'),
    ('eye_stack_ka2', '右前起步前馈Ka', '', '默认仅左前4，右前0'),
    ('eye_stack_kv3', '右后速度前馈Kv', '', '默认0'),
    ('eye_stack_ka3', '右后起步前馈Ka', '', '默认仅左前4，右前0'),
    ('eye_stack_kv4', '左后速度前馈Kv', '', '默认0'),
    ('eye_stack_ka4', '左后起步前馈Ka', '', '默认仅左前4，右前0'),
]
PID_NAMES = ['gimbal_%s_%s' % (loop, term) for loop in ('ang', 'spd')
             for term in ('P', 'I', 'D', 'Limit_Output')]
FIELDS = [
    'eye_active', 'eye_station', 'eye_step', 'eye_substep', 'eye_paused',
    'eye_error', 'eye_wait', 'eye_stable', 'eye_obs_seq', 'eye_obs_flags',
    'eye_rx_reason', 'eye_obs_u', 'eye_obs_v', 'eye_du', 'eye_dv',
    'arm_ext_now', 'arm_lift_now', 'arm_yaw_now', 'eye_ext_error', 'eye_lift_error',
    'loc_x', 'loc_y', 'loc_yaw', 'base_body_right', 'base_body_front', 'base_body_turn',
    'eye_stack_yaw_cap',
    'eye_stack_goal_yaw', 'eye_stack_goal_ext', 'eye_stack_cmd_yaw', 'eye_stack_cmd_ext',
] + [p[0] for p in PARAMS] + PID_NAMES

FIELDS = list(dict.fromkeys(FIELDS + ['eye_block','eye_block_actual','eye_block_limit','eye_rx_reason','eye_target_label','eye_slot','eye_ring','loc_x','loc_y','loc_yaw','loc_valid','loc_age_ms'] + ['agv_w%d_%s' % (i,part) for i in range(4) for part in ('t','a')]))

CURRENT_FIELDS = ['lat_out%d'%i for i in range(1,5)] + ['lat_can%d'%i for i in range(1,5)]
FIELDS = list(dict.fromkeys(FIELDS + CURRENT_FIELDS + ['base_rx_%d'%i for i in range(1,5)]))

CAL_FIELDS = [
    'eye_wire_x', 'eye_wire_y', 'eye_wire_type', 'eye_wire_flags', 'eye_wire_seq',
    'eye_wire_age_ms', 'eye_wire_station', 'eye_wire_ring', 'eye_wire_slot',
    'eye_rx_reason', 'eye_station', 'loc_x', 'loc_y', 'loc_yaw', 'eye_obs_u', 'eye_obs_v', 'eye_obs_flags',
    'arm_yaw_now', 'arm_ext_now', 'arm_lift_now', 'eye_stack_target_u',
    'eye_stack_target_v', 'eye_step', 'eye_substep', 'eye_obs_seq'
]


class StackCsv:
    def __init__(self, path):
        self.file = Path(path).open('w', encoding='utf-8-sig', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['pc_time', 'elapsed_s'] +
                             [c for n in FIELDS for c in (n, n + '_age_ms')] + ['sample_valid','core_age_ms','core_skew_ms','current_sample_valid'])
        self.started = time.monotonic()
        self.count = 0
        self.sample_valid = False
        self.core_age_ms = self.core_skew_ms = None

    def sample(self, values, times):
        now = time.monotonic()
        stamps = [times.get(n) for n in WHEEL_CORE]
        complete = all(n in values for n in WHEEL_CORE) and all(t is not None for t in stamps)
        self.core_skew_ms = (max(stamps)-min(stamps))*1000 if complete else None
        self.core_age_ms = max(0,now-min(stamps))*1000 if complete else None
        self.sample_valid = bool(complete and self.core_skew_ms < .001 and self.core_age_ms < 500)
        current_valid = bool(self.sample_valid and all(k in values and times.get(k) == stamps[0] for k in CURRENT_FIELDS))
        row = [datetime.now().astimezone().isoformat(timespec='milliseconds'),
               round(now-self.started, 4)]
        for name in FIELDS:
            value, stamp = values.get(name), times.get(name)
            row += [value if value is not None and (name not in WHEEL_CORE or self.sample_valid) and (name not in CURRENT_FIELDS or current_valid) else '',
                    round(max(0, now-stamp)*1000, 1) if stamp is not None else '']
        row += [int(self.sample_valid),self.core_age_ms,self.core_skew_ms,int(current_valid)]
        self.writer.writerow(row)
        self.count += 1
        if self.count % 20 == 0:
            self.file.flush()

    def close(self):
        self.file.close()


class StackCalibrationCsv:
    """保存码垛计算标定点，不改变正式码垛状态机。"""
    def __init__(self, path):
        self.file = Path(path).open('w', encoding='utf-8-sig', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['pc_time', 'group', 'phase', 'operator_note'] + CAL_FIELDS +
                             [n + '_pc_age_ms' for n in CAL_FIELDS])
        self.file.flush()

    def append(self, phase, note, values, times, group):
        now = time.monotonic()
        ages = [round(max(0, now-times[n])*1000, 1) if n in times else '' for n in CAL_FIELDS]
        self.writer.writerow([datetime.now().astimezone().isoformat(timespec='milliseconds'),
                              group, phase, note] + [values.get(n, '') for n in CAL_FIELDS] + ages)
        self.file.flush()

    def close(self):
        self.file.close()


class StackApproachPage(W.QWidget):
    def __init__(self, workspace):
        super().__init__()
        self.workspace, self.host = workspace, workspace.host
        self.recorder = None
        self.calibration = None
        self.calibration_path = None
        self.profile_owned = False
        layout = W.QVBoxLayout(self)
        text = W.QLabel('当前码垛按1→2→3逐件对准底块，再回盘取料、固定绝对伸出放料。全程仅用定位锁0度；XY入3mm窗且yaw≤0.5°后确认取料。\n'
                        '本页直接改当前使用的S0参数、0度保持参数并记录CSV；每列带电脑接收年龄，过期读数不能当同一时刻的数据。')
        text.setWordWrap(True)
        layout.addWidget(text)

        self.table = W.QTableWidget(len(PARAMS), 4)
        self.table.setHorizontalHeaderLabels(['参数用途', '输入值', '单位', '说明'])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setColumnWidth(0, 210)
        self.table.setColumnWidth(1, 145)
        self.table.setColumnWidth(2, 85)
        for i, (_, title, unit, detail) in enumerate(PARAMS):
            for j, value in enumerate((title, '', unit, detail)):
                item = W.QTableWidgetItem(value)
                if j != 1:
                    item.setFlags(item.flags() & ~QtCore.Qt.ItemIsEditable)
                self.table.setItem(i, j, item)
            self.table.setRowHeight(i, 38)
        layout.addWidget(self.table)

        bar = W.QHBoxLayout()
        for title, callback in [('读取码垛参数', self.read), ('写入码垛参数（RAM）', self.apply)]:
            b = W.QPushButton(title)
            b.clicked.connect(callback)
            bar.addWidget(b)
        self.record_button = W.QPushButton('开始码垛CSV')
        self.record_button.setCheckable(True)
        self.record_button.toggled.connect(self.toggle)
        bar.addWidget(self.record_button)
        self.calibration_group = W.QComboBox()
        self.calibration_group.addItems(['码垛底块1', '码垛底块2', '码垛底块3', '放置空环1', '放置空环2', '放置空环3', '抓取最远位'])
        bar.addWidget(self.calibration_group)
        self.calibration_phase = W.QComboBox()
        self.calibration_phase.addItems(['空爪观察', '点动伸出后', '点动云台后', '夹持到位', '移开上层复测', '回差复测'])
        bar.addWidget(self.calibration_phase)
        self.calibration_note = W.QLineEdit()
        self.calibration_note.setPlaceholderText('本点备注（可不填）')
        bar.addWidget(self.calibration_note)
        self.calibration_button = W.QPushButton('记录当前标定点')
        self.calibration_button.clicked.connect(self.record_calibration_point)
        bar.addWidget(self.calibration_button)
        self.calibration_stop = W.QPushButton('关闭标定文件')
        self.calibration_stop.clicked.connect(self.stop_calibration)
        bar.addWidget(self.calibration_stop)
        layout.addLayout(bar)
        self.status = W.QLabel('CSV未开始；写入只改 RAM。')
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.status)
        self.wheel_status = W.QLabel('开始CSV后显示同帧四轮目标/实际转速；不同Q缓存不比较。')
        self.wheel_status.setWordWrap(True)
        layout.addWidget(self.wheel_status)
        self.calibration_status = W.QLabel('计算标定：尚未创建文件。')
        self.calibration_status.setWordWrap(True)
        layout.addWidget(self.calibration_status)
        # 旧多点采集不属于当前固定放料流程，保留接口但不在此页显示。
        for widget in (self.calibration_group,self.calibration_phase,self.calibration_note,
                       self.calibration_button,self.calibration_stop,self.calibration_status):
            widget.hide()
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.sample)
        W.QApplication.instance().aboutToQuit.connect(self.stop)

    def read(self):
        try:
            names = [p[0] for p in PARAMS]
            present = {item['name'] for item in self.host.table.values()}
            names = [n for n in names if n in present]
            if not names:
                self.host.log('码垛参数未连接。')
                return
            def finished():
                self.workspace.panel.end_operation()
                for row, (name, *_rest) in enumerate(PARAMS):
                    value = self.host.mission_values.get(name)
                    self.table.item(row, 1).setText('' if value is None else '%.6g' % value)
            self.workspace.panel.transact(self.workspace.panel.queries(names), finished)
        except ValueError as exc:
            self.host.log(str(exc))

    def apply(self):
        try:
            values = {spec[0]: float(self.table.item(row, 1).text())
                      for row, spec in enumerate(PARAMS) if self.table.item(row, 1).text().strip()}
            if not all(math.isfinite(v) for v in values.values()):
                raise ValueError('参数不是有限数')
            if values:
                self.workspace.apply_values(values)
        except ValueError as exc:
            self.host.log('码垛参数未写入：%s' % exc)

    def toggle(self, checked):
        if not checked:
            self.stop()
            return
        try:
            self.workspace.chassis_pid.csv_profile(True,'stack')
            self.profile_owned = True
            folder = Path(__file__).resolve().parent/'logs'/'stack_approach'
            folder.mkdir(parents=True, exist_ok=True)
            path = folder/('stack_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
            self.recorder = StackCsv(path)
            self.status.setText('正在记录：%s' % path)
            self.host.log('码垛CSV：%s' % path)
            self.record_button.setText('停止码垛CSV')
            self.timer.start()
            self.read()
        except (OSError,ValueError) as exc:
            self.host.log('码垛CSV失败：%s' % exc)
            self.record_button.setChecked(False)

    def record_calibration_point(self):
        try:
            if self.calibration is None:
                folder = Path(__file__).resolve().parent / 'logs' / 'stack_calibration'
                folder.mkdir(parents=True, exist_ok=True)
                self.calibration_path = folder / ('stack_cal_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')
                self.calibration = StackCalibrationCsv(self.calibration_path)
                self.host.log('已创建码垛计算标定文件：%s' % self.calibration_path)
            phase = self.calibration_phase.currentText()
            note = self.calibration_note.text().strip()
            self.calibration.append(phase, note, self.host.mission_values, self.host.value_times,
                                    self.calibration_group.currentText())
            self.calibration_status.setText('计算标定已记录：%s\n最近阶段：%s；备注：%s' %
                                             (self.calibration_path, phase, note or '无'))
            self.host.log('码垛计算标定点已记录：%s' % phase)
        except OSError as exc:
            self.host.log('码垛计算标定写入失败：%s' % exc)

    def stop_calibration(self):
        if self.calibration is not None:
            self.calibration.close()
            self.host.log('码垛计算标定文件已关闭：%s' % self.calibration_path)
            self.calibration = None
            self.calibration_status.setText('计算标定文件已关闭：%s' % self.calibration_path)

    def sample(self):
        if self.recorder is not None:
            try:
                self.recorder.sample(self.host.mission_values, self.host.value_times)
                if self.recorder.sample_valid:
                    values=self.host.mission_values
                    self.wheel_status.setText('同帧四轮rpm：'+' ｜ '.join('%s %.0f/%.0f' % (title,values['agv_w%d_t'%i],values['agv_w%d_a'%i]) for i,title in enumerate(('左前','右前','右后','左后')))+'（目标/实际）')
                else:
                    self.wheel_status.setText('轮速不同帧或过期，正在等同帧数据；本行核心数值留空，不据此调PID。')
            except OSError as exc:
                self.host.log('码垛CSV写入失败：%s' % exc)
                self.record_button.setChecked(False)

    def stop(self):
        self.timer.stop()
        if self.profile_owned:
            self.profile_owned = False
            self.workspace.chassis_pid.csv_profile(False,'stack')
        if self.recorder is not None:
            count = self.recorder.count
            self.recorder.close()
            self.recorder = None
            self.status.setText(self.status.text() + '\n已保存，共%d行。' % count)
        self.record_button.setText('开始码垛CSV')
        self.stop_calibration()
