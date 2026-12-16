"""码垛 S0 XY 与 S2 机构逼近 CSV；独立于抓回 B1。"""
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from PyQt5 import QtCore, QtWidgets as W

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
    ('eye_stack_window_u', 'S2 Y允许误差', 'mm', 'S2伸缩进入窗口后不再修Y'),
    ('eye_stack_window_v', 'S2 X允许误差', 'mm', 'S2云台进入窗口后不再修X'),
    ('eye_stack_kp_u', 'S2 X修云台P', 'deg/mm', '码垛独立'),
    ('eye_stack_kp_v', 'S2 Y修伸缩P', 'mm/mm', '码垛独立'),
    ('eye_stack_kd_u', 'S2 云台D', '', '码垛独立'),
    ('eye_stack_kd_v', 'S2 伸缩D', '', '码垛独立'),
    ('eye_stack_accel_yaw', 'S2 云台加速度', 'deg/s²', '码垛独立'),
    ('eye_stack_accel_ext', 'S2 伸缩加速度', 'mm/s²', '码垛独立'),
    ('eye_stack_max_step_deg', 'S2云台每帧最大修正', 'deg', 'S2专用'),
    ('eye_stack_max_step_mm', 'S2伸缩每帧最大修正', 'mm', 'S2专用'),
    ('eye_stack_yaw_speed', 'S2云台目标变化速度', 'deg/s', '与抓回同逻辑，码垛独立'),
    ('eye_stack_ext_speed', 'S2伸缩目标变化速度', 'mm/s', '与抓回同逻辑，码垛独立'),
    ('eye_stack_smooth_ms', 'S2目标平滑时间', 'ms', '与抓回同逻辑，码垛独立'),
]
PID_NAMES = ['gimbal_%s_%s' % (loop, term) for loop in ('ang', 'spd')
             for term in ('P', 'I', 'D', 'Limit_Output')]
FIELDS = [
    'eye_active', 'eye_station', 'eye_step', 'eye_substep', 'eye_paused',
    'eye_error', 'eye_wait', 'eye_stable', 'eye_obs_seq', 'eye_obs_flags',
    'eye_rx_reason', 'eye_obs_u', 'eye_obs_v', 'eye_du', 'eye_dv',
    'arm_ext_now', 'arm_lift_now', 'arm_yaw_now', 'eye_ext_error', 'eye_lift_error',
    'loc_x', 'loc_y', 'loc_yaw', 'base_body_right', 'base_body_front', 'base_body_turn',
    'eye_stack_target_u', 'eye_stack_target_v',
    'eye_stack_goal_yaw', 'eye_stack_goal_ext', 'eye_stack_cmd_yaw', 'eye_stack_cmd_ext',
] + [p[0] for p in PARAMS] + PID_NAMES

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
                             [c for n in FIELDS for c in (n, n + '_age_ms')])
        self.started = time.monotonic()
        self.count = 0

    def sample(self, values, times):
        now = time.monotonic()
        row = [datetime.now().astimezone().isoformat(timespec='milliseconds'),
               round(now-self.started, 4)]
        for name in FIELDS:
            value, stamp = values.get(name), times.get(name)
            row += [value if value is not None else '',
                    round(max(0, now-stamp)*1000, 1) if stamp is not None else '']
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
        layout = W.QVBoxLayout(self)
        text = W.QLabel('当前码垛每件由底盘对准、记录位置后固定补伸。本页保留旧机构微调参数，当前流程不使用；请在②视觉PD/目标调S0，并用底盘CSV看轮速。\n'
                        '同组固定底盘和高度，记录观察点、点动伸出后、实际对准点。放置测空环，码垛测底块。只记录，不自动改动作。')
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
        self.calibration_status = W.QLabel('计算标定：尚未创建文件。')
        self.calibration_status.setWordWrap(True)
        layout.addWidget(self.calibration_status)
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.sample)
        W.QApplication.instance().aboutToQuit.connect(self.stop)

    def read(self):
        try:
            names = [p[0] for p in PARAMS] + ['eye_stack_target_u', 'eye_stack_target_v']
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
            folder = Path(__file__).resolve().parent/'logs'/'stack_approach'
            folder.mkdir(parents=True, exist_ok=True)
            path = folder/('stack_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
            self.recorder = StackCsv(path)
            self.status.setText('正在记录：%s' % path)
            self.host.log('码垛CSV：%s' % path)
            self.record_button.setText('停止码垛CSV')
            self.timer.start()
            self.read()
        except OSError as exc:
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
            except OSError as exc:
                self.host.log('码垛CSV写入失败：%s' % exc)
                self.record_button.setChecked(False)

    def stop(self):
        self.timer.stop()
        if self.recorder is not None:
            count = self.recorder.count
            self.recorder.close()
            self.recorder = None
            self.status.setText(self.status.text() + '\n已保存，共%d行。' % count)
        self.record_button.setText('开始码垛CSV')
        self.stop_calibration()
