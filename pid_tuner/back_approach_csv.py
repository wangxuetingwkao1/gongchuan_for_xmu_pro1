"""抓回B7底盘对中、B1机构精调和CSV。不发送运动命令。"""
from action_tuning_data import BACK_CENTER, BACK_RING, BACK_SIDE, BACK_TARGET, BACK_CLAW, CENTER_PD
import csv
import math
import time
from datetime import datetime
from pathlib import Path
from PyQt5 import QtCore, QtWidgets as W

PARAMS = [
    ('eye_back_yaw_speed', '云台微调速度', 'deg/s', '先减小它，防止云台转太快；仅影响抓回B1'),
    ('eye_back_ext_speed', '伸缩微调速度', 'mm/s', '先减小它，观察伸缩是否平顺'),
    ('eye_back_smooth_ms', '目标平滑时间', 'ms', '越大越柔和；0仍保留速度限制'),
    ('eye_back_kp_u', 'X修云台P', 'deg/mm', '仅抓回B1'),
    ('eye_back_kp_v', 'Y修伸缩P', 'mm/mm', '仅抓回B1'),
    ('eye_back_kd_u', '云台D', '', '仅抓回B1'),
    ('eye_back_kd_v', '伸缩D', '', '仅抓回B1'),
    ('eye_back_accel_yaw', '云台加速度', 'deg/s²', '仅抓回B1'),
    ('eye_back_accel_ext', '伸缩加速度', 'mm/s²', '仅抓回B1'),
    ('eye_back_max_step_deg', '云台目标离实际最多', 'deg', '每帧修正幅度，随后按速度和平滑参数执行'),
    ('eye_back_max_step_mm', '伸缩目标离实际最多', 'mm', '每帧修正幅度，不是总行程'),
    ('eye_back_window_v', 'B7/B1 X允许误差', 'mm', '底盘对中和云台精调共用'),
    ('eye_back_window_u', 'B7/B1 Y允许误差', 'mm', '底盘对中和伸缩精调共用'),
    ('eye_back_min_frames', 'B7/B1 确认新图', '张', '对中和精调各自计数'),
    ('eye_back_center_limit_mm', 'B7 对中最大行程', 'mm', '从抓回起点算，B1不移动底盘'),
]
PID_NAMES = ['gimbal_%s_%s' % (loop, term) for loop in ('ang', 'spd')
             for term in ('P', 'I', 'D', 'Limit_Output')]
BACK_CAL = BACK_TARGET + BACK_CENTER[:-1] + BACK_RING + BACK_SIDE[1] + BACK_CLAW + CENTER_PD + [
    'eye_align_yaw_dead','eye_back_contact_lift','eye_frame_ms']
FIELDS = [
    'eye_active', 'eye_station', 'eye_step', 'eye_substep', 'eye_paused',
    'eye_error', 'eye_wait', 'eye_stable', 'eye_obs_seq', 'eye_obs_flags',
    'eye_rx_reason', 'eye_obs_u', 'eye_obs_v', 'eye_du', 'eye_dv',
    'eye_back_goal_yaw', 'eye_back_cmd_yaw', 'eye_yaw_target_legacy', 'arm_yaw_now', 'eye_yaw_error',
    'eye_back_goal_ext', 'eye_back_cmd_ext', 'arm_ext_now', 'eye_ext_error',
    'arm_lift_now', 'eye_lift_error', 'loc_x', 'loc_y', 'loc_yaw',
    'eye_block', 'eye_block_actual', 'eye_block_limit', 'eye_slot', 'eye_ring',
    'eye_obs_job', 'eye_target_label', 'eye_wire_job', 'eye_wire_ring', 'eye_wire_count',
    'base_body_right','base_body_front','base_body_turn', 'eye_claw_target','eye_claw_soft',
] + [p[0] for p in PARAMS] + BACK_CAL + PID_NAMES


class BackCsv:
    """每列同时存帧龄；没读到的值留空，不能用0冒充实际值。"""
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


class BackApproachPage(W.QWidget):
    def __init__(self, workspace):
        super().__init__()
        self.workspace, self.host = workspace, workspace.host
        self.recorder = None
        layout = W.QVBoxLayout(self)
        text = W.QLabel('B7底盘XY与放置P3横向共用平移PD。对中、回找记录点和P3共用纠航占比8671。横移起步前轮Ka=4，后轮Ka=0。保持本轮放2号时的航向，无记录时保持进站航向。\n'
                        'B1相机X修云台、Y修伸缩，底盘不补。\n'
                        '转角达±20°前先伸到20 mm。下降前地面1、3号环至少84.27 mm，2号环至少20 mm。B1/B2可分别调。CSV每50 ms记录卡点、目标、实测值和各字段帧龄。')
        text.setWordWrap(True)
        layout.addWidget(text)
        self.table = W.QTableWidget(len(PARAMS), 4)
        self.table.setHorizontalHeaderLabels(['参数用途', '输入值', '单位', '怎么调'])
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
        for title, callback in [('读取当前参数', self.read), ('写入参数并回读（RAM）', self.apply)]:
            button = W.QPushButton(title)
            button.clicked.connect(callback)
            bar.addWidget(button)
        self.record_button = W.QPushButton('开始抓回 CSV')
        self.record_button.setCheckable(True)
        self.record_button.toggled.connect(self.toggle)
        bar.addWidget(self.record_button)
        layout.addLayout(bar)
        self.status = W.QLabel('CSV未开始；写入RAM后可用原来的“本页写源码”保存参数。')
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.status)
        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.sample)
        W.QApplication.instance().aboutToQuit.connect(self.stop)

    def read(self):
        try:
            names = [p[0] for p in PARAMS] + PID_NAMES + BACK_CAL
            present = {item['name'] for item in self.host.table.values()}
            names = [n for n in names if n in present]
            if not names:
                self.host.log('抓回参数尚未载入；先连接并完成参数配置。')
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
                raise ValueError('参数必须是有限数字')
            self.workspace.apply_values(values)
        except ValueError as exc:
            self.host.log('抓回参数未写入：%s' % exc)

    def toggle(self, checked):
        if not checked:
            self.stop()
            return
        try:
            folder = Path(__file__).resolve().parent/'logs'/'back_approach'
            folder.mkdir(parents=True, exist_ok=True)
            path = folder/('back_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv')
            self.recorder = BackCsv(path)
            self.status.setText('正在记录：%s' % path)
            self.host.log('抓回 CSV：%s' % path)
            self.record_button.setText('停止并保存抓回 CSV')
            self.timer.start()
            self.read()
        except OSError as exc:
            self.host.log('抓回CSV打开失败：%s' % exc)
            self.record_button.setChecked(False)

    def sample(self):
        if self.recorder is not None:
            try:
                self.recorder.sample(self.host.mission_values, self.host.value_times)
            except OSError as exc:
                self.host.log('抓回CSV写入失败：%s' % exc)
                self.record_button.setChecked(False)

    def stop(self):
        self.timer.stop()
        if self.recorder is not None:
            count = self.recorder.count
            self.recorder.close()
            self.recorder = None
            self.status.setText(self.status.text() + '\n已保存，共%d行。' % count)
        self.record_button.setText('开始抓回 CSV')
