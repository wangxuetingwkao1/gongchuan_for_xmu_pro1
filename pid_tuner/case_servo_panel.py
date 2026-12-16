"""所选Case实际使用的舵机角度与等待参数。"""
import math
import time
from PyQt5 import QtWidgets as W
from numeric_inputs import unlimit_numeric_input
from action_tuning_data import CASE_HELP, case_parameter_groups
from case_action_test_panel import CaseActionTestPanel


def case_parameters(kind, step):
    if kind in (2, 3):
        if step == (2 if kind == 2 else 1):
            return ('eye_tray_pick_close_deg', '前爪取料闭爪角'), ('eye_tray_pick_yaw', '车盘取料角')
        if step == (3 if kind == 2 else 2):
            return None, ('arm_work_yaw', '三环偏移基准角')
        if step == 4:
            return ('eye_release_deg', '三轴到位放料'), None
        if step != 0:
            return None, None
    close_steps = {1: (3, 5), 2: (2,), 3: (2,), 4: (4,)}
    release_steps = {1: (7,), 2: (3,), 3: (3,), 4: (5,)}
    if step in close_steps.get(kind, ()):
        claw = ('eye_close_deg', '机构实际到位后闭爪')
    elif step in release_steps.get(kind, ()):
        claw = ('eye_tray_open_deg', '车盘到位后张爪')
    elif step <= (3 if kind in (1, 4) else 1) or (kind == 1 and step == 9):
        claw = ('eye_open_deg', '空爪准备角')
    else:
        claw = None
    tray_steps = {1: (7,), 2: (2,), 3: (2,), 4: (5,)}
    if step in tray_steps.get(kind, ()):
        gimbal = ('eye_tray_yaw', '固定车盘口绝对角')
    elif (kind == 1 and step <= 6) or (kind == 4 and step == 0) or (kind in (2, 3) and step == 0):
        gimbal = ('arm_work_yaw', '正对作业区绝对角')
    else:
        gimbal = None
    return claw, gimbal


def case_gimbal_wait(kind, step):
    return None  # RM2006云台用真实反馈，旧PWM云台等待参数不参与本版。


def grab_close_status(values, fresh):
    if not fresh:
        return '闭爪核查：状态未收到或已过期，请连接后看新数据。'
    if int(values.get('act_kind', 0)) != 1:
        return '闭爪核查：当前不是抓取状态机。'
    step = int(values.get('act_step', 0))
    if values.get('hold_case') == step and step:
        return '闭爪核查：当前Case已人工冻结，需点“继续”才执行本步。'
    if step in (3, 4, 5):
        waits = []
        limit = values.get('dbg_err', math.nan)
        for axis, title in [('ext', '伸缩'), ('lift', '升降')]:
            err = abs(values.get(axis + '.Now_Angle', math.nan) - values.get(axis + '.Out_Angle', math.nan))
            if not math.isfinite(err) or not math.isfinite(limit):
                waits.append(title + '到位数据未读取')
            elif err >= limit:
                waits.append('%s误差%.2f ≥ 容差%.2f转子度' % (title, err, limit))
        if waits:
            return '尚未闭爪：' + '、'.join(waits) + '。Case4等两机构到位，Case5下发闭合角。'
        return 'Case5下发闭合角。Case6等夹爪软件角进入到位范围。'
    if 6 <= step <= 10:
        return '已下发闭爪：目标%.2f°，软件命令角%.2f°。Case7等旧版50ms后收机构，软件角不是实物反馈。' % (values.get('claw_tar', math.nan), values.get('claw_servo.Servo_angle', math.nan))
    if step >= 11:
        return '当前为放料或收尾。Case11张释放角，Case14云台回正对方向。'
    return '当前为准备张爪或视觉逼近，随后Case5闭爪。'


class CaseServoPanel(W.QWidget):
    def __init__(self, workspace):
        super().__init__()
        self.workspace = workspace
        self.current = None
        layout = W.QVBoxLayout(self)
        self.title = W.QLabel('选择左侧Case，集中查看它的机构位置、视觉窗口、等待等相关参数。')
        self.title.setWordWrap(True)
        self.title.setStyleSheet('font-size:16px;font-weight:bold')
        layout.addWidget(self.title)
        note = W.QLabel('点Case只查看，不执行动作。参数改后需“应用并回读”；已下发的机构目标不会因编辑参数自动重发。全参数页仍保留。')
        note.setToolTip('点左侧行只查看；执行动作请使用下方独立单Case按钮。正式自动流程不在这里改步号。')
        note.setWordWrap(True)
        self.title.setToolTip(note.text()+"\n"+note.toolTip())
        layout.addWidget(note)
        self.case_test = CaseActionTestPanel(workspace)
        layout.addWidget(self.case_test)
        self.area = workspace.area()
        layout.addWidget(self.area, 1)
        test = W.QGroupBox('直接单测舵机绝对角（复用已有点动保护）')
        self.test_group = test
        test.setCheckable(True)
        test.setChecked(False)
        content = W.QWidget()
        test_layout = W.QVBoxLayout(test)
        test_layout.addWidget(content)
        test.toggled.connect(content.setVisible)
        test.toggled.connect(lambda expanded: test.setMaximumHeight(16777215 if expanded else 32))
        test.setMaximumHeight(32)
        content.setVisible(False)
        row = W.QGridLayout(content)
        self.test_angles = {}
        for index, (name, code) in enumerate([('云台', 'G'), ('夹爪', 'C'), ('料盘', 'T')]):
            edit = W.QDoubleSpinBox()
            unlimit_numeric_input(edit)
            edit.setDecimals(2)
            edit.setSuffix(' °')
            self.test_angles[code] = edit
            row.addWidget(W.QLabel(name), index, 0)
            row.addWidget(edit, index, 1)
            button = W.QPushButton('单测填写角度')
            button.clicked.connect(lambda _, c=code, e=edit: workspace.guarded_command('A%s %.6f' % (c, e.value())))
            row.addWidget(button, index, 2)
        layout.addWidget(test)

    def render(self, kind, step):
        self.current = kind, step
        station = self.workspace.eye_station_box.currentData()
        values = self.workspace.host.mission_values
        if self.workspace.follow.isChecked() and values.get('eye_active'):
            station = int(values.get('eye_station', station))
        self.display_station = 4 if kind == 2 and station == 4 else 2
        self.case_test.render(kind, step, self.display_station)
        groups = case_parameter_groups(kind, step, self.display_station)
        self.shown_names = [name for _, names in groups for name in names]
        self.workspace.fill_groups(self.area, groups, show_all=True)
        prefix = {1: 'G', 2: 'P', 3: 'S', 4: 'B'}[kind]
        region = ('暂存平放：eye_temp_*' if self.display_station == 4 else '粗加工放置：eye_place_*') if kind == 2 else ''
        detail = CASE_HELP.get(kind, {}).get(step, '请对照当前代码步骤。')
        if not groups:
            detail += '\n本步只推进流程，没有需要单独标定的动作参数。'
        if kind == 1 and step in (2, 3, 5):
            detail += '\n原料横移的相机→车体方向仍待校准；本页没有更改底盘坐标变换。'
        self.title.setText('%s%d 相关参数 · %s\n%s' % (prefix, step, region, detail))
        self.area.verticalScrollBar().setValue(0)

