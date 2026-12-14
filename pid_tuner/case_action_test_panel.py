"""所选Case的独立机械检查；不伪造视觉，不推进正式任务。"""
import time
from PyQt5 import QtWidgets as W

STATUS = ['eye_test_station', 'eye_test_case', 'eye_test_slot', 'eye_test_ring', 'eye_test_active', 'eye_test_state', 'eye_test_error', 'eye_test_phase',
          'eye_test_ms', 'eye_test_mask']
ERRORS = {1: '控制权被占用，先停止/复位当前自动流程或运动采集', 2: '机构CAN反馈无效',
          3: '当前急停未清除', 4: '本动作目标超过实测伸缩/升降行程',
          5: '该环没有测试示教点；先点动到位，再记录当前环',
          6: '非法站号/槽号/环号/Case', 7: '动作等待超时',
          8: '尚未到取料高度；先执行G3/B2，避免高位误闭爪'}
ACTIONS = {
    1: {0: '到观察姿态，空爪张开140°', 1: None,
        2: None,
        3: '锁定当前伸缩，下降到抓取高度后闭爪并等待', 4: None, 5: '在抓取高度闭爪并等待（先G3）',
        6: '只抬到抓后最高位', 7: '回所选车盘槽存料：到位张开160°，等待后抬高',
        8: None, 9: None},
    2: {0: '到观察姿态，空爪张开140°；不执行视觉对齐', 1: None,
        2: '反夹车盘取料，闭爪175°后保持',
        3: '带料到观察位置，跳过视觉，不松爪', 4: '从当前伸出量再补伸一次，同时下降。到位保持，不松爪，勿连续点击'},
    4: {0: '到本环开始观察姿态，空爪张开140°', 1: None,
        2: '锁住当前云台/伸缩，下降到抓回高度',
        3: '只核对三轴到当前目标', 4: '到位闭爪10°并等待，再抬高（先B2）',
        5: '回所选车盘槽存料：到位张开160°，等待后抬高', 6: None},
    3: {0: '空爪到中间底块观察位', 1: '反夹车盘取料，闭爪175°后保持',
        2: '带料到观察位置，跳过视觉，不松爪',
        3: '从当前伸出量再补伸一次，同时下降。到位保持，不松爪，勿连续点击', 4: None, 5: None}}


class CaseActionTestPanel(W.QGroupBox):
    def __init__(self, workspace):
        super().__init__('单Case机械检查（无视觉，执行完即停）')
        self.workspace = workspace
        self.current = None
        self.last_status = None
        layout = W.QVBoxLayout(self)
        self.detail = W.QLabel()
        self.detail.setWordWrap(True)
        layout.addWidget(self.detail)
        row = W.QHBoxLayout()
        self.slot = W.QComboBox()
        self.ring = W.QComboBox()
        for i in range(1, 4):
            self.slot.addItem(str(i), i)
            self.ring.addItem(str(i), i)
        row.addWidget(W.QLabel('车盘槽'))
        row.addWidget(self.slot)
        row.addWidget(W.QLabel('地面环'))
        row.addWidget(self.ring)
        self.run = W.QPushButton('执行此Case一次')
        self.run.clicked.connect(lambda: self.send(1))
        row.addWidget(self.run)
        self.skip = W.QPushButton('跳过／选下一Case')
        self.skip.clicked.connect(self.next_case)
        row.addWidget(self.skip)
        stop = W.QPushButton('停止单测并保持')
        stop.clicked.connect(lambda: self.send(2))
        row.addWidget(stop)
        layout.addLayout(row)
        row = W.QHBoxLayout()
        self.record = W.QPushButton('记录当前位置为本环测试点')
        self.record.clicked.connect(lambda: self.send(3))
        row.addWidget(self.record)
        audit = W.QPushButton('查看标定记录')
        audit.clicked.connect(self.show_calibration)
        row.addWidget(audit)
        self.state = W.QLabel('单测状态：未读取')
        self.state.setWordWrap(True)
        row.addWidget(self.state, 1)
        layout.addLayout(row)

    def render(self, kind, step, station):
        self.current = ({1: 1, 2: station, 3: 5, 4: 3}[kind], step)
        text = ACTIONS[kind].get(step)
        self.run.setEnabled(text is not None)
        self.record.hide()
        prefix = {1: 'G', 2: 'P', 3: 'S', 4: 'B'}[kind]
        self.detail.setText('%s%d：%s。只执行机械部分，不移底盘、不发任务完成。' %
                            (prefix, step, text or '本步依赖视觉或只推进任务，单测直接跳过'))
        self.run.setToolTip(text or '点跳过只选择下一行，不执行动作')

    def next_case(self):
        table = self.workspace.steps
        table.selectRow(min(table.currentRow() + 1, table.rowCount() - 1))

    def send(self, command):
        if not self.current:
            return
        if command == 2:
            panel = self.workspace.panel
            if getattr(panel, 'pending', None) or getattr(panel, 'queue', None):
                panel.fail('已取消待发配置，停止单Case并保持当前位置')
            self.workspace.eye_write([('eye_test_cmd', 2)], '停止单Case并保持')
            return
        station, step = self.current
        slot, ring = self.slot.currentData(), self.ring.currentData()
        panel, host = self.workspace.panel, self.workspace.host
        if not panel.begin_operation():
            return
        requested = time.monotonic()

        def checked():
            values = panel.cache
            if (host.value_times.get('eye_test_version', 0) < requested or
                    int(values.get('eye_test_version', 0)) != 2 and command != 2):
                panel.fail('未收到新固件单Case功能标志；请烧录更新后的固件')
                return
            if command != 2 and values.get('eye_test_active', 0):
                panel.fail('上一个单Case仍在执行；等待完成或点停止单测')
                return
            writes = [('eye_test_cmd', command)] if command == 2 else [
                ('eye_test_station', station), ('eye_test_case', step),
                ('eye_test_slot', slot), ('eye_test_ring', ring),
                ('eye_test_cmd', command)]

            def written():
                host.log('单Case请求：站%d Case%d 槽%d 环%d 命令%d；以板端完成状态为准' %
                         (station, step, slot, ring, command))
                panel.transact(panel.queries(STATUS), panel.end_operation)
            panel.transact(panel.commands(writes), written)
        try:
            panel.transact(panel.queries(['eye_test_version', 'eye_test_active']), checked)
        except ValueError as error:
            panel.fail(str(error))

    def tick(self, values, now):
        if 'eye_test_state' not in values:
            return
        state = int(values.get('eye_test_state', 0))
        error = int(values.get('eye_test_error', 0))
        phase = int(values.get('eye_test_phase', 0))
        names = {0: '空闲', 1: '执行中', 2: '已完成', 3: '已停止', 4: '已跳过', 5: '未执行／错误'}
        text = '板端站%d Case%d｜%s 子步%d %dms｜测试环掩码%d' % (
            int(values.get('eye_test_station', 0)), int(values.get('eye_test_case', 0)), names.get(state, str(state)), phase, int(values.get('eye_test_ms', 0)),
            int(values.get('eye_test_mask', 0)))
        if error:
            text += '｜' + ERRORS.get(error, '错误%d' % error)
        if now - self.workspace.host.value_times.get('eye_test_state', 0) > 2:
            text += '〔旧数据，等待刷新〕'
        self.state.setText(text)
        marker = (state, error, phase)
        if marker != self.last_status:
            self.workspace.host.log('单Case：' + text)
            self.last_status = marker

    def show_calibration(self):
        text = (
            '码垛此前记录的XY来自空爪示教，请重新测量带料目标。\n'
            '现用高度保留：抓回逼近60/接触110，码垛逼近60/接触90。\n'
            '先用P0或S0核对空爪观察位置。P2或S1反夹取料，P3或S2回带料观察位置。\n'
            '手动对准目标记录XY，再量放料时还需额外伸出多少。P4或S3单测只补伸下降，保持夹持。\n'
            '粗加工、暂存、码垛分别填带料目标、补伸和放料高度。正式运行需确认本区标定。'
        )
        W.QMessageBox.information(self, '当前标定记录与明确冲突', text)
