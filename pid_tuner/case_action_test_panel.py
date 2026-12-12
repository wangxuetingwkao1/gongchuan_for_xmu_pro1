"""所选Case的独立机械检查；不伪造视觉，不推进正式任务。"""
import time
from PyQt5 import QtWidgets as W

STATUS = ['eye_test_station', 'eye_test_case', 'eye_test_slot', 'eye_test_ring', 'eye_test_active', 'eye_test_state', 'eye_test_error', 'eye_test_phase',
          'eye_test_ms', 'eye_test_mask']
ERRORS = {1: '控制权被占用，先停止/复位当前自动流程或运动采集', 2: '机构CAN反馈无效',
          3: '当前急停未清除', 4: '本动作目标超过实测伸缩/升降行程',
          5: '该环没有测试示教点；先点动到位，再记录当前环',
          6: '非法站号/槽号/环号/Case', 7: '动作等待超时',
          8: '尚未到取料高度；先执行G2/B2，避免高位误闭爪'}
ACTIONS = {
    1: {0: '到观察姿态，空爪张开140°', 1: None,
        2: '保持当前横向位置，下降到抓取高度后闭爪并等待',
        3: '只抬到跟随高度', 4: None, 5: '在抓取高度闭爪并等待（先G2）',
        6: '只抬到抓后最高位', 7: '回所选车盘槽存料：到位张开160°，等待后抬高',
        8: None, 9: '回观察姿态，空爪张开140°'},
    2: {0: '到观察姿态，空爪张开140°；不执行视觉对齐', 1: None,
        2: '从所选车盘槽取料：到位闭爪10°，等待后抬高',
        3: '到所选地面环固定姿态，张开140°放料并抬高', 4: None},
    4: {0: '到本环开始观察姿态，空爪张开140°', 1: None,
        2: '锁住当前云台/伸缩，下降到抓回高度',
        3: '只核对三轴到当前目标', 4: '到位闭爪10°并等待，再抬高（先B2）',
        5: '回所选车盘槽存料：到位张开160°，等待后抬高', 6: None},
    3: {0: '到观察姿态，空爪张开140°；不执行视觉对齐', 1: None,
        2: '从所选车盘槽取料：到位闭爪10°，等待后抬高',
        3: '回放本环手动测试示教点，张开140°并抬高', 4: None, 5: None}}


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
        self.record.setVisible(kind == 3)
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
                    int(values.get('eye_test_version', 0)) != 1):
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
            '已标定并写入：抓回目标X-0.8/Y6.6，码垛目标X-2.7/Y8.2；本次保留，不要求重测。\n'
            '现用高度保留：抓回逼近60/接触110，码垛逼近60/接触90。\n'
            '已录入：行程139.98/168.45；车盘口-14.43/0/43.66；抓取89/跟随26.29，目标X8/Y4；夹爪作业140/车盘160/闭10。\n'
            '\n'
            '粗加工和第一轮暂存已同时填入同一组三环实测放置姿态，共同放料高度166.33；不再有旧150mm参数冲突。\n'
            '源码值和旧默认相同，不代表你没标定；现场动作验证另算，不再把已写回视觉目标列为缺失。\n'
            '\n'
            '码垛逐件：当前环示教→取料→实际放好并抬起→43→下一环。\n'
            '单测的测试点仍独立，不覆盖正式示教。\n'
        )
        W.QMessageBox.information(self, '当前标定记录与明确冲突', text)
