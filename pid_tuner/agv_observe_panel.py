"""四状态机等待原因与视觉逐帧记录。诊断显示与控制参数分开。"""
import csv
import math
import struct
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtWidgets as W
from action_tuning_data import CASE_HELP

KINDS = {0: '空闲', 1: '抓取', 2: '放置', 3: '码垛', 4: '抓回'}
ZONES = {0: '启停区', 1: '扫码区', 2: '原料区', 3: '粗加工区', 4: '暂存区'}
EYE_STATIONS = {0: '未指定', 1: '原料抓取', 2: '粗加工放置', 3: '抓回', 4: '暂存平放', 5: '码垛'}
EYE_TYPES = {1: '转盘物料', 2: '地面圆环', 3: '地面物料', 4: '码垛底块', 6: '转盘圆心'}
# EV的length是载荷长度，不含帧头、功能码、XOR和帧尾。
VISION_PAYLOAD_LENGTHS = {0x31: 10, 0x33: 10, 0x35: 12, 0x36: 10}
STAGES = {0: '空闲', 1: '取/回盘前等槽位', 2: '执行', 3: '收尾'}
REASONS = {1: '平移未到位', 2: '角度未到位', 4: '视觉缺失/过期', 8: '伸缩未到位',
           16: '升降未到位', 32: '云台命令角未到位', 64: '料盘命令角未到位',
           128: '夹爪命令角未到位', 256: '软等待', 512: '视觉到位稳定计数',
           1024: '人工冻结步骤', 2048: '数据非有限值', 4096: '全场定位航向无效或过期'}
FIELDS = ['seq', 'time_us', 'kind', 'stage', 'step', 'reason', 'step_ms', 'wait_ms', 'delay_left_ms',
          'xy_mm', 'xy_limit', 'yaw_deg', 'yaw_limit', 'yaw_mode', 'vision_code', 'vision_slot',
          'vision_age_ms', 'ext_err', 'lift_err', 'gimbal_err', 'tray_err', 'claw_err',
          'observe_drops', 'trace_drops', 'business_drops']
ARRIVAL_FIELDS = ['seq','time_us','frame_seq','frame_us','slot','stable','required','skipped','use_yaw',
                  'raw_x','raw_y','target_x','target_y','distance','yaw','xy_limit','yaw_limit','drops']
ARRIVAL_FLOATS = set(ARRIVAL_FIELDS[9:17])
FLOATS = {'xy_mm', 'xy_limit', 'yaw_deg', 'yaw_limit', 'ext_err', 'lift_err', 'gimbal_err', 'tray_err', 'claw_err'}
STEP_TEXT = CASE_HELP  # 与主调参页共用当前G/P/B/S说明，避免继续显示旧版Case。


def reason_text(mask):
    return '、'.join(text for bit, text in REASONS.items() if mask & bit) or '本步条件已满足/准备切换'


def state_reason(state):
    if state['step'] == 250: return '已停止，需要复位后启动'
    if state['step'] == 251: return '故障锁定，需要复位；具体错误看顶部眼状态'
    return reason_text(state['reason'])


def number(value):
    return '无效' if not math.isfinite(value) else '%.3f' % value


class ObservePanel(W.QWidget):
    def __init__(self, host):
        super().__init__()
        self.host = host
        self.latest = None
        self.received_at = 0
        self.last_frames = {}  # 分开缓存旧31/33和新35，记录不代表状态机已采用。
        self.vision_rows, self.state_rows = deque(maxlen=500), deque(maxlen=300)
        self.arrival_rows = deque(maxlen=200)
        self.last_arrival = None
        self.files = []
        self.writers = {}
        self.directory = None
        self.record_count = 0
        self.last_flush = 0
        self.changed = False
        self.revisions = [0, 0, 0]
        self.rendered = [0, 0, 0]
        layout = W.QVBoxLayout(self)
        self.current = W.QLabel('等待板上诊断数据；需本次新版固件。')
        self.current.setWordWrap(True)
        self.current.setStyleSheet('font-size:17px;font-weight:bold;color:#167')
        layout.addWidget(self.current)
        self.details = W.QLabel('实时显示状态与等待原因；放置取料前的确切数据见“放置Case3放行”。')
        self.details.setWordWrap(True)
        layout.addWidget(self.details)
        self.data = W.QLabel('尚未收到视觉帧记录')
        self.data.setWordWrap(True)
        self.data.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.data)
        self.arrival = W.QLabel('尚无放置Case3放行记录；新版固件会单独保存真正放行时的数据。')
        self.arrival.setWordWrap(True)
        self.arrival.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.arrival.setStyleSheet('color:#167')
        layout.addWidget(self.arrival)
        self.transport_note=W.QLabel('蓝牙模式：视觉记录约5Hz抽样，曲线约20Hz；记录不是完整逐帧。完整记录请用USB配置。')
        self.transport_note.setWordWrap(True)
        self.transport_note.setStyleSheet('color:#a65a00')
        self.transport_note.setVisible(getattr(host,'bluetooth_mode',lambda:False)())
        layout.addWidget(self.transport_note)
        bar = W.QHBoxLayout()
        self.record = W.QCheckBox('连接后自动记录CSV')
        self.record.setChecked(True)
        self.record.toggled.connect(self.toggle_record)
        bar.addWidget(self.record)
        button = W.QPushButton('打开记录目录')
        button.clicked.connect(self.open_directory)
        bar.addWidget(button)
        button = W.QPushButton('清空界面历史（不删文件）')
        button.clicked.connect(self.clear_view)
        bar.addWidget(button)
        bar.addStretch(1)
        layout.addLayout(bar)
        self.path_label = W.QLabel('记录目录：连接后在 pid_tuner/logs/diagnostics/ 下建立新会话。')
        self.path_label.setWordWrap(True)
        self.path_label.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        layout.addWidget(self.path_label)
        layout.addWidget(W.QLabel('整帧HEX含帧头、命令、载荷、XOR和帧尾。仅显示STM32校验通过的普通命令帧。\n'
                                 '板端us为接收时间，不是相机拍摄时间。舵机角是软件命令角，不是物理反馈。'))
        tabs = W.QTabWidget()
        self.vision_table = W.QTableWidget(0, 9)
        self.vision_table.setHorizontalHeaderLabels(['电脑时间','板端接收us','记录序号','命令','区域 / 槽位 / 地面环','X / Y mm','yaw°','字段解析','整帧 HEX'])
        self.state_table = W.QTableWidget(0, 9)
        self.state_table.setHorizontalHeaderLabels(['电脑时间','板端us','状态机','阶段/步','本步ms','等候ms','等待原因','XY/阈值mm','角度/阈值°'])
        self.arrival_table = W.QTableWidget(0, 8)
        self.arrival_table.setHorizontalHeaderLabels(['电脑时间','放行us / 帧序号','槽位','稳定帧','原始XY / 目标XY mm',
                                                     '误差 / 阈值mm','yaw / 阈值°','放行原因 / 日志丢弃'])
        for table in (self.vision_table, self.state_table, self.arrival_table):
            table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
            table.setSelectionBehavior(W.QAbstractItemView.SelectRows)
            table.horizontalHeader().setSectionResizeMode(W.QHeaderView.ResizeToContents)
        tabs.addTab(self.vision_table, '视觉逐帧（最近500条）')
        tabs.addTab(self.state_table, '步骤与等待（最近300条）')
        tabs.addTab(self.arrival_table, '放置Case3放行（不抽样）')
        layout.addWidget(tabs)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)

    def start_session(self, directory=None):
        self.close_files()
        self.latest = None
        self.received_at = 0
        self.last_frames = {}
        self.clear_view()
        if not self.record.isChecked(): return
        try:
            root = Path(directory) if directory else Path(__file__).resolve().parent / 'logs' / 'diagnostics'
            self.directory = root / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
            self.directory.mkdir(parents=True, exist_ok=False)
            for name, fields in [('state', ['pc_time'] + FIELDS),
                                 ('vision', ['pc_time','sequence','rx_us','code','id','x_mm','y_mm','yaw_deg',
                                              'business_queue_dropped','trace_drops','payload_hex','frame_hex','note','zone',
                                              'vision_seq','job','station','target_type','flags','label']),
                                 ('arrival', ['pc_time'] + ARRIVAL_FIELDS)]:
                f = (self.directory / (name + '.csv')).open('w', encoding='utf-8-sig', newline='')
                self.files.append(f)
                self.writers[name] = csv.writer(f)
                self.writers[name].writerow(fields)
            self.record_count = 0
            self.path_label.setText('正在记录：' + str(self.directory))
        except OSError as error:
            self.close_files()
            self.path_label.setText('记录文件无法建立：' + str(error))

    def close_files(self):
        for f in self.files:
            try: f.close()
            except OSError: pass
        self.files = []
        self.writers = {}

    def write(self, kind, values):
        if kind not in self.writers: return
        try:
            self.writers[kind].writerow(values)
            self.record_count += 1
        except OSError as error:
            self.close_files()
            self.path_label.setText('记录写入失败：' + str(error))

    def toggle_record(self, checked):
        if checked:
            if self.host.ser is not None: self.start_session()
        else:
            self.close_files()
            self.path_label.setText('文件记录已暂停；已有CSV保留。')

    def clear_view(self):
        self.vision_rows.clear(); self.state_rows.clear(); self.arrival_rows.clear()
        self.last_arrival = None
        self.arrival.setText('尚无放置Case3放行记录')
        self.last_frames.clear()
        self.revisions = [0, 0, 0]; self.rendered = [0, 0, 0]
        self.vision_table.setRowCount(0); self.state_table.setRowCount(0); self.arrival_table.setRowCount(0)
        self.data.setText('尚未收到视觉帧记录')
        self.changed = True

    def open_directory(self):
        if self.directory:
            QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(self.directory)))

    def on_wire(self, line):
        pc_time = datetime.now().astimezone().isoformat(timespec='milliseconds')
        try:
            parts = line.split()
            if parts[0] == 'PA':
                if len(parts) != len(ARRIVAL_FIELDS) + 1: raise ValueError('放行记录字段数不符')
                a = {name: float(v) if name in ARRIVAL_FLOATS else int(v)
                     for name, v in zip(ARRIVAL_FIELDS, parts[1:])}
                if (any(a[n] < 0 for n in ARRIVAL_FIELDS if n not in ARRIVAL_FLOATS) or
                        a['skipped'] not in (0,1) or a['use_yaw'] not in (0,1) or not 0 <= a['slot'] <= 3):
                    raise ValueError('放行记录数值无效')
                self.last_arrival = a
                self.write('arrival', [pc_time] + [a[n] for n in ARRIVAL_FIELDS])
                cause = '人工跳过逼近' if a['skipped'] else '连续新帧到位，Case3前复核通过'
                self.arrival.setText('最后放置放行：槽%d；稳定%d/%d帧；原始XY=(%s,%s)mm；误差%s/%s mm；%s；帧#%d；放行us=%d' %
                                     (a['slot'],a['stable'],a['required'],number(a['raw_x']),number(a['raw_y']),
                                      number(a['distance']),number(a['xy_limit']),cause,a['frame_seq'],a['time_us']))
                self.arrival_rows.append((pc_time,'%d / #%d'%(a['time_us'],a['frame_seq']),a['slot'],
                                          '%d/%d'%(a['stable'],a['required']),
                                          '(%s,%s) / (%s,%s)'%tuple(number(a[n]) for n in ('raw_x','raw_y','target_x','target_y')),
                                          '%s / %s'%(number(a['distance']),number(a['xy_limit'])),
                                          '%s / %s (%s)'%(number(a['yaw']),number(a['yaw_limit']),'采用' if a['use_yaw'] else '不采用'),
                                          '%s / %d'%(cause,a['drops'])))
                self.revisions[2] += 1
            elif parts[0] == 'DS':
                if len(parts) != len(FIELDS) + 1: raise ValueError('诊断字段数不符')
                s = {name: float(v) if name in FLOATS else int(v) for name, v in zip(FIELDS, parts[1:])}
                if s['kind'] not in KINDS or s['stage'] not in STAGES: raise ValueError('状态机号无效')
                self.latest, self.received_at = s, time.monotonic()
                self.write('state', [pc_time] + [s[n] for n in FIELDS])
                self.state_rows.append((pc_time, s['time_us'], KINDS[s['kind']], '%s/%d' % (STAGES[s['stage']],s['step']),
                                        s['step_ms'],s['wait_ms'],state_reason(s),
                                        '%s / %s' % (number(s['xy_mm']),number(s['xy_limit'])),
                                        '%s / %s' % (number(s['yaw_deg']),number(s['yaw_limit']))))
                self.revisions[1] += 1
            elif parts[0] == 'EV':
                if len(parts) != 8: raise ValueError('视觉记录字段数不符')
                seq, us, code, length = map(int, parts[1:5])
                payload = bytes.fromhex(parts[5])
                business_drop, trace_drop = map(int, parts[6:8])
                expected_length = VISION_PAYLOAD_LENGTHS.get(code, 6)
                if len(payload) != length or length != expected_length:
                    raise ValueError('0x%02X载荷长度不符：声明%d，HEX实际%d，协议应为%d字节' %
                                     (code, length, len(payload), expected_length))
                x = y = yaw = slot = zone = ''
                vision_seq = job = station = target_type = flags = label = ''
                destination = xy = yaw_text = ''
                note = '普通命令，载荷见HEX'
                if code == 0x21:
                    zone = payload[0]
                    destination = '区域 %d（%s）' % (zone, ZONES.get(zone, '未知区域'))
                    note = '区域请求，首字节为区域号，坐标由车上路线决定'
                elif code == 0x22:
                    x, y, duration, _ = struct.unpack('<hhBB', payload)
                    xy = '%d / %d' % (x, y)
                    duration_text = '时长 %.1f s' % (duration / 10) if duration else '使用默认速度'
                    note = '相对移动 ΔX=%d mm，ΔY=%d mm，%s' % (x, y, duration_text)
                elif code == 0x35:
                    vision_seq, job, type_flags, label, x, y, yaw_cdeg, station, reserved = struct.unpack('<BBBBhhhBB', payload)
                    target_type, flags = type_flags >> 4, type_flags & 15
                    yaw = 999.0 if yaw_cdeg == 32767 else yaw_cdeg / 100.0
                    identity = ('圆环%d' % label if target_type == 2 else
                                '圆心' if target_type == 6 else
                                '取料槽%d' % label if target_type == 4 else '存料槽%d' % label)
                    if target_type in (1, 3, 4):
                        slot = label
                    stage = 'B7对中2号物块（job0，不计件）' if (station, target_type, job) == (3, 3, 0) else '第%d件' % job
                    destination = '%s / %s / %s' % (EYE_STATIONS.get(station, '站号%d' % station), stage, identity)
                    xy = '%d / %d' % (x, y)
                    yaw_text = number(yaw)
                    status = ['可见' if flags & 1 else '不可见']
                    if flags & 2:
                        status.append('画面截断')
                    if flags & 4:
                        status.append('同色多个')
                    if flags & 8 or reserved:
                        status.append('保留位非零，业务拒用')
                    if (target_type == 6 and label != 0) or (target_type != 6 and not 1 <= label <= 3):
                        status.append('标签超出范围，业务拒用')
                    note = ('观测帧#%d；type=%d（%s）；%s；相机X向右/Y向下，mm；'
                            'yaw为相对偏角；颜色由任务码查槽位；记录不代表状态机已采用' %
                            (vision_seq, target_type, EYE_TYPES.get(target_type, '未知类型'), '、'.join(status)))
                    self.last_frames[code] = dict(x=x, y=y, yaw=yaw, label=label,
                                                 vision_seq=vision_seq, job=job, station=station,
                                                 target_type=target_type, flags=flags,
                                                 note=note, received_at=time.monotonic())
                elif code in (0x31, 0x33):
                    x, y, slot, yaw = struct.unpack('<hhHf', payload)
                    destination = '槽位 %d' % slot
                    xy = '%d / %d' % (x, y)
                    yaw_text = number(yaw)
                    note = '视觉相对偏差；0°的检测有效性当前未区分' if yaw == 0 else '视觉相对偏差'
                    if slot > 3:
                        note = '槽位超出范围，业务解析拒收'
                    elif slot == 0:
                        note = '槽位0仅兼容抓回自动选槽' if code == 0x33 else '放置需要槽位1～3'
                    if not math.isfinite(yaw):
                        note = '非有限yaw，业务解析拒收'
                if code in (0x31, 0x33):
                    self.last_frames[code] = dict(x=x, y=y, slot=slot, yaw=yaw, note=note, received_at=time.monotonic())
                checksum = code
                for value in payload: checksum ^= value
                wire = bytes([0x39,code]) + payload + bytes([checksum,0xff])
                wire_hex = wire.hex(' ').upper()
                code_text = '0x%02X' % code
                self.write('vision', [pc_time, seq, us, code_text, slot, x, y, yaw, business_drop, trace_drop,
                                      payload.hex().upper(), wire.hex().upper(), note, zone,
                                      vision_seq, job, station, target_type, flags, label])
                self.vision_rows.append((pc_time, us, seq, code_text, destination, xy, yaw_text, note, wire_hex))
                self.revisions[0] += 1
                fields = [destination] if destination else []
                if code in (0x31, 0x33, 0x35):
                    fields.append('X=%d mm  Y=%d mm  yaw=%s°' % (x, y, yaw_text))
                drops = ('；有丢帧：业务队列%d / 记录队列%d' % (business_drop, trace_drop)
                         if business_drop or trace_drop else '')
                self.data.setText('最近视觉 %s  %s  接收us=%d  记录序号=%d\n整帧 HEX  %s\n%s%s' %
                                  (code_text, '  '.join(fields), us, seq, wire_hex, note, drops))
            self.changed = True
        except (ValueError,struct.error,OverflowError) as error:
            self.host.log('诊断记录解析失败：' + str(error))

    def summary(self):
        s = self.latest
        if not s: return None
        stale = '【诊断回传中断，以下为最后值】' if not self.host.link or time.monotonic()-self.received_at > 1 else ''
        if not s['kind']: return stale + '当前状态机：空闲（等待入口或下一件视觉数据）'
        title = '当前%s｜%s 第%d步｜本步 %.3fs｜%s' % (KINDS[s['kind']],STAGES[s['stage']],s['step'],s['step_ms']/1000,state_reason(s))
        if s['stage'] == 2:
            title += '\n' + STEP_TEXT.get(s['kind'],{}).get(s['step'],'')
        if s['xy_limit'] > 0:
            title += '｜XY %s / %s mm'%(number(s['xy_mm']),number(s['xy_limit']))
        if s['yaw_mode']:
            source = {1: '视觉', 2: '陀螺', 3: '全场定位'}.get(s['yaw_mode'], '航向')
            error = number(s['yaw_deg']) if not s['reason'] & 4096 else '无效'
            limit = ' / %s°' % number(s['yaw_limit']) if s['yaw_limit'] > 0 else ''
            title += '｜%s航向误差 %s%s' % (source, error, limit)
        if s['vision_code']:
            title += '｜收到0x%02X ID%d'%(s['vision_code'],s['vision_slot'])
        if s['observe_drops'] or s['trace_drops'] or s['business_drops']:
            title += '\n丢帧计数：诊断%d / 视觉记录%d / 业务%d'%(s['observe_drops'],s['trace_drops'],s['business_drops'])
        return stale + title

    def tick(self):
        summary = self.summary()
        if summary: self.current.setText(summary)
        s = self.latest
        if s:
            self.details.setText('同一等待原因已持续%dms；软等待剩余%dms；视觉帧龄%dms。\n'
                                 '伸缩/升降误差（转子度）：%s / %s；云台/料盘/夹爪命令角误差（度）：%s / %s / %s。' %
                                 (s['wait_ms'],s['delay_left_ms'],s['vision_age_ms'],number(s['ext_err']),number(s['lift_err']),
                                  number(s['gimbal_err']),number(s['tray_err']),number(s['claw_err'])))
        if self.changed and self.isVisible():
            for index,(table, rows) in enumerate(((self.vision_table,self.vision_rows),(self.state_table,self.state_rows),(self.arrival_table,self.arrival_rows))):
                count = self.revisions[index] - self.rendered[index]
                if count >= len(rows): table.setRowCount(0)
                for row in list(rows)[-min(count,len(rows)):] if count else []:
                    table.insertRow(0)
                    for j,value in enumerate(row): table.setItem(0,j,W.QTableWidgetItem(str(value)))
                while table.rowCount() > len(rows): table.removeRow(table.rowCount()-1)
                self.rendered[index] = self.revisions[index]
            self.changed = False
        if self.files and time.monotonic()-self.last_flush >= 1:
            try:
                for f in self.files: f.flush()
                self.last_flush = time.monotonic()
            except OSError as error:
                self.close_files(); self.path_label.setText('记录刷新失败：'+str(error))
