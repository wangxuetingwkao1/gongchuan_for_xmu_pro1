"""赛前只读快查：P 握手，Q id 分项轮询。不申请整张表。"""
import math
import queue
import sys
import threading
import time
from pathlib import Path

from PyQt5 import QtCore, QtWidgets as W
import serial

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'pid_tuner'))
from ble_transport import BleSerial, device_address
from dbg_panel import Link
from agv_observe_panel import KINDS
from agv_setup_panel import STATIONS
from mission_panel import WAIT_TEXT


# 编号依据 USER/dbg_link.c 和 dbg_link.h，与烧到板上的固件对应。
FIELDS = {
    2016: ('当前站', 'mis_station'),
    2021: ('本站完成件数', 'mis_count'),
    2022: ('等待原因', 'mis_wait'),
    2029: ('动作', 'act_kind'),
    2030: ('锁定料盘槽', 'act_slot'),
    2031: ('动作步号', 'act_step'),
    2039: ('板端视觉帧龄 ms', 'mis_vision_age_ms'),
    2040: ('板端定位帧龄 ms', 'mis_loc_age_ms'),
    2042: ('发 0x43 次数', 'act_tx43_count'),
    94: ('收 0x33 次数', 'obj_cnt'),
    99: ('收 0x31 次数', 'ring_cnt'),
}
POLL_GAP = 0.10
STALE_AFTER = 4.0
USB = 'USB / CH343'
BLE = '蓝牙 BLE'
WAIT_REASONS = {**WAIT_TEXT, 17: '环间粗移排队', 18: '环间粗移中', 19: '粗移故障停车'}


def open_transport(mode, endpoint, baud, cancel):
    if mode == BLE:
        return BleSerial(endpoint, cancel=cancel)
    return serial.Serial(endpoint, baudrate=baud, timeout=0, write_timeout=0.15)


def poll_board(mode, endpoint, baud, cancel, events, opener=open_transport):
    """连接、读写、关闭都在同一后台线程；每次重连有独立的取消标记与事件队列。"""
    port = None
    try:
        port = opener(mode, endpoint, baud, cancel)
        if cancel.is_set():
            return
        # 使用大面板已有的混合流解析器，跳过 JustFloat、状态日志等非查询数据。
        decoder = Link(port)

        def on_line(line):
            if line == 'ACK':
                events.put(('ack', time.monotonic()))
            elif line.startswith('V '):
                parts = line.split()
                if len(parts) == 3:
                    field = int(parts[1])
                    try:
                        value = float(parts[2])
                    except ValueError:
                        return
                    if field in FIELDS and math.isfinite(value):
                        events.put(('value', (field, value, time.monotonic())))

        decoder.got_line.connect(on_line, QtCore.Qt.DirectConnection)
        events.put(('open', None))
        ids = tuple(FIELDS)
        index = 0
        next_ping = next_read = 0.0
        while not cancel.is_set():
            now = time.monotonic()
            cmd = None
            if now >= next_ping:
                cmd = b'P\n'
                next_ping = now + 2.0
            elif now >= next_read:
                cmd = f'Q {ids[index]}\n'.encode('ascii')
                index = (index + 1) % len(ids)
                next_read = now + POLL_GAP
            if cmd and port.write(cmd) != len(cmd):
                raise IOError('调试口未写完整条命令')
            waiting = port.in_waiting
            if waiting:
                decoder.consume(port.read(min(waiting, 8192)))
            cancel.wait(0.008)
    except Exception as error:
        if not cancel.is_set():
            events.put(('error', str(error)))
    finally:
        if port is not None:
            try:
                port.close()
            except Exception as error:
                events.put(('error', str(error)))
        events.put(('closed', None))


class QuickWatch(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('AGV 赛前快查 · 只读')
        self.resize(650, 480)
        self.settings = QtCore.QSettings('AGV', 'QuickWatch')
        self.mode = W.QComboBox()
        self.mode.addItems([USB, BLE])
        self.mode.setCurrentText(str(self.settings.value('mode', USB)))
        self.endpoint = W.QLineEdit()
        self.baud = W.QComboBox()
        self.baud.addItems(['460800', '115200'])
        self.baud.setCurrentText(str(self.settings.value('baud', '460800')))
        self.toggle = W.QPushButton('连接')
        self.status = W.QLabel()
        self.table = W.QTableWidget(len(FIELDS), 3)
        self.table.setHorizontalHeaderLabels(['观测项 / 固件编号', '读数', '电脑收到于'])
        self.table.verticalHeader().hide()
        self.table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(0, W.QHeaderView.Stretch)
        self.table.horizontalHeader().setSectionResizeMode(1, W.QHeaderView.ResizeToContents)
        self.rows = {}
        for row, (field, (title, name)) in enumerate(FIELDS.items()):
            label = W.QTableWidgetItem(f'{title}   #{field}')
            label.setToolTip(name)
            self.table.setItem(row, 0, label)
            value, age = W.QTableWidgetItem('—'), W.QTableWidgetItem('未收到')
            self.table.setItem(row, 1, value)
            self.table.setItem(row, 2, age)
            self.rows[field] = (value, age)
        controls = W.QHBoxLayout()
        for widget in (self.mode, self.endpoint, self.baud, self.toggle):
            controls.addWidget(widget)
        layout = W.QVBoxLayout(self)
        layout.addLayout(controls)
        layout.addWidget(self.status)
        layout.addWidget(self.table)
        self.cancel = None
        self.events = queue.SimpleQueue()
        self.samples = {}
        self.last_ack = 0.0
        self.opened = False
        self.mode.currentTextChanged.connect(self.set_endpoint)
        self.toggle.clicked.connect(self.toggle_link)
        self.set_endpoint(self.mode.currentText())
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(150)

    def set_endpoint(self, mode):
        is_ble = mode == BLE
        if is_ble:
            fallback = QtCore.QSettings('AGV', 'DebugPanel').value('ble_address', '')
            fallback = QtCore.QSettings('AGV', 'BluetoothStart').value('ble_address', fallback)
            self.endpoint.setText(str(self.settings.value('ble_address', fallback)))
            self.endpoint.setPlaceholderText('输入蓝牙 MAC，如 AA:BB:CC:DD:EE:FF')
        else:
            self.endpoint.setText(str(self.settings.value('port', 'COM9')))
            self.endpoint.setPlaceholderText('输入设备管理器中的串口号')
        self.baud.setVisible(not is_ble)
        self.status.setText('蓝牙按地址连接；首次可粘贴已有面板扫描到的地址。' if is_ble
                            else '输入 CH343 的 COM 号。USB 固件选 460800，蓝牙固件接 USB 线时选 115200。')

    def toggle_link(self):
        if self.cancel:
            self.cancel.set()
            self.toggle.setEnabled(False)
            self.status.setText('正在取消或关闭连接…')
            return
        mode, endpoint = self.mode.currentText(), self.endpoint.text().strip()
        if mode == BLE:
            try:
                endpoint = device_address(endpoint)
            except ValueError as error:
                self.status.setText(str(error))
                return
        elif not endpoint:
            self.status.setText('请输入 COM 号。')
            return
        self.cancel = threading.Event()
        self.events = queue.SimpleQueue()
        self.samples.clear()
        self.last_ack = 0.0
        self.opened = False
        for value, age in self.rows.values():
            value.setText('—')
            age.setText('未收到')
        self.status.setText('正在打开 ' + endpoint)
        self.toggle.setText('取消连接')
        for widget in (self.mode, self.endpoint, self.baud):
            widget.setEnabled(False)
        threading.Thread(target=poll_board, args=(mode, endpoint, int(self.baud.currentText()),
                         self.cancel, self.events), daemon=True).start()

    def refresh(self):
        while not self.events.empty():
            kind, data = self.events.get()
            if kind == 'closed':
                self.opened = False
                if self.cancel and self.cancel.is_set():
                    self.status.setText('已断开')
                self.cancel = None
                self.toggle.setText('连接')
                for widget in (self.mode, self.endpoint, self.baud, self.toggle):
                    widget.setEnabled(True)
            elif kind == 'error':
                self.status.setText(data)
            elif self.cancel and not self.cancel.is_set():
                if kind == 'open':
                    self.opened = True
                    self.toggle.setText('断开')
                    mode = self.mode.currentText()
                    self.settings.setValue('mode', mode)
                    self.settings.setValue('baud', self.baud.currentText())
                    self.settings.setValue('ble_address' if mode == BLE else 'port', self.endpoint.text().strip())
                elif kind == 'ack':
                    self.last_ack = data
                elif kind == 'value':
                    field, reading, stamp = data
                    self.samples[field] = stamp
                    desc = ''
                    if field == 2029:
                        desc = KINDS.get(reading, '')
                    elif field == 2022:
                        desc = WAIT_REASONS.get(reading, '')
                    elif field == 2016 and 1 <= reading <= len(STATIONS) and reading.is_integer():
                        desc = STATIONS[int(reading) - 1]
                    self.rows[field][0].setText(f'{reading:.0f}  {desc}'.rstrip())
        now = time.monotonic()
        connected = self.opened and self.cancel and not self.cancel.is_set()
        live = 0
        for field, stamp in self.samples.items():
            age_s = now - stamp
            fresh = connected and age_s < STALE_AFTER
            live += bool(fresh)
            self.rows[field][1].setText(f'{age_s:.1f} s 前' if fresh else f'旧值 {age_s:.0f} s')
        if connected:
            ping = '未收到 ACK' if not self.last_ack else f'上次 ACK 距今 {now-self.last_ack:.1f} s'
            self.status.setText(f'{ping}   ·   近 {STALE_AFTER:.0f} 秒回读 {live}/{len(FIELDS)} 项')

    def closeEvent(self, event):
        if self.cancel:
            self.cancel.set()
        super().closeEvent(event)


if __name__ == '__main__':
    app = W.QApplication(sys.argv)
    panel = QuickWatch()
    panel.show()
    sys.exit(app.exec_())
