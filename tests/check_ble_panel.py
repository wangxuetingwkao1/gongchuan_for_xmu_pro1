"""BLE连接、分包、取消和掉线的Qt集成验证；默认不需要实车。"""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
import asyncio
from pathlib import Path
import struct
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import patch, AsyncMock
from PyQt5 import QtCore, QtWidgets

D = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(D/'pid_tuner'))
import ble_transport as bt
import dbg_panel

ADDRESS = 'F8:E3:A1:49:B2:71'
app = QtWidgets.QApplication([])


def until(condition, seconds=5):
    end = time.monotonic()+seconds
    while not condition() and time.monotonic() < end:
        app.processEvents(); time.sleep(.002)
    assert condition(), 'condition timed out'


class Scanner:
    delay = .03

    @classmethod
    async def discover(cls, **kwargs):
        await asyncio.sleep(cls.delay)
        return {ADDRESS: (SimpleNamespace(name='HC-05', address=ADDRESS),
                          SimpleNamespace(local_name='HC-05', service_uuids=[], rssi=-60))}

    @classmethod
    async def find_device_by_address(cls, address, **kwargs):
        await asyncio.sleep(cls.delay)
        return SimpleNamespace(name='HC-05', address=address)


class Client:
    instances = []

    def __init__(self, device, disconnected_callback, **kwargs):
        self.disconnected_callback = disconnected_callback
        self.pair = kwargs['pair']
        self.services = SimpleNamespace(get_characteristic=lambda uuid: SimpleNamespace(properties=['write', 'notify']))
        self.is_connected = False
        self.writes = []; self.commands = []; self.buffer = bytearray()
        self.fail = False; self.delay = .003; self.notify = None
        self.sending = threading.Event()
        self.instances.append(self)

    async def connect(self):
        self.is_connected = True

    async def disconnect(self):
        self.is_connected = False
        self.disconnected_callback(self)

    async def start_notify(self, channel, callback):
        self.notify = callback

    async def write_gatt_char(self, channel, data, **kwargs):
        self.sending.set()
        await asyncio.sleep(self.delay)
        if self.fail: raise IOError('simulated radio loss')
        assert len(data) <= 20
        self.writes.append(bytes(data)); self.buffer.extend(data)
        while b'\n' in self.buffer:
            line, _, remaining = self.buffer.partition(b'\n'); self.buffer = bytearray(remaining)
            command = line.decode('ascii'); self.commands.append(command)
            if command == 'P':
                # 二进制/文字交错、任意分包均经过实际Link解析。
                reply = b'ACK\n'+struct.pack('<3f', 11, 22, 33)+dbg_panel.TAIL
                for n in range(0, len(reply), 7): self.notify(None, reply[n:n+7])
            elif command == 'H': self.notify(None, b'OK H\n')


gaps = []; last = [time.monotonic()]
def tick():
    now = time.monotonic(); gaps.append(now-last[0]); last[0] = now
timer = QtCore.QTimer(); timer.timeout.connect(tick)

with patch.object(QtCore, 'QSettings') as settings, \
     patch.object(bt, '_bleak', return_value=(Client, Scanner)), \
     patch.object(bt, 'find_windows_paired_device', new_callable=AsyncMock, return_value=None) as pairing:
    settings.return_value.value.return_value = ''
    ui = dbg_panel.Main(); ui.chk_quiet.setChecked(True)
    last[0] = time.monotonic(); timer.start(5)
    ui.cmb_transport.setCurrentIndex(2)
    until(lambda: not ui.scanning and ui.cmb_port.findData(ADDRESS) >= 0)
    assert ui.bluetooth_mode() and ui.ble_mode()
    assert not ui.cmb_baud.isEnabled() and ui.cmb_baud.currentText() == '115200'
    ui.toggle(); until(lambda: ui.link is not None)
    pairing.assert_not_awaited()
    assert not ui.cmb_transport.isEnabled() and 'BLE' in ui.lbl.text()
    client = Client.instances[-1]
    assert client.pair == (sys.platform == 'win32')
    ui.send('P'); until(lambda: any('ACK' in s for s in ui.log_lines))
    until(lambda: ui.nframes == 1)
    assert ui.link.nchan == 3
    # 参数表已在接收时，ACK也必须终止握手重试，不能误报“没有ACK”。
    before = client.commands[:]
    ui.handshake_wait_ack = True; ui.q_loading = True
    ui.on_line('ACK'); ui._ack_check(ui.handshake_generation, 0)
    assert not ui.handshake_wait_ack and client.commands == before
    ui.q_loading = False
    long_command = 'B '+','.join(str(i) for i in range(2000, 2044))
    ui.send(long_command); until(lambda: long_command in client.commands)
    assert len(client.writes) > 10, 'long command was not split into ATT packets'
    ui.send('H'); until(lambda: 'H' in client.commands)

    # 断线只能提示，不自动H、不自动重连、不重发旧动作。
    before = client.commands[:]
    old, reader = ui.ser, ui.link
    old._loop.call_soon_threadsafe(old._disconnected, client)
    until(lambda: ui.link is None)
    assert client.commands == before
    assert ui.btn_conn.text() == '连接' and not reader.send('P') and not reader.tx_queue
    until(lambda: not old._thread.is_alive() and not reader.isRunning())
    assert sum('SERIAL RX ERROR:' in s for s in ui.log_lines) == 1
    assert not any('SERIAL TX ERROR:' in s for s in ui.log_lines)
    assert not ui.btn_rst.isEnabled()
    with patch('subprocess.run') as reset, patch.object(dbg_panel.serial, 'Serial') as serial_open:
        ui.reset_board()
        assert not reset.called and not serial_open.called

    # 人工重连后遇到5秒慢写，断开不能等写超时，也不能遗留运行中的QThread。
    ui.toggle(); until(lambda: ui.link is not None)
    client = Client.instances[-1]; client.delay = 5; client.sending.clear()
    ui.send('P'); until(client.sending.is_set)
    old = ui.ser; reader = ui.link
    started = time.monotonic(); ui.toggle()
    assert time.monotonic()-started < .15
    until(lambda: not old._thread.is_alive() and not reader.isRunning())
    ui.close(); app.processEvents()
    timer.stop()

    # 扫描仍在等待时切回USB，迟到的扫描不能污染COM列表。
    Scanner.delay = .2
    ui = dbg_panel.Main(); last[0] = time.monotonic(); timer.start(5)
    ui.cmb_transport.setCurrentIndex(2)
    until(lambda: ui.scanning)
    ui.cmb_transport.setCurrentIndex(0)
    until(lambda: time.monotonic()-last[0] < .02)
    end = time.monotonic()+.3
    while time.monotonic() < end: app.processEvents(); time.sleep(.002)
    assert not ui.ble_mode() and ui.cmb_port.findData(ADDRESS) < 0

    # 连接中取消后，后台对象必须退出；不能悄悄挂上新连接。
    ui.cmb_transport.setCurrentIndex(2)
    until(lambda: not ui.scanning and ui.cmb_port.findData(ADDRESS) >= 0)
    ui.toggle(); assert ui.connecting
    ui.toggle(); assert not ui.connecting
    end = time.monotonic()+.4
    while time.monotonic() < end: app.processEvents(); time.sleep(.002)
    assert ui.link is None and ui.ser is None
    ui.close(); app.processEvents()

    timer.stop()  # 以下单测直接构造传输对象，不经过面板后台打开线程。
    paired_device = SimpleNamespace(name='HC-05', address=ADDRESS)
    pairing.return_value = paired_device
    with patch.object(Scanner, 'discover', new_callable=AsyncMock, return_value={}):
        assert bt.scan_devices(prior_address=ADDRESS) == [('HC-05', ADDRESS, None, paired_device)]
    with patch.object(Scanner, 'find_device_by_address', new_callable=AsyncMock) as discover:
        async def rejected_notify(self, channel, callback):
            raise IOError('simulated CCCD rejection')
        with patch.object(Client, 'start_notify', rejected_notify):
            try:
                bt.BleSerial(ADDRESS)
            except IOError as error:
                assert '订阅FFE1回传失败：simulated CCCD rejection' in str(error)
            else:
                raise AssertionError('expected notification subscription failure')
        discover.assert_not_awaited()
    pairing.return_value = None
    # 发送中失败不重放；重连必须由用户发起。
    Scanner.delay = .01
    port = bt.BleSerial(ADDRESS)
    client = Client.instances[-1]; client.fail = True
    try: port.write(b'P\n'); raise AssertionError('expected failure')
    except IOError: pass
    assert not port.is_open and not client.writes
    try: port.write(b'H\n'); raise AssertionError('expected closed link')
    except IOError: pass
    until(lambda: not port._thread.is_alive())

    # 缓存溢出拒绝继续解析，防止把缺字节数据当成有效状态。
    port = bt.BleSerial(ADDRESS)
    port._notify(None, b'x'*(bt.RX_LIMIT+1))
    try: port.read(1); raise AssertionError('expected overflow failure')
    except IOError: pass
    port.close(); until(lambda: not port._thread.is_alive())

timer.stop()
assert max(gaps) < .15, max(gaps)
print('PASS: BLE scan/connect; real Link mixed frames; 20-byte packet splitting; cancel/stale scans; disconnect/no replay; bounded RX; max GUI gap %.3fs' % max(gaps))
