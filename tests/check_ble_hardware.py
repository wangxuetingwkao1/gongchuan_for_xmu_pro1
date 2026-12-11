"""实物BLE链路测试：CH343必须直连蓝牙模块，不能连接实车控制口。

用法：python tests/check_ble_hardware.py COM9 F8:E3:A1:49:B2:71
UART端模拟板端P/Q/R/V/波形回复；不驱动电机，不代替实车测试。
"""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
import json
from pathlib import Path
import struct
import sys
import threading
import time
import serial
from PyQt5 import QtCore, QtWidgets

D = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(D/'pid_tuner'))
import dbg_panel


def main():
    if len(sys.argv) != 3:
        raise SystemExit('需要CH343直连模块的COM和BLE地址；此测试不能接实车')
    port, address = sys.argv[1:]
    wired = serial.Serial(port=None, baudrate=115200, timeout=.01, write_timeout=.5)
    wired.dtr = False; wired.rts = False; wired.port = port; wired.open()
    ui = None; stop = threading.Event(); thread = None
    commands = []; board_error = []; selected = []; values = {}
    names = ['loc_x', 'loc_y', 'loc_yaw', 'gyro_yaw', 'mis_phase', 'mis_nav_point',
             'act_kind', 'act_step', 'ext.Now_Angle', 'lift.Now_Angle', 'mis_loc_age_ms',
             'mis_wait', 'dbg_transport_bt04']
    table = ['#%d,%s,f32,,0,10000,0,M,BLE link test' % (8000+i, name) for i, name in enumerate(names)]
    for i in range(len(names)): values[8000+i] = 100+i
    values[8012] = 1
    values[9000] = 0
    table.append('#9000,ble_link_test_value,f32,,0,100,1,M,Test partner RAM value')

    def reply(data):
        if isinstance(data, str): data = data.encode('ascii')
        # 按固件3200B/s预算限流，检验实际无线接收吞吐。
        for offset in range(0, len(data), 32):
            wired.write(data[offset:offset+32]); time.sleep(.01)

    def partner():
        buf = bytearray(); last = time.monotonic()
        try:
            while not stop.is_set():
                buf.extend(wired.read(2048))
                while b'\n' in buf:
                    raw, _, rest = buf.partition(b'\n'); buf = bytearray(rest)
                    cmd = raw.decode('ascii', 'replace').strip(); commands.append(cmd)
                    if cmd == 'P': reply('ACK\n')
                    elif cmd == 'Q': reply('BEGIN Q %d\n%s\nOK Q\n' % (len(table), '\n'.join(table)))
                    elif cmd.startswith('Q '):
                        ident = int(cmd.split()[1]); reply('V %d %g\n' % (ident, values.get(ident, 0)))
                    elif cmd.startswith('R '):
                        selected[:] = [int(s) for s in cmd[2:].split(',') if s]
                        reply('OK R\n')
                    elif cmd.startswith('B '): reply('OK B\n')
                    elif cmd.startswith('D '): reply('OK D\n')
                    elif cmd.startswith('W 9000 '):
                        values[9000] = float(cmd.split()[2]); reply('OK W\n')
                    elif cmd == 'H': reply('OK H\n')
                if selected and time.monotonic()-last >= .05:
                    reply(struct.pack('<%df' % len(selected), *(values[i] for i in selected))+dbg_panel.TAIL)
                    last = time.monotonic()
        except Exception as error: board_error.append(str(error))

    app = QtWidgets.QApplication([])
    gaps = []; previous = [time.monotonic()]
    def clock():
        now = time.monotonic(); gaps.append(now-previous[0]); previous[0] = now
    timer = QtCore.QTimer(); timer.timeout.connect(clock)
    def until(condition, seconds=30):
        deadline = time.monotonic()+seconds
        while not condition() and time.monotonic() < deadline:
            app.processEvents(); time.sleep(.002)
        if not condition():
            print('PANEL_LOG', '\n'.join(ui.log_lines[-20:]), flush=True)
            raise AssertionError('hardware test timed out')

    try:
        wired.write(b'AT+VERSION?\r\n'); time.sleep(.4)
        version = wired.read(1024)
        assert b'hc05V2.3_le' in version, '没有确认接在蓝牙模块，拒绝继续测试'
        thread = threading.Thread(target=partner, daemon=True); thread.start()
        ui = dbg_panel.Main(); ui.cmb_transport.setCurrentIndex(2)
        previous[0] = time.monotonic(); timer.start(5)
        until(lambda: not ui.scanning and ui.cmb_port.findData(address) >= 0)
        ui.cmb_port.setCurrentIndex(ui.cmb_port.findData(address))
        ui.toggle(); until(lambda: ui.link is not None)
        until(lambda: ui.parameters_loaded and ui.nframes >= 3)
        assert len(ui.sel) == 12 and len(ui.table) == len(table)
        assert ui.mission_values['loc_x'] == 100 and ui.setup_panel.pose_timestamp > time.monotonic()-2
        ui.send('W 9000 7'); until(lambda: values[9000] == 7)
        ui.send('Q 9000'); until(lambda: ui.mission_values.get('ble_link_test_value') == 7)
        ui.send('H'); until(lambda: any('OK H' in s for s in ui.log_lines))
        before = ui.nframes
        until(lambda: ui.nframes >= before+40, seconds=8)
        assert not board_error and max(gaps) < .2, (board_error, max(gaps))
        result = {'passed': True, 'address': address, 'uart': 115200, 'parameters': len(ui.table),
                  'fast_channels': len(ui.sel), 'frames': ui.nframes, 'max_gui_gap_s': max(gaps),
                  'heartbeat': 'P' in commands, 'test_value_readback': values[9000],
                  'manual_H': 'H' in commands, 'partner': 'emulated board on wired UART'}
        print(json.dumps(result, indent=2), flush=True)
    finally:
        timer.stop()
        if ui is not None:
            link = ui.link; radio = ui.ser
            ui.close(); app.processEvents()
            if link: link.wait(2000)
            if radio: radio._thread.join(5)
        stop.set()
        if thread: thread.join(2)
        wired.close()


if __name__ == '__main__':
    main()
