"""真实Qt控件：两个面板、混合串口分包、UART4解析、CSV和有界显示。无硬件/动作发送。"""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
import csv
import struct
import sys
import tempfile
import time
from pathlib import Path
D = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(D / 'pid_tuner'))
from PyQt5 import QtWidgets as W, QtGui
import dbg_panel
import mission_panel
import action_tuner
from screen_uart4_panel import ScreenUart4Panel
app = W.QApplication([])
font_id = QtGui.QFontDatabase.addApplicationFont('C:/Windows/Fonts/msyh.ttc')
families = QtGui.QFontDatabase.applicationFontFamilies(font_id)
if families:
    app.setFont(QtGui.QFont(families[0], 10))
T = Path(tempfile.mkdtemp(prefix='agv-screen-ui-'))
panel = ScreenUart4Panel(log_directory=T)
panel.start_session()
raw = 'US4 1 100000 1 0 0 3 A5015A 3 0 0'
parsed = 'US4 2 100010 2 1 1 0 - 3 0 0'
handled = 'US4 3 105000 3 1 1 0 - 3 0 0'
status = 'US4S 1 500000 3 1 0 0 0 1 1'
for line in (raw, parsed, handled, status):
    assert panel.on_wire(line)
panel.render()
assert 'A5 01 5A' in panel.view.toPlainText()
assert '启动已接受' in panel.view.toPlainText()
assert 'RX 3字节' in panel.summary.text()
assert len(panel.rows) == 4 and panel.gaps == 0
assert not panel.on_wire(handled)  # duplicate seq is not written twice
assert len(panel.rows) == 4
# Summary every 500ms does not flood the file when counters stay unchanged.
assert panel.on_wire(status.replace('500000', '1000000')) and len(panel.rows) == 4
# Lost records and malformed input are explicit; invalid data does not change history.
assert panel.on_wire('US4 6 1100000 3 1 2 0 - 6 0 2') and panel.gaps == 2
for bad in ('US4 garbage', raw.replace('A5015A', 'A501'), raw.replace('A5015A', 'GGGGGG'),
            raw.replace(' 1 0 0 3 ', ' 8 0 0 3 '), 'US4S 2 0 0 0 0 0 0 0 0',
            'US4S 1 -1 0 0 0 0 0 0 0', 'US4 7 0 3 1 99 0 - 0 0 0'):
    assert not panel.on_wire(bad)
assert panel.parse_errors == 7
panel.flush_file()
with panel.path.open(encoding='utf-8-sig', newline='') as f:
    rows = list(csv.reader(f))
assert len(rows) == 6 and rows[1][6] == 'A5 01 5A' and rows[1][-1] == raw
# Pause only freezes display. Logging and bounded capture continue.
panel.render()
before = panel.view.toPlainText()
panel.pause.setChecked(True)
for seq in range(7, 1507):
    assert panel.on_wire('US4 %d %d 1 0 0 1 FF 1500 0 2' % (seq, seq * 1000))
panel.render()
assert panel.view.toPlainText() == before and len(panel.rows) == 1000 and len(panel.pending) == 1000
panel.pause.setChecked(False)
panel.render()
assert panel.view.document().blockCount() <= 1000 and not panel.pending
panel.flush_file()
old_path = panel.path
with old_path.open(encoding='utf-8-sig') as f:
    assert len(list(csv.reader(f))) == 1506
panel.clear_view()
assert not panel.rows and not panel.view.toPlainText() and old_path.exists()
panel.start_session()
assert panel.gaps == 0 and panel.file is None
panel.on_wire('US4S 1 500000 0 0 0 0 0 0 0')
assert panel.path != old_path
panel.close_files()
# Real shared serial decoder recognizes US4/US4S amid JustFloat at every chunk size.
wire = (raw + '\n' + parsed + '\n').encode() + struct.pack('<12f', *([1.5] * 12)) + dbg_panel.TAIL + (status + '\n').encode()
for size in (1, 2, 3, 7, 19, len(wire)):
    link = dbg_panel.Link(None, 12)
    lines, frames = [], []
    link.got_line.connect(lines.append)
    link.got_frames.connect(frames.append)
    for i in range(0, len(wire), size):
        link.consume(wire[i:i+size])
    assert lines == [raw, parsed, status], (size, lines)
    assert len(frames) == 1 and frames[0] == [1.5] * 12
# Configure each real window: same passive page, no writes or motion.
ui = dbg_panel.Main()
ui.screen_uart4_panel.log_directory = T / 'host'
sent = []
class Link:
    def send(self, line): sent.append(line)
ui.link = Link()
mission_panel.configure_mission_window(ui)
assert ui.tabs.indexOf(ui.screen_uart4_panel) >= 0
assert ui.tabs.tabText(ui.tabs.indexOf(ui.screen_uart4_panel)) == '屏幕UART4记录'
ui.on_line(raw)
ui.on_line(status)
assert len(ui.screen_uart4_panel.rows) == 2
assert not sent
ui.link = None
ui.screen_uart4_panel.close_files()
ui.screen_uart4_panel.start_session()
action_tuner.configure_action_window(ui)
assert ui.tabs.count() == 3 and ui.tabs.indexOf(ui.screen_uart4_panel) >= 0
ui.on_line(raw)
ui.on_line(parsed)
ui.on_line(handled)
ui.on_line(status)
assert len(ui.screen_uart4_panel.rows) == 4
assert not sent
ui.tabs.setCurrentWidget(ui.screen_uart4_panel)
ui.resize(1450, 950)
ui.show()
app.processEvents()
ui.screen_uart4_panel.render()
ui.grab().save(str(T / 'screen_uart4.png'))
# Bounded processing prevents a screen log burst from freezing the GUI.
start = time.monotonic()
for seq in range(4, 1004):
    ui.on_line('US4 %d %d 1 0 0 3 A5015A 3000 0 0' % (seq, seq * 100000))
    if seq % 20 == 0:
        app.processEvents()
assert time.monotonic() - start < 3
ui.screen_uart4_panel.render()
assert len(ui.screen_uart4_panel.rows) == 1000
ui.close()
print('PASS: both windows; raw/parsed/handled logs; CSV; pause; 1000-row bound; binary/text split decoder; passive routing; GUI burst under3s')
print('Screenshot:', T / 'screen_uart4.png')
