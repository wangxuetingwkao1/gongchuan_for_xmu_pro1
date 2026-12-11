"""Real Qt: live coordinates, actual values, draft edits and serialized polling."""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
import csv
import math
import re
import random
import struct
import sys
import time
from pathlib import Path
from PyQt5 import QtWidgets

D = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(D / 'pid_tuner'))
import dbg_panel

app = QtWidgets.QApplication([])
ui = dbg_panel.Main()
ui.live_timer.stop()
ui.tmr.stop()
src = (D / 'USER/dbg_link.c').read_text(encoding='utf-8')
for m in re.finditer(r'(U8RW|U8RO|F32RW|F32RO|U32RO)\(\s*(\d+)\s*,[^\n]*', src):
    args = next(csv.reader([m[0][m[0].index('(') + 1:].rsplit(')', 1)[0]], skipinitialspace=True))
    ident, rw = int(args[0]), m[1].endswith('RW')
    ui.table[ident] = dict(id=ident, name=args[1], type='f32', unit='', min=0, max=2000,
                           rw=rw, scope='G' if args[1].startswith('grab_') else 'S', desc='')
names = ['loc_x', 'loc_y', 'loc_yaw', 'gyro_yaw', 'grab_test', 'p_st', 'st_st', 'back_st',
         'obj_cnt', 'ring_cnt', 'tray_tar', 'tray_servo.Servo_angle', 'lift.Now_Angle',
         'obj_cam.x', 'obj_cam.y', 'ring_off.x', 'ring_off.y', 'ring_yaw',
         'back_ext_mm', 'stack_sp_P', 'place_ext_mm',
         'ext.Out_Angle', 'ext.Now_Angle', 'ext.Now_Speed', 'ext.Out_Current', 'dbg_ext_dist_now',
         'lift.Out_Angle', 'lift.Now_Speed', 'lift.Out_Current', 'dbg_lift_dist_now']
for ident, name in enumerate(names, 100):
    ui.table[ident] = dict(id=ident, name=name, type='f32', unit='', min=0, max=2000,
                           rw=name.endswith('_mm') or name.endswith('_P'),
                           scope='G' if name.startswith('back_') else 'P' if name.startswith(('stack_', 'place_')) else 'V', desc='')

class Board:
    def __init__(self): self.sent = []
    def set_nchan(self, count): pass
    def send(self, command): self.sent.append(command)
    def reply(self, value=12.5):
        ident = ui.poll_pending
        assert ident is not None
        ui.on_line('V %d %.3f' % (ident, value))

board = Board()
ui.link = board
ui.fill_params()
ui.update_live_labels()
assert len(ui.sel) == 43
assert set(ui.over) <= {ui.id2name[i] for i in ui.sel}
assert len(('R ' + ','.join(map(str, ui.sel)) + '\n').encode('ascii')) < 256
assert 'X = --' in ui.live_pose.text() and '未收到' in ui.live_pose.text()
assert all(row.current_value is None for rows in ui.tab.values() for row in rows)

frame_values = dict(loc_x=123.4, loc_y=-567.8, loc_yaw=90, mis_loc_age_ms=10,
                    grab_test=2, p_st=0, st_st=0, back_st=0, act_kind=1, act_step=2,
                    mis_rx_code=0x33, mis_rx_slot=3, mis_rx_zone=2)
frame = [frame_values.get(ui.id2name[i], 0) for i in ui.sel]
ui.on_frames(frame)
ui.update_live_labels()
assert 'X = +123.4' in ui.live_pose.text() and 'Y = -567.8' in ui.live_pose.text()
assert '定位新鲜' in ui.live_pose.text() and '抓取步 2' in ui.live_state.text()
assert '0x33' in ui.live_state.text() and 'ID3' in ui.live_state.text()
for name in ('loc_x', 'loc_y', 'loc_yaw'):
    ui.value_times[name] = time.monotonic() - 2
ui.update_live_labels()
assert '回传中断' in ui.live_pose.text()
frame[ui.sel.index(next(i for i, n in ui.id2name.items() if n == 'mis_loc_age_ms'))] = 900
ui.on_frames(frame); ui.update_live_labels()
assert '全场定位已过期' in ui.live_pose.text()
stamp = ui.setup_panel.pose_timestamp
ui.on_frames(frame[:-1])
bad = list(frame); bad[0] = math.nan
ui.on_frames(bad)
assert ui.setup_panel.pose_timestamp == stamp

# Both telemetry and individual replies update the overview, including stale detection.
ui.tabs.setCurrentWidget(ui.wg_over)
assert set(ui.over) <= {ui.id2name[i] for i in ui.visible_parameters()}
lift_id = next(i for i, n in ui.id2name.items() if n == 'lift.Out_Current')
ui.on_line('V %d 1600' % lift_id)
assert ui.over['lift.Out_Current'][0].text() == '1600.000'
ui.value_times['lift.Out_Current'] = time.monotonic() - 2
ui.update_live_labels()
assert '已过期' in ui.over['lift.Out_Current'][0].text()
ui.on_frames(frame)
ui.update_live_labels()  # Telemetry paints on the UI refresh, not every packet.
assert '已过期' not in ui.over['lift.Out_Current'][0].text()

ident = next(i for i, it in ui.table.items() if it['name'] == 'grab_sp_P')
rows = ui.tab[ident]
ui.on_line('V %d 8.300' % ident)
assert all(r.current_value == 8.3 for r in rows)
rows[0].ed.textEdited.emit('19.5')
ui.on_line('V %d 8.900' % ident)
assert all(r.ed.text() == '19.5' and r.dirty for r in rows)
assert all(r.current_value == 8.9 and '8.9' in r.actual.text() for r in rows)
assert not any(r.ed.text() == '0.0' for rows in ui.tab.values() for r in rows if r.current_value is None)

ui.tabs.setCurrentWidget(ui.wg_grab)
ui.value_times.clear(); ui.poll_pending = None; board.sent.clear()
ui.poll_last_send = 0; ui.poll_live()
assert len(board.sent) == 1 and board.sent[0].startswith('Q ')
pending = ui.poll_pending
ui.poll_last_send = 0; ui.poll_live()
assert len(board.sent) == 1, 'A second request escaped before the first reply'
board.reply()
assert ui.poll_pending is None
ui.setup_panel.operation_busy = True
ui.poll_last_send = 0; ui.poll_live()
assert len(board.sent) == 1, 'Background query interrupted a setup transaction'
ui.setup_panel.operation_busy = False

# Every current-page parameter and visual detail is eventually read, with one Q in flight.
for _ in range(350):
    ui.poll_last_send = 0
    ui.poll_background_time = time.monotonic()
    ui.poll_live()
    if ui.poll_pending is not None: board.reply(42)
visible = set(ui.visible_parameters()) - set(ui.sel)
assert visible and all(ui.id2name[i] in ui.value_times for i in visible)
assert all(name in ui.value_times for name in ['obj_cam.x', 'obj_cam.y', 'ring_off.x', 'ring_off.y', 'ring_yaw'])
assert '码垛' in [ui.tabs.tabText(i) for i in range(ui.tabs.count())]

# Reread all must not skip values that were already cached before the request.
ui.read_all()
for _ in range(len(ui.table) + 20):
    ui.poll_last_send = 0; ui.poll_background_time = 0
    ui.poll_live()
    if ui.poll_pending is not None: board.reply(63)
assert not ui._qpending
assert all(name in ui.value_times for name in ui.id2name.values())

ui.link = None; ui.update_live_labels()
assert '已断联' in ui.live_pose.text()

# The real serial decoder must retain every binary frame with Q replies interleaved.
# Include CR/LF/text-prefix bytes inside a finite float, plus split UTF-8 table replies.
special = struct.unpack('<f', b'#\r\n?')[0]
expected_frames = [[float(i), special] + [float(i)] * 41 for i in range(1000)]
table_line = '#2230,grab_sp_P,f32,,0,2000,1,G,抓取速度环P'
wire = b''.join(struct.pack('<43f', *frame) + dbg_panel.TAIL +
                ((b'V 2230 8.300\n' + table_line.encode('utf-8') + b'\n') if i % 2 == 0 else b'')
                for i, frame in enumerate(expected_frames))
for seed in range(8):
    decoder = dbg_panel.Link(None, 43)
    frames, lines = [], []
    decoder.got_frames.connect(frames.append); decoder.got_line.connect(lines.append)
    rng, offset = random.Random(seed), 0
    while offset < len(wire):
        size = rng.randint(1, 223)
        decoder.consume(wire[offset:offset + size]); offset += size
    assert frames == expected_frames, (seed, len(frames))
    assert lines.count('V 2230 8.300') == 500
    assert lines.count(table_line) == 500
    assert decoder.buf == b''

# No Q/R flood before ACK; progress can take longer than the old fixed timeout.
board.sent.clear(); ui.link = board
ui._handshake()
generation = ui.handshake_generation
assert board.sent == ['P'] and ui.handshake_wait_ack
ui._ack_check(generation - 1, 0)
assert board.sent == ['P']
ui.on_line('ACK')
assert board.sent == ['P', 'Q'] and ui.q_loading and not ui.handshake_wait_ack
# Old residual rows/end markers cannot enable the panel before a fresh header.
ui.on_line('#1,old,f32,,0,0,0,M,old')
ui.on_line('OK Q')
assert ui.q_loading and not ui.parameters_loaded and not ui.table
ui.on_line('BEGIN Q 2')
ui.on_line('#2361,lift.can_current,f32,,0,0,0,M,CAN current')
ui.on_line('OK Q')
assert ui.q_loading and not ui.parameters_loaded, 'Half a parameter table was accepted'
ui.on_line('#2360,ext.can_current,f32,,0,0,0,M,CAN current')
ui.q_started = time.monotonic() - 3
ui._q_check(0, generation)
assert board.sent == ['P', 'Q'], 'Active table progress triggered an unnecessary retry'
ui.on_line('OK Q')
assert ui.got_q and ui.parameters_loaded and not ui.q_loading
assert board.sent[-1].startswith('R ')

# Reproduce the field log: automatic P times out, then manual P receives ACK.
board.sent.clear()
ui._handshake()
generation = ui.handshake_generation
ui._ack_check(generation, 0)
ui._ack_check(generation, 1)
ui._ack_check(generation, 2)
assert board.sent == ['P', 'P', 'P'] and not ui.handshake_wait_ack
assert not ui.parameters_loaded and not ui.q_loading
ui.send('P'); ui.on_line('ACK')
assert board.sent == ['P', 'P', 'P', 'P', 'Q'], 'ACK after timeout must recover parameter loading'
ui.on_line('ACK'); ui.send('P'); ui.on_line('ACK')
assert board.sent.count('Q') == 1, 'Repeated ACK restarted an active parameter dump'
ui.on_line('BEGIN Q 1')
ui.on_line('#2361,lift.can_current,f32,,0,0,0,M,CAN current')
ui.on_line('OK Q')
assert ui.parameters_loaded and not ui.q_loading
board.sent.clear(); ui.send('P'); ui.on_line('ACK')
assert board.sent == ['P'], 'Normal heartbeat must not reload an already loaded table'
# Board-side diagnostics work before ACK and survive fragmented binary/text input.
ui.parameters_loaded = False
ui.on_line('DL 200 0 0 0 0 0 0 0 0')
assert 'RX0字节' in ui.link_diagnostics['text']
ui.on_line('DL 400 2 1 0 0 0 0 1 10')
assert 'P处理1' in ui.link_diagnostics['text'] and ui.link_diagnostics['fields'][1] == 2
decoder = dbg_panel.Link(None, 1)
lines, frames = [], []
decoder.got_line.connect(lines.append); decoder.got_frames.connect(frames.append)
raw = struct.pack('<12f', *range(12)) + dbg_panel.TAIL
stream = b'DBGLINK READY v4\n' + raw + b'ACK\nBEGIN Q 2\nDL 400 2 1 0 0 0 0 1 10\n' + raw
for byte in stream: decoder.consume(bytes([byte]))
assert len(frames) == 2 and decoder.nraw_frames == 2
assert lines == ['DBGLINK READY v4', 'ACK', 'BEGIN Q 2', 'DL 400 2 1 0 0 0 0 1 10']
ui.link = None
ui.close(); app.processEvents()
print('PASS: actual XY/state header, GPS/link staleness, no fake zeros, live board values preserve drafts, one outstanding Q, setup priority, current-page/vision/all readback, stack tab, 8000 mixed-wire binary frames and8000 text replies without loss')
