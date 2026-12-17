"""独立视觉协议伙伴：只按响应推进，暴露双方等待，保留旧路线坐标。"""
import csv
import json
from pathlib import Path
import struct
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'pid_tuner'))
from simulation.runtime import Engine
from simulation.vision_replay import VisionReplay
from route_checks import check_route


def write(e, name, value):
    e.set(name, value)
    e.tick(.005)


def start(e):
    e.set('field_warn_only',0)
    e.apply_route(json.loads((ROOT/'pid_tuner/center_lines_initial.json').read_text(encoding='utf-8')))
    write(e, 'mis_skip_vision', 0)
    write(e, 'mis_auto_nav', 1)
    e.sim_fault(5, 1)


def until(e, condition, seconds=60):
    for _ in range(int(seconds/.05)):
        e.tick(.05)
        if condition():
            return
    raise AssertionError((e.data['peer'], {n:e.get(n) for n in
        ['mis_station','mis_phase','mis_wait','mis_count','mis_nav_point','nav_fault','act_kind','act_step']}))


old = json.loads((ROOT/'pid_tuner/september_route.json').read_text(encoding='utf-8'))
assert not check_route(old), 'Saved map geometry must not reject historical routes'
e = Engine()
try:
    for i, p in enumerate(old['points']):
        assert max(abs(a-b) for a, b in zip(e.data['routes'][i][:3], p['target'])) < .001
finally:
    e.close()
print('PASS: September1 original coordinates are defaults; map markers are display-only, never clip targets')

e = Engine()
try:
    start(e)
    until(e, lambda: e.data['peer'][2] == 1)
    assert e.data['peer'][5] == 4 and e.data['peer'][4] == 1  # color4, tray1
    e.sim_fault(8, 0)
    e.tick(2)
    assert e.get('mis_count') == 0 and max(map(abs, e.data['wheels'])) < 1
    e.sim_fault(8, 1)
    e.sim_fault(9, 0)
    e.tick(1)
    assert e.get('mis_count') == 0 and e.data['peer'][3] == 0
    e.sim_fault(9, 1)
    until(e, lambda: e.data['peer'][2] == 4)
    assert e.data['peer'][6] == 1 and e.data['peer'][4] == 3  # ground ring1 maps back to tray3
    until(e, lambda: e.data['peer'][0] == 3, 300)
    assert e.sim_count(0) == 8 and e.sim_count(1) == 24
    assert e.data['peer'][8:10] == [8, 24] and e.get('mis_phase') == 3
    write(e, 'mis_reset', 1)
    e.tick(1)
    assert e.data['peer'][1] == 1 and e.data['peer'][8:10] == [0, 0]
finally:
    e.close()
print('PASS: independent 8-station/24-piece handshake; ordered colors, ring/tray mapping, window/static gates and restart')

e = Engine()
try:
    start(e)
    until(e, lambda: e.data['peer'][2] == 1)
    e.sim_fault(7, 0)
    until(e, lambda: e.get('mis_count') == 1)
    e.tick(2)
    assert e.data['peer'][3] == 0 and e.get('mis_wait') == 9
    assert e.data['peer'][9] == 0 and e.sim_count(1) == 1
    e.sim_fault(7, 1)
    e.tick(1)
    assert e.data['peer'][3] == 0  # Link recovery cannot magically re-deliver lost43.
    write(e, 'test_send_resp', 3)
    until(e, lambda: e.data['peer'][3] == 1)
finally:
    e.close()
print('PASS: lost43 exposes peer waiting/current-slot duplicate; manual matching response resumes, no hidden count peeking')

e = Engine()
try:
    start(e)
    e.sim_fault(4, 0)
    e.tick(31)
    assert e.data['peer'][7] == 1 and e.data['peer'][1] == 2
    assert e.sim_count(0) == 0 and e.data['peer'][8] == 0 and e.get('mis_station') == 1
finally:
    e.close()
print('PASS: visual source30s timeout-continue reproduced; no forged39; two sides visibly disagree')

payload = struct.pack('<hhHf', 12, -50, 3, 0)
checksum = 0x33
for b in payload:
    checksum ^= b
frame = bytes([0x39, 0x33])+payload+bytes([checksum, 0xff])
e = Engine()
try:
    e.sim_fault(1, 0)
    write(e, 'mis_debug_action', 4)
    write(e, 'mis_debug_visual_start', 1)
    damaged = frame[:-2]+bytes([checksum ^ 1, 0xff])
    e.wire(damaged)
    e.tick(.005)
    assert e.get('act_kind') == 0 and e.get('vision_comm_rx.xor_error_count') == 1
    e.wire(frame[:5])
    e.tick(.005)
    assert e.get('act_kind') == 0
    e.wire(frame[5:])
    e.tick(.005)
    assert e.get('act_kind') == 4 and e.get('act_slot') == 3
    filename = Path(tempfile.mkdtemp(prefix='agv-visual-replay-'))/'vision.csv'
    with filename.open('w', encoding='utf-8-sig', newline='') as f:
        out = csv.DictWriter(f, fieldnames=['rx_us', 'frame_hex'])
        out.writeheader()
        for stamp in (100, 35100):
            out.writerow(dict(rx_us=stamp, frame_hex=frame.hex()))
    replay = VisionReplay(filename)
    replay.tick(e, .02)
    assert replay.index == 1
    replay.tick(e, .02)
    assert replay.finished
finally:
    e.close()
print('PASS: original14B serial parser accepts fragmented payload; timestamped recorded-frame replay')
