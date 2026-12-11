"""重连从半行开始时仍可恢复ACK/Q；浮点中的换行不能被拆成文字。"""
import os
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
from pathlib import Path
import random
import struct
import sys
from PyQt5 import QtWidgets
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from dbg_panel import Link, TAIL

app = QtWidgets.QApplication([])
expected = ['ACK', 'BEGIN Q 1', '#9000,test,f32,,0,100,1,M,Example description', 'OK Q']
text = b' row from previous connection\n'+('\n'.join(expected)+'\n').encode('ascii')
frame = struct.pack('<12f', *range(12))+TAIL
for seed in range(50):
    decoder = Link(None, 12); lines = []; frames = []
    decoder.got_line.connect(lines.append); decoder.got_frames.connect(frames.append)
    wire = text+frame*2; rng = random.Random(seed); offset = 0
    while offset < len(wire):
        size = rng.randint(1, 27); decoder.consume(wire[offset:offset+size]); offset += size
    assert lines == expected, (seed, lines)
    assert frames == [list(range(12))]*2

# 构造有可打印文字、换行和ACK字样的真实浮点载荷；每次只给一个字节。
body = b'hello\nACK\n'+b'X'*(48-10)
wire = body+TAIL+b'ACK\n'+frame
decoder = Link(None, 12); lines = []; frames = []
decoder.got_line.connect(lines.append); decoder.got_frames.connect(frames.append)
for b in wire: decoder.consume(bytes([b]))
assert lines == ['ACK'], lines
assert len(frames) == 2 and struct.pack('<12f', *frames[0]) == body
print('PASS: 50 fragmented orphan-line reconnects recover ACK/table; printable binary newlines/ACK stay in frames')
