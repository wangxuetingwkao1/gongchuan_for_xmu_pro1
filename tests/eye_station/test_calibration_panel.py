"""Exercise GUI, parser, CSV and serial worker without opening a hardware port."""
import csv
import importlib.util
import io
import math
from pathlib import Path
import tempfile
import tkinter as tk
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


panel = module('cal_panel', ROOT/'tools/calibration/mechanism_calibration_panel.py')
analysis = module('cal_analysis', ROOT/'tools/calibration/analyze_capture.py')
line = 'MCAL,1,100000,1,1,2,5,4.8,600,580,0,0,100,-200,nan,1,150,0,1'
data = panel.parse_sample(line)
assert data['axis'] == 1 and data['feedback_current_raw'] == -200
assert math.isnan(data['temperature_c'])
assert panel.parse_sample('ACK') is None
for bad in ['MCAL,1,2', line.replace('MCAL,1,', 'MCAL,2,'), line.replace(',4.8,', ',nan,')]:
    try:
        panel.parse_sample(bad)
        raise AssertionError('bad sample accepted')
    except ValueError:
        pass

transport = panel.Transport()


class FakeSerial:
    def __init__(self, *args, **kwargs):
        self.writes = []
        speed_line = line.replace('MCAL,1,100000,1,1,2,', 'MCAL,1,100000,2,7,1,')
        self.input = bytearray(('ACK\nOK CAL 0\nMCMODE,1,0\n'+line+'\nMCMODE,2,1\n'+speed_line+'\n').encode())
        self.closed = False

    @property
    def in_waiting(self):
        return min(17, len(self.input))

    def read(self, size):
        result = bytes(self.input[:size])
        del self.input[:size]
        if not self.input:
            transport.stop.set()
        return result

    def write(self, value):
        self.writes.append(value)

    def close(self):
        self.closed = True


fake = FakeSerial()
with patch('serial.Serial', return_value=fake):
    transport.run('FAKE', 460800, 1)
assert fake.closed and fake.writes[-1] == b'H\n'
assert fake.writes[0] == b'P\nCT 1\nQ 8330\n'
assert not any(b'MC ' in value or b'Q\n' in value for value in fake.writes)
events = list(transport.events.queue)
samples = [event[1][1] for event in events if event[0] == 'sample']
assert len(samples) == 2 and samples[0]['_mode']=='position' and samples[1]['_mode']=='speed' and samples[1]['axis']==7

window = tk.Tk()
window.withdraw()
with patch.object(panel.Panel, 'refresh'):
    ui = panel.Panel(window)
window.update_idletasks()
ui.csv_file = io.StringIO()
ui.writer = csv.writer(ui.csv_file)
ui.writer.writerow(['pc_time', 'load', 'note', 'test_mode']+panel.FIELDS)
ui.sample(1700000000, data)
raw = ui.csv_file.getvalue()
row = next(csv.DictReader(io.StringIO(raw)))
assert row['temperature_c'] == '' and row['feedback_current_raw'] == '-200.0'
assert '5.000' in ui.readout.get()
ui.axis.set(7);ui.select_axis();assert(ui.pid_base()==11104)
assert str(ui.pid_entries[4]['state'])=='disabled'
assert str(ui.relative_button['state'])=='disabled'
ui.board_values['8330']={'value':2}
ui.sample(1700000000, dict(data,axis=7))
assert 'CAN2 ID2' in ui.feedback_notice.get()
class Commands:
    def __init__(self): self.sent=[]
    def send(self,value): self.sent.append(value);return True
commands=Commands();ui.transport=commands;ui.read_pid()
assert commands.sent == ['Q 11104','Q 11105','Q 11106','Q 11107']
ui.latest=dict(data,axis=7,state=0);ui.sample_time=panel.time.monotonic()
ui.move_speed(1);ui.move_speed(-1)
assert commands.sent[-2:]==['MS 7 100 300','MS 7 -100 300']
ui.transport=None
ui.axis.set(3);ui.select_axis();assert(ui.pid_base()==8220)
assert str(ui.relative_button['state'])=='normal'
for i in range(240):
    ui.append(f'test {i}')
assert int(ui.log.index('end-1c').split('.')[0]) < 185
ui.csv_file = ui.writer = None
ui.latest = data
class ErrorTransport:
    events = panel.queue.Queue()
ErrorTransport.events.put(('error', 'GetOverlappedResult failed: permission denied'))
ui.transport=ErrorTransport()
ui.poll()
assert ui.latest is None and '串口已断开' in ui.status.get()
assert '无法判断CAN' in ui.feedback_notice.get()
ui.transport=None
window.destroy()
with tempfile.TemporaryDirectory() as folder:
    source = Path(folder)/'capture.csv'
    source.write_text(raw, encoding='utf-8-sig')
    output = analysis.analyze(source)
    result = next(csv.DictReader(output.open(encoding='utf-8-sig')))
    assert result['feedback_peak'] == '200.0' and result['command_peak'] == '100.0'
    assert result['settle_ms'] == '150.0'
print('PASS panel: real Tk construction, bounded log, fragmented ASCII RX, no motion/full-table on connect, CSV actual current + blank unsupported temperature, per-trial summary')
