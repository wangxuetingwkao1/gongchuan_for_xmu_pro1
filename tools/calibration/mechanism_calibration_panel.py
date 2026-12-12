"""Dedicated collection panel: physical units, selected-axis ASCII telemetry, no full Q.

Tk is only touched on the main thread. C610 feedback current remains a raw CAN
value; PWM positions are software estimates and never presented as feedback.
"""
import csv
import json
import math
import queue
import re
import threading
import time
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

FIELDS = ('version board_us trial axis state target position target_rotor_deg '
          'rotor_deg target_rpm rpm command_current_raw feedback_current_raw '
          'temperature_c feedback_age_ms settle_ms result feedback_valid').split()
AXES = {1: '伸缩 ID6 · mm', 2: '升降 ID5 · mm', 3: '云台 ID7 · °',
        4: '料盘 软件角°', 5: '夹爪 软件角°',
        6: '左前（电调ID1）', 7: '右前（电调ID2）', 8: '右后（电调ID3）', 9: '左后（电调ID4）'}
STATES = {0: '保持/待命', 1: '运动中', 2: '已到位', 4: '人工停止，需重新进入',
          5: '调试链路超时，需重新进入', 6: '电机反馈断流，需重新进入',
          7: '动作超时，需重新进入'}
ROOT = Path(__file__).resolve().parents[2]


def parse_sample(line):
    if not line.startswith('MCAL,'):
        return None
    values = [float(v) for v in line[5:].split(',')]
    if len(values) != len(FIELDS) or values[0] != 1:
        raise ValueError('遥测版本或字段数不匹配')
    if any(not math.isfinite(values[i]) for i in (0, 1, 2, 3, 4, 5, 6, 15, 16, 17)):
        raise ValueError('必要字段非有限数')
    if values[3] not in AXES:
        raise ValueError('无效轴号')
    return dict(zip(FIELDS, values))


ERRORS = {1:'尚未允许操作或已停止：点“进入采集／恢复操作”',
          2:'上一个动作还在进行，请等待或点停止',
          3:'命令参数不符合要求',
          4:'所选电机CAN反馈不足3帧或超过100ms未更新，当前不能运动或重新设零',
          5:'目标超出允许位置、转速或预计行程范围'}


def motor_can_id(axis):
    return {1:6, 2:5, 3:7, 6:1, 7:2, 8:3, 9:4}.get(axis)


def describe_error(line):
    match = re.match(r'^ERR (MC|MS|CAL) (\d+)', line)
    if not match:
        return None
    return ERRORS.get(int(match.group(2)), '未知错误，请保留原始日志')


def preferred_ports(items):
    # Prefer the actual CH343, then other USB ports, then Bluetooth.
    return sorted(items, key=lambda p: (0 if 'CH343' in p.description.upper() or (p.vid==0x1A86 and p.pid==0x55D3)
                                       else 1 if p.vid is not None else 2, p.device))


class Transport:
    def __init__(self):
        self.events = queue.Queue(maxsize=1000)
        self.commands = queue.Queue(maxsize=100)
        self.stop = threading.Event()
        self.thread = None

    def send(self, command):
        if not self.thread or not self.thread.is_alive():
            return False
        try:
            if command == 'H':
                while True:
                    try:
                        self.commands.get_nowait()
                    except queue.Empty:
                        break
            self.commands.put_nowait(command)
            return True
        except queue.Full:
            return False

    def post(self, kind, value):
        # A full queue means GUI/logging cannot keep up. Stop and report the gap;
        # never silently discard samples from a calibration CSV.
        self.events.put_nowait((kind, value))

    def run(self, port, baud, axis):
        link = None
        try:
            import serial
            link = serial.Serial(port, baud, timeout=0.03, write_timeout=0.2)
            link.write(f'P\nCT {axis}\nQ 8330\n'.encode('ascii'))
            self.post('log', f'已打开 {port} @ {baud}；未下发运动')
            buffer = bytearray()
            heartbeat = 0
            last_command = 0
            mode_info = (None, 0)
            while not self.stop.is_set():
                now = time.monotonic()
                if now - heartbeat >= 0.2:
                    link.write(b'K\n')
                    heartbeat = now
                # The board consumes one command per 5ms loop. Incoming telemetry
                # can make reads nonblocking, so a per-loop batch limit is not pacing.
                if now-last_command >= 0.015:
                    try:
                        command = self.commands.get_nowait()
                    except queue.Empty:
                        command = None
                    if command is not None:
                        link.write((command+'\n').encode('ascii'))
                        self.post('log', '>> '+command)
                        last_command = now
                buffer.extend(link.read(min(link.in_waiting or 1, 4096)))
                while b'\n' in buffer:
                    raw, _, buffer = buffer.partition(b'\n')
                    line = raw.decode('ascii', errors='ignore').strip()
                    # Firmware may have been streaming binary before CT arrived.
                    start = line.find('MCAL,')
                    if start >= 0:
                        line = line[start:]
                    if line.startswith('MCMODE,'):
                        parts = line.split(',')
                        if len(parts) != 3 or int(parts[2]) not in (0, 1):
                            raise ValueError('速度测试模式信息异常')
                        mode_info = (int(parts[1]), int(parts[2]))
                        continue
                    sample = parse_sample(line)
                    if sample:
                        sample['_mode'] = 'speed' if mode_info == (int(sample['trial']), 1) else 'position'
                        self.post('sample', (time.time(), sample))
                    elif line.startswith(('ACK', 'OK ', 'ERR ', 'V ', 'DBGLINK')):
                        self.post('log', '<< ' + line)
                if len(buffer) > 8192:
                    raise RuntimeError('串口连续无换行；请核对固件和波特率')
        except Exception as exc:
            # Reserve an error slot even if telemetry filled the queue.
            while self.events.full():
                self.events.get_nowait()
            self.events.put_nowait(('error', '采集队列溢出，记录有缺口，已停止' if isinstance(exc, queue.Full) else str(exc)))
        finally:
            if link:
                try:
                    link.write(b'H\n')
                    link.close()
                except Exception:
                    pass
            self.stop.set()

    def connect(self, port, baud, axis):
        self.thread = threading.Thread(target=self.run, args=(port, baud, axis), daemon=True)
        self.thread.start()


class Panel:
    def __init__(self, window):
        self.window = window
        window.title('电机调试 · CAN状态与中文操作 · 采集副版')
        window.geometry(f'{min(1120, window.winfo_screenwidth()-80)}x{min(860, window.winfo_screenheight()-100)}')
        self.transport = None
        self.csv_file = self.writer = None
        self.board_values = {}
        self.csv_path = None
        self.latest = None
        self.sample_time = 0
        self.capture_axis = None
        self.port = tk.StringVar()
        self.baud = tk.StringVar(value='460800')
        self.axis = tk.IntVar(value=1)
        self.value = tk.StringVar(value='5')
        self.speed = tk.StringVar(value='100')
        self.speed_ms = tk.StringVar(value='300')
        self.load = tk.StringVar(value='空载')
        self.note = tk.StringVar()
        self.status = tk.StringVar(value='未连接')
        self.board_notice = tk.StringVar(value='串口未连接')
        self.feedback_notice = tk.StringVar(value='先选电机；CAN反馈在线后，才具备运动和位置保持条件')
        self.can_counts = tk.StringVar(value='七电机CAN累计反馈：点击右侧按钮读取')
        self.bus_notice = tk.StringVar(value='实际电机总线：未读（连接后自动读取）')
        self.readout = tk.StringVar(value='等待 MCAL 遥测；连接不会运动')
        # 竖向滚动容器：窗口不够高时可滚轮/右侧滚动条查看下方功能区。
        outer = ttk.Frame(window)
        outer.pack(fill='both', expand=True)
        canvas = tk.Canvas(outer, highlightthickness=0)
        vsb = ttk.Scrollbar(outer, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=vsb.set)
        vsb.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        body = ttk.Frame(canvas)
        body_id = canvas.create_window((0, 0), window=body, anchor='nw')
        body.bind('<Configure>', lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(body_id, width=e.width))
        def _on_wheel(event):
            if isinstance(event.widget, (tk.Text, ttk.Entry, ttk.Combobox)):
                return
            canvas.yview_scroll(int(-event.delta / 120), 'units')
        window.bind_all('<MouseWheel>', _on_wheel)
        self._scroll_canvas = canvas
        bar = ttk.Frame(body, padding=8)
        bar.pack(fill='x')
        self.ports = ttk.Combobox(bar, textvariable=self.port, width=16)
        self.ports.pack(side='left')
        ttk.Button(bar, text='刷新串口', command=self.refresh).pack(side='left')
        ttk.Combobox(bar, textvariable=self.baud, values=('460800', '115200'), width=10).pack(side='left')
        ttk.Button(bar, text='连接', command=self.connect).pack(side='left')
        ttk.Button(bar, text='断开', command=self.disconnect).pack(side='left')
        ttk.Label(bar, textvariable=self.status).pack(side='left', padx=12)
        ttk.Label(body, text='连接 → 选电机 → 确认CAN在线 → 进入采集 → 小步测试', foreground='#164b8a').pack(anchor='w', padx=10)
        ttk.Label(body, textvariable=self.board_notice).pack(anchor='w', padx=10)
        ttk.Label(body, textvariable=self.bus_notice).pack(anchor='w', padx=10)
        ttk.Label(body, textvariable=self.feedback_notice, foreground='#a12800', wraplength=1060).pack(anchor='w', padx=10)
        check = ttk.Frame(body, padding=(10, 2))
        check.pack(fill='x')
        ttk.Label(check, textvariable=self.can_counts).pack(side='left')
        ttk.Button(check, text='检查七电机CAN反馈', command=self.check_can).pack(side='right')
        ttk.Label(body, text='采集专版：底盘单轮测试请架空车轮；其余轮零速。机构按上电位置设0，首次只做小步。',
                  foreground='#a34000').pack(anchor='w', padx=10)
        axes = ttk.LabelFrame(body, text='1  选要测的电机（ID对应电调编号）', padding=8)
        axes.pack(fill='x', padx=10, pady=5)
        for index, (axis, name) in enumerate(AXES.items()):
            ttk.Radiobutton(axes, text=name, variable=self.axis, value=axis,
                            command=self.select_axis).grid(row=index//5, column=index%5, sticky='w', padx=4)
        actions = ttk.Frame(body, padding=8)
        actions.pack(fill='x')
        for text, command in [('进入采集／恢复操作', 'CE 1'), ('停止：机构保持／车轮零速', 'H'), ('退出采集', 'CE 0')]:
            ttk.Button(actions, text=text, command=lambda c=command: self.send(c)).pack(side='left', padx=4)
        ttk.Button(actions, text='当前位置重新设0（可选）', command=self.zero).pack(side='left', padx=4)
        ttk.Button(actions, text='把当前云台角记为作业角', command=lambda: self.send('CW')).pack(side='left', padx=4)
        move = ttk.LabelFrame(body, text='2  单次运动：伸缩/升降为毫米，云台为输出轴角度', padding=8)
        move.pack(fill='x', padx=10, pady=5)
        ttk.Entry(move, textvariable=self.value, width=14).pack(side='left')
        self.relative_button = ttk.Button(move, text='相对移动', command=lambda: self.move(1))
        self.relative_button.pack(side='left', padx=6)
        self.absolute_button = ttk.Button(move, text='绝对位置', command=lambda: self.move(0))
        self.absolute_button.pack(side='left')
        ttk.Label(move, text='闭环到位：位置窗口内＋低转速＋至少3次反馈、稳定50ms').pack(side='left', padx=10)
        speed_box = ttk.Frame(body, padding=(10, 0))
        speed_box.pack(fill='x', pady=3)
        ttk.Label(speed_box, text='独立速度环：转子rpm（正负按编码器）').pack(side='left')
        ttk.Entry(speed_box, textvariable=self.speed, width=8).pack(side='left')
        ttk.Label(speed_box, text='时长ms').pack(side='left', padx=4)
        ttk.Entry(speed_box, textvariable=self.speed_ms, width=8).pack(side='left')
        ttk.Button(speed_box, text='+转速测试', command=lambda: self.move_speed(1)).pack(side='left', padx=4)
        ttk.Button(speed_box, text='−转速测试', command=lambda: self.move_speed(-1)).pack(side='left')
        ttk.Label(body, textvariable=self.readout, font=('Consolas', 13), justify='left').pack(anchor='w', padx=12, pady=8)
        settings = ttk.LabelFrame(body, text='3  当前轴 PID（按需读取8项，不拉全表；写入只在RAM）', padding=8)
        settings.pack(fill='x', padx=10, pady=5)
        self.pid_vars = [tk.StringVar() for _ in range(8)]
        self.pid_entries = []
        names = ('速度P', '速度I', '速度D', '电流上限raw', '位置P', '位置I', '位置D', '转子转速上限rpm')
        for i, name in enumerate(names):
            ttk.Label(settings, text=name).grid(row=0, column=i)
            entry = ttk.Entry(settings, textvariable=self.pid_vars[i], width=12)
            entry.grid(row=1, column=i, padx=3)
            self.pid_entries.append(entry)
        ttk.Button(settings, text='读取当前轴PID', command=self.read_pid).grid(row=2, column=0, columnspan=2, pady=5)
        ttk.Button(settings, text='写入当前轴PID', command=self.write_pid).grid(row=2, column=2, columnspan=2)
        self.pending_pid = {}
        model = ttk.LabelFrame(body, text='4  标定值（按需读写；修改前先停止）', padding=8)
        model.pack(fill='x', padx=10, pady=5)
        self.model_ids = [11004, 11017, 11018, 11037, 8081, 8066, 8334]
        self.model_vars = [tk.StringVar() for _ in self.model_ids]
        for i, title in enumerate(('云台作业角°', '伸缩 mm/转子度', '升降 mm/转子度', '底盘测试rpm上限', '云台 转子度/输出度', '伸缩最大行程mm', '升降最大下降mm')):
            ttk.Label(model, text=title).grid(row=i//5, column=(i%5)*2)
            ttk.Entry(model, textvariable=self.model_vars[i], width=15).grid(row=i//5, column=(i%5)*2+1)
        ttk.Button(model, text='读标定值', command=lambda: [self.send(f'Q {i}') for i in self.model_ids]).grid(row=2, column=0, columnspan=2)
        ttk.Button(model, text='写标定值', command=self.write_model).grid(row=2, column=2, columnspan=2)
        record = ttk.LabelFrame(body, text='5  CSV采集：先开始记录，再发一次运动；每条遥测直接落盘', padding=8)
        record.pack(fill='x', padx=10, pady=5)
        ttk.Combobox(record, textvariable=self.load, values=('空载', '带载'), width=8).pack(side='left')
        ttk.Label(record, text='备注/实测距离').pack(side='left', padx=5)
        ttk.Entry(record, textvariable=self.note, width=32).pack(side='left')
        ttk.Button(record, text='开始CSV', command=self.start_csv).pack(side='left', padx=5)
        ttk.Button(record, text='结束CSV', command=self.stop_csv).pack(side='left')
        ttk.Button(record, text='生成试次汇总', command=self.summarize).pack(side='left', padx=5)
        seg = ttk.LabelFrame(body, text='6  分段PID（三轴共用；云台deg，伸缩升降mm；写入只在RAM）', padding=8)
        seg.pack(fill='x', padx=10, pady=5)
        self.seg_ids = [11116, 11117, 11118, 11119]
        self.seg_vars = [tk.StringVar() for _ in self.seg_ids]
        for i, title in enumerate(('近阈值', '中阈值', '近段P倍率', '中段P倍率')):
            ttk.Label(seg, text=title).grid(row=i//5, column=(i%5)*2)
            ttk.Entry(seg, textvariable=self.seg_vars[i], width=12).grid(row=i//5, column=(i%5)*2+1)
        ttk.Button(seg, text='读分段参数', command=lambda: [self.send(f'Q {i}') for i in self.seg_ids]).grid(row=1, column=0, columnspan=2)
        ttk.Button(seg, text='写分段参数', command=self.write_seg).grid(row=1, column=2, columnspan=2)
        self.log = tk.Text(body, height=9, wrap='word')
        self.log.pack(fill='x', padx=10, pady=8)
        self.refresh()
        window.protocol('WM_DELETE_WINDOW', self.close)
        window.after(30, self.poll)

    def refresh(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in preferred_ports(list_ports.comports())]
            self.ports['values'] = ports
            if ports and self.port.get() not in ports:
                self.port.set(ports[0])
        except ImportError:
            self.status.set('缺少pyserial；请看启动说明')

    def append(self, text):
        self.log.insert('end', text + '\n')
        if int(self.log.index('end-1c').split('.')[0]) > 180:
            self.log.delete('1.0', '40.0')
        self.log.see('end')

    def connect(self):
        if self.transport and self.transport.thread and self.transport.thread.is_alive():
            return
        self.transport = Transport()
        self.board_values.clear()
        self.bus_notice.set('实际电机总线：等待读取')
        self.can_counts.set('七电机反馈计数：未读')
        self.latest = None
        self.sample_time = 0
        self.transport.connect(self.port.get(), int(self.baud.get()), self.axis.get())
        self.status.set('等待板端遥测')
        self.board_notice.set('正在打开串口；收到板端应答后确认通信成功')

    def send(self, command):
        if not self.transport or not self.transport.send(command):
            self.append('命令未发送：串口未连接或发送队列满')

    def check_can(self):
        self.append('检查所选总线：底盘左前1/右前2/右后3/左后4、升降ID5、伸缩ID6、云台ID7；累计计数需连续读取看是否增长')
        for ident in (8330, 8326, 8327, 8328, 8329, 8244, 8245, 8246):
            self.send(f'Q {ident}')

    def update_can_counts(self):
        names = tuple((8325+i, f'轮{i}') for i in range(1,5)) + ((8244, '升降5'), (8245, '伸缩6'), (8246, '云台7'))
        parts = []
        for ident, title in names:
            entry = self.board_values.get(str(ident))
            if entry is None:
                parts.append(title+'：未读')
            else:
                count = int(entry['value'])
                parts.append(f'{title}：{count}帧'+('（未收到）' if count==0 else ''))
        self.can_counts.set('  |  '.join(parts))

    def select_axis(self):
        self.latest = None
        wheel = self.axis.get() >= 6
        for button in (self.relative_button, self.absolute_button):
            button.configure(state='disabled' if wheel else 'normal')
        self.feedback_notice.set('底盘单轮请用下方 +/−转速测试；不需要全场定位' if wheel else '正在切换电机，等待所选电机的CAN状态')
        self.pending_pid.clear()
        for i, var in enumerate(self.pid_vars):
            var.set('')
            self.pid_entries[i].configure(state='disabled' if self.axis.get()>=6 and i>=4 else 'normal')
        self.send(f'CT {self.axis.get()}')

    def zero(self):
        # Startup is already zeroed; manual zero is optional, never a power switch.
        if self.axis.get() > 3:
            self.append('料盘/夹爪无真实角度反馈，底盘单轮不需要位置设零')
            return
        if messagebox.askyesno('人工设零', '确认机构已到你确定的机械零位且停止？此操作不自动回零。'):
            self.send(f'CZ {self.axis.get()}')

    def move(self, relative):
        if self.axis.get() >= 6:
            messagebox.showinfo('底盘单轮', '底盘轮使用下面的正/负转速测试，不使用机构位置命令。')
            return
        try:
            value = float(self.value.get())
            if not math.isfinite(value):
                raise ValueError()
            if not self.latest or time.monotonic()-self.sample_time > 0.5:
                raise ValueError('尚无新鲜遥测')
            if int(self.latest['axis']) != self.axis.get():
                raise ValueError('请等所选轴遥测出现后再移动')
            if motor_can_id(self.axis.get()) is not None and self.latest['feedback_valid']!=1:
                raise ValueError('所选电机CAN不在线。先检查反馈，不要反复移动或设零。')
            self.send(f'MC {self.axis.get()} {relative} {value:.6f}')
        except ValueError as exc:
            messagebox.showerror('不能移动', str(exc) or '请输入有效数值')

    def move_speed(self, direction):
        try:
            axis = self.axis.get()
            if axis in (4, 5):
                raise ValueError('PWM舵机使用位置角度命令，没有电机速度环')
            rpm = abs(float(self.speed.get()))
            duration = float(self.speed_ms.get())
            if not math.isfinite(rpm) or rpm < 1 or rpm > 10000 or rpm != int(rpm):
                raise ValueError('转子rpm填写1~10000的整数；板端另检查所选轴上限')
            if not math.isfinite(duration) or duration != int(duration) or not 20 <= duration <= 2000:
                raise ValueError('测试时长20~2000ms')
            if not self.latest or time.monotonic()-self.sample_time > 0.5 or int(self.latest['axis']) != axis:
                raise ValueError('请等待所选电机的新鲜遥测')
            if self.latest['feedback_valid']!=1:
                raise ValueError('所选电机CAN不在线，先检查电调供电、ID和CAN连接')
            self.send(f'MS {axis} {int(rpm)*direction} {int(duration)}')
        except ValueError as exc:
            messagebox.showerror('不能启动速度测试', str(exc))

    def pid_base(self):
        axis = self.axis.get()
        return 11100+(axis-6)*4 if axis>=6 else {1: 8228, 2: 8236, 3: 8220}.get(axis)

    def read_pid(self):
        base = self.pid_base()
        if base is None:
            return
        self.pending_pid = {base+i: var for i, var in enumerate(self.pid_vars[:4 if self.axis.get()>=6 else 8])}
        for ident in self.pending_pid:
            self.send(f'Q {ident}')

    def write_pid(self):
        base = self.pid_base()
        if base is None:
            return
        try:
            values = [float(v.get()) for v in self.pid_vars[:4 if self.axis.get()>=6 else 8]]
            if any(not math.isfinite(v) or v < 0 for v in values):
                raise ValueError('PID/电流必须为非负有限数')
            if self.latest and self.latest['state'] == 1:
                raise ValueError('先停止测试，再改PID')
            for i, value in enumerate(values):
                self.send(f'W {base+i} {value:.9f}')
            self.read_pid()
        except ValueError as exc:
            messagebox.showerror('参数无效', str(exc) or '先读取，再修改；电流刻度上限10000')

    def write_model(self):
        try:
            if self.latest and self.latest['state'] == 1:
                raise ValueError('先停止测试')
            values = [float(v.get()) for v in self.model_vars]
            if not all(math.isfinite(v) for v in values):
                raise ValueError('标定值必须是有限数')
            for ident, value in zip(self.model_ids, values):
                self.send(f'W {ident} {value:.9f}')
                self.send(f'Q {ident}')
        except ValueError as exc:
            messagebox.showerror('参数无效', str(exc))

    def write_seg(self):
        try:
            values = [float(v.get()) for v in self.seg_vars]
            if not all(math.isfinite(v) for v in values):
                raise ValueError('分段参数必须是有限数')
            if values[0] <= 0 or values[1] <= values[0]:
                raise ValueError('中阈值必须大于近阈值且都大于0')
            if values[2] < 0 or values[3] < 0:
                raise ValueError('倍率不能为负')
            for ident, value in zip(self.seg_ids, values):
                self.send(f'W {ident} {value:.6f}')
                self.send(f'Q {ident}')
        except ValueError as exc:
            messagebox.showerror('参数无效', str(exc))

    def start_csv(self):
        if self.csv_file:
            return
        folder = ROOT/'capture'
        folder.mkdir(exist_ok=True)
        name = filedialog.asksaveasfilename(initialdir=folder, initialfile=datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv', defaultextension='.csv')
        if not name:
            return
        self.csv_file = open(name, 'w', encoding='utf-8-sig', newline='')
        self.csv_path = Path(name)
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['pc_time', 'load', 'note', 'test_mode']+FIELDS)
        self.capture_axis = self.axis.get()
        self.read_pid()
        for ident in self.model_ids + [8081, 8082]:
            self.send(f'Q {ident}')
        self.append('开始记录 '+name)

    def stop_csv(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = self.writer = None
            if self.csv_path:
                metadata = {'firmware': 'CAL16 v1.2', 'load': self.load.get(), 'note': self.note.get(),
                            'last_board_reads': self.board_values,
                            'parameter_storage': 'RAM only; no flash save',
                            'units': 'linear mm; gimbal output deg; motor rpm; current raw CAN'}
                try:
                    self.csv_path.with_suffix('.meta.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')
                except OSError as exc:
                    self.append('元数据保存失败：'+str(exc))
            self.append('CSV已保存')

    def summarize(self):
        if self.csv_file:
            messagebox.showinfo('先结束采集', '结束CSV后再汇总，避免读到未完成试次。')
            return
        path = filedialog.askopenfilename(initialdir=ROOT/'capture', filetypes=[('采集CSV', '*.csv')])
        if path:
            try:
                from analyze_capture import analyze
                self.append('汇总已保存：'+str(analyze(path)))
            except (OSError, ValueError, KeyError) as exc:
                messagebox.showerror('汇总失败', str(exc))

    def sample(self, stamp, data):
        self.latest, self.sample_time = data, time.monotonic()
        axis = int(data['axis'])
        actual = '真实电机反馈' if axis <= 3 or axis>=6 else 'PWM软件角，没有角度反馈'
        mode = data.get('_mode', 'position')
        self.board_notice.set('串口已通：正在收到板端实时遥测')
        can_id = motor_can_id(axis)
        bus_entry = self.board_values.get('8330')
        bus = f"CAN{int(bus_entry['value'])}" if bus_entry else 'CAN（总线未读）'
        if can_id is None:
            self.feedback_notice.set('PWM舵机没有真实角度反馈，软件到位不代表实际到位')
        elif data['feedback_valid']==1:
            self.feedback_notice.set(f'{bus} ID{can_id}反馈在线，帧龄 {data["feedback_age_ms"]:.1f}ms；可进行小步测试')
        else:
            age = data['feedback_age_ms']
            detail = '还没收到反馈' if age<0 else f'反馈已过期：{age:.0f}ms前'
            self.feedback_notice.set(f'{bus} ID{can_id}不在线（{detail}）：当前不会驱动/保持该电机；先查电调供电、ID、CAN线')
        self.status.set('速度试次结束，已转回保持' if mode=='speed' and data['state']==2 else STATES.get(int(data['state']), '未知状态'))
        position_line = f"目标 {data['target']:.3f}  位置 {data['position']:.3f}  转子角 {data['rotor_deg']:.2f}"
        if axis >= 6:
            position_line = f"底盘CAN ID{axis-5}  转子累计角 {data['rotor_deg']:.2f}°（不使用位置目标）"
        timing = '限时速度测试，未统计速度到位时间' if mode=='speed' else f"到位 {data['settle_ms']:.0f}ms"
        self.readout.set(f"{AXES[axis]}  [{actual}]  {'独立速度环' if mode=='speed' else '零速保持' if axis>=6 else '位置双环'}  试次 {int(data['trial'])}\n"
                         f"{position_line}\n"
                         f"转速 {data['rpm']:.1f} / 目标 {data['target_rpm']:.1f} rpm  {timing}\n"
                         f"指令电流 {data['command_current_raw']:.0f}  CAN反馈电流 {data['feedback_current_raw']:.0f} raw\n"
                         f"反馈年龄 {data['feedback_age_ms']:.1f}ms  有效 {int(data['feedback_valid'])}  结果 {int(data['result'])}  温度：不支持")
        if self.writer:
            self.writer.writerow([datetime.fromtimestamp(stamp).isoformat(timespec='milliseconds'), self.load.get(), self.note.get(), mode]+[data[k] if math.isfinite(data[k]) else '' for k in FIELDS])
            self.csv_file.flush()

    def poll(self):
        if self.transport:
            for _ in range(120):
                try:
                    kind, value = self.transport.events.get_nowait()
                except queue.Empty:
                    break
                if kind == 'sample':
                    try:
                        self.sample(*value)
                    except OSError as exc:
                        self.send('H')
                        self.stop_csv()
                        self.append('CSV写入失败，已请求停止：'+str(exc))
                else:
                    self.append(value)
                    if value.startswith(('<< ACK','<< OK ','<< V ')):
                        self.board_notice.set('串口已通：板子已收到并回复命令；能否驱动请看CAN状态')
                    explanation = describe_error(value[3:]) if value.startswith('<< ') else None
                    if explanation:
                        self.append('原因：'+explanation)
                        self.feedback_notice.set(explanation)
                    if kind == 'error':
                        self.latest = None
                        self.sample_time = 0
                        self.status.set('串口已断开，请重新连接')
                        self.board_notice.set('串口读取失败：'+value)
                        self.feedback_notice.set('串口断开后无法判断CAN在线；旧数值已失效')
                        self.readout.set('没有当前板端数据；请重新连接后查看反馈')
                        self.stop_csv()
                    if value.startswith('<< V '):
                        parts = value.split()
                        try:
                            ident, number = int(parts[2]), float(parts[3])
                            self.board_values[str(ident)] = {'value': number, 'read_at': datetime.now().isoformat(timespec='seconds')}
                            if ident == 8330:
                                self.bus_notice.set(f'实际电机总线：CAN{int(number)}（固件编译选择，改 motor_bus.h 后重编重烧）')
                            if ident in (8326,8327,8328,8329,8244,8245,8246):
                                self.update_can_counts()
                                if number==0:
                                    self.append({8326:'左前ID1',8327:'右前ID2',8328:'右后ID3',8329:'左后ID4',8244:'升降ID5',8245:'伸缩ID6',8246:'云台ID7'}[ident]+'：累计反馈为0，还未收到此电调的CAN反馈')
                            if ident in self.pending_pid:
                                self.pending_pid[ident].set(str(number))
                            if ident in self.model_ids:
                                self.model_vars[self.model_ids.index(ident)].set(str(number))
                            if ident in self.seg_ids:
                                self.seg_vars[self.seg_ids.index(ident)].set(str(number))
                        except (ValueError, IndexError):
                            pass
                    if value == '<< OK WORK':
                        self.send('Q 11004')
        if self.latest and time.monotonic()-self.sample_time > 0.5:
            self.status.set('遥测已过期；不代表机构已停止')
            self.board_notice.set('超过0.5秒未收到实时遥测，先检查当前串口连接')
        self.window.after(30, self.poll)

    def disconnect(self):
        if self.transport:
            self.transport.stop.set()  # worker sends H before closing
        self.stop_csv()
        self.status.set('正在断开；板端链路超时仍保留位置闭环')

    def close(self):
        self.disconnect()
        self.window.destroy()


if __name__ == '__main__':
    app = tk.Tk()
    Panel(app)
    app.mainloop()
