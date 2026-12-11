# -*- coding: utf-8 -*-
"""
AGV 伸缩机构 PID 调参上位机  (STM32F407 + RM M2006, 电机 ID6)

串口协议 (与 USER/pid_tune.c 对应):
    板子 -> PC : VOFA+ JustFloat, 每控制周期一帧
                 6 * float(小端) + 帧尾 00 00 80 7F
                 通道: 0=目标角度 1=编码器角度 2=目标速度 3=实际速度 4=电流指令 5=误差
    PC   -> 板子: ASCII, 以 \n 结尾
                 A kp ki kd   伸缩角度环PID
                 S kp ki kd   伸缩速度环PID
                 L kp ki kd   升降角度环PID
                 M kp ki kd   升降速度环PID
                 T <deg>      伸缩目标角度(绝对, 转子度)
                 U <deg>      升降目标角度
                 H            保持(目标锁当前角)
                 Z            复位PID状态
                 P            心跳

依赖: pip install -r requirements.txt
运行: python pid_tuner.py
"""
import csv
import os
import sys
import threading
import time
from collections import deque

# 本工程用 PyQt5。Anaconda 里常同时装有 PySide6, 若让 pyqtgraph 自己挑绑定,
# 可能挑到 PySide6, 与下面显式 import 的 PyQt5 混用, 就会报
# "QWidget: Must construct a QApplication before a QWidget"。
# 这里在导入 pyqtgraph 之前强制统一到 PyQt5。
os.environ["PYQTGRAPH_QT_LIB"] = "PyQt5"
os.environ["QT_API"] = "pyqt5"

try:
    import numpy as np
    import pyqtgraph as pg
    import serial
    from serial.tools import list_ports
    from PyQt5 import QtCore, QtWidgets
except Exception as e:  # pragma: no cover
    print("依赖缺失:", e)
    print("请先运行: pip install -r requirements.txt")
    sys.exit(1)

from pid_analysis import (TAIL, CH, STEP_THRESH, FrameTimeline,
                          is_protocol_reply, decode_justfloat,
                          analyze_step, analyze_drive_window, describe_response,
                          recommend_pid, suggest,
                          C_TAR_ANG, C_ACT_ANG, C_TAR_SPD,
                          C_ACT_SPD, C_CUR, C_ERR)

BAUD_DEFAULT = 460800
DEF_ANG = (25.0, 0.001, 0.3)   # 与 mechanism_control.c 初值一致(仅界面初值)
DEF_SPD = (8.3, 0.25, 0.38)
DISP_SECONDS = 8.0             # 曲线显示窗口(秒)
TARGET_LIMIT_DEG = 20000.0     # 与固件 PID_TUNE_TARGET_MIN/MAX 一致


class SerialThread(threading.Thread):
    """后台读串口, 解析 JustFloat 帧, 存环形缓冲。"""

    def __init__(self, ser, port, baud):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self._stop = threading.Event()
        self._ser = ser
        self.lock = threading.Lock()
        n = 40000
        self.t = deque(maxlen=n)
        self.ta = deque(maxlen=n)
        self.aa = deque(maxlen=n)
        self.ts = deque(maxlen=n)
        self.ass = deque(maxlen=n)
        self.cur = deque(maxlen=n)
        self.err = deque(maxlen=n)
        self.rx_frames = 0
        self.rx_bytes = 0
        self.tx_cmd = 0
        self.error = ""
        self.replies = deque(maxlen=100)  # 板子回的ASCII文本(OK/ACK/ERR)
        self._asc = bytearray()
        self.timeline = FrameTimeline()

    def _ascii_lines(self, data):
        """从原始字节里挑出可打印ASCII行(板子的OK/ACK/ERR回执)。"""
        out = []
        for b in data:
            if b == 10 or b == 13:
                if len(self._asc) >= 2:
                    line = bytes(self._asc).decode("ascii", "replace")
                    if is_protocol_reply(line):
                        out.append(line)
                self._asc.clear()
            elif 32 <= b < 127:
                if len(self._asc) < 128:
                    self._asc.append(b)
            else:
                self._asc.clear()
        return out

    def drain_replies(self):
        with self.lock:
            out = list(self.replies)
            self.replies.clear()
            return out

    def stop(self):
        self._stop.set()

    def send(self, text):
        try:
            if self._ser and self._ser.is_open:
                self._ser.write(text.encode("ascii", "ignore"))
                self.tx_cmd += 1
                return True
        except Exception as e:
            self.error = str(e)
        return False

    def run(self):
        # 串口已在主线程同步打开(见 toggle_conn); 这里只负责读
        if self._ser is None:
            self.error = "串口未打开"
            return
        acc = bytearray()
        while not self._stop.is_set():
            try:
                data = self._ser.read(8192)
            except Exception as e:
                self.error = str(e)
                break
            if not data:
                continue
            self.rx_bytes += len(data)
            with self.lock:
                for ln in self._ascii_lines(data):
                    self.replies.append(ln)
            acc += data
            frames = decode_justfloat(acc)
            if frames:
                with self.lock:
                    frame_times = self.timeline.take(len(frames))
                    for frame_t, vals in zip(frame_times, frames):
                        if len(vals) < CH:
                            continue
                        # 丢弃明显乱码帧(波特率不对时会解出离谱数值), 免得污染曲线/指标
                        if (not all(np.isfinite(v) for v in vals[:CH])
                                or abs(vals[C_TAR_ANG]) > 1e7
                                or abs(vals[C_ACT_ANG]) > 1e7
                                or abs(vals[C_ACT_SPD]) > 1e7
                                or abs(vals[C_CUR]) > 1e7):
                            continue
                        self.t.append(frame_t)
                        self.ta.append(vals[C_TAR_ANG])
                        self.aa.append(vals[C_ACT_ANG])
                        self.ts.append(vals[C_TAR_SPD])
                        self.ass.append(vals[C_ACT_SPD])
                        self.cur.append(vals[C_CUR])
                        self.err.append(vals[C_ERR])
                        self.rx_frames += 1
        try:
            if self._ser:
                self._ser.close()
        except Exception:
            pass

    def snapshot(self):
        with self.lock:
            return (list(self.t), list(self.ta), list(self.aa),
                    list(self.ts), list(self.ass), list(self.cur), list(self.err))

    def clear(self):
        with self.lock:
            for d in (self.t, self.ta, self.aa, self.ts, self.ass, self.cur, self.err):
                d.clear()
            self.timeline.reset()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("AGV 伸缩机构 PID 调参上位机 (ID6 / M2006)")
        self.resize(1180, 760)
        self.ser = None
        self.last_step = None
        self.last_recommendation = None
        self.last_recommended_step_t = None
        self.log_file = None
        self.log_writer = None
        self.log_last_t = None
        self.pending_commands = []
        self.auto_analyze = True
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)  # ~30Hz
        # 心跳: 每200ms发一次；固件启用看门狗后靠它判定上位机在线。
        self.hb_timer = QtCore.QTimer(self)
        self.hb_timer.timeout.connect(self._heartbeat)
        self.hb_timer.start(200)
        self.refresh_ports()

    def _heartbeat(self):
        if self.ser is not None:
            self.ser.send("K\n")

    def _on_motor_change(self, idx):
        """切换调试目标电机: 0=伸缩(ext) 1=升降(lift); 通知固件后遥测/命令都跟随。"""
        name = "升降" if idx == 1 else "伸缩"
        if self.ser is not None:
            self.cmd("C %d\n" % idx)
        self.append(">> 调试电机切换 → %s (C %d)" % (name, idx))

    # ---- 度 / 毫米 换算(协议始终用转子度) ----
    def _disp_scale(self):
        return float(self.sp_k.value()) if self.chk_mm.isChecked() else 1.0

    def _to_disp(self, arr):
        return np.asarray(arr, dtype=float) * self._disp_scale()

    def _disp_to_deg(self, v):
        if not self.chk_mm.isChecked():
            return float(v)
        k = float(self.sp_k.value())
        if abs(k) < 1e-9:
            return float(v)
        d = float(self.sp_dir.value())
        if d == 0.0:
            d = 1.0
        return float(v) / k * d

    def _on_unit_toggle(self):
        self._invalidate_recommendation()
        mm = self.chk_mm.isChecked()
        self.lbl_target.setText("目标距离(mm)" if mm else "目标角度(转子度)")
        self.plot_ang.setTitle("距离 (mm)" if mm else "角度 (转子度)")
        self.sp_target.setSingleStep(1.0 if mm else 10.0)
        limit = TARGET_LIMIT_DEG * (abs(float(self.sp_k.value())) if mm else 1.0)
        self.sp_target.setRange(-limit, limit)

    # ---------------- UI ----------------
    def _build(self):
        pg.setConfigOptions(antialias=False, background="#101418", foreground="#d0d0d0")
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QHBoxLayout(central)

        left = QtWidgets.QVBoxLayout()
        right = QtWidgets.QVBoxLayout()
        root.addLayout(left, 3)
        root.addLayout(right, 1)

        # 连接栏
        conn = QtWidgets.QHBoxLayout()
        conn.addWidget(QtWidgets.QLabel("串口"))
        self.cmb_port = QtWidgets.QComboBox()
        self.cmb_port.setMinimumWidth(150)
        conn.addWidget(self.cmb_port)
        self.btn_rescan = QtWidgets.QPushButton("刷新")
        self.btn_rescan.clicked.connect(self.refresh_ports)
        conn.addWidget(self.btn_rescan)
        conn.addWidget(QtWidgets.QLabel("波特"))
        self.cmb_baud = QtWidgets.QComboBox()
        self.cmb_baud.addItems(["115200", "230400", "460800", "921600", "1000000", "2000000", "5000000"])
        self.cmb_baud.setCurrentText(str(BAUD_DEFAULT))
        conn.addWidget(self.cmb_baud)
        conn.addWidget(QtWidgets.QLabel("电机"))
        self.cmb_motor = QtWidgets.QComboBox()
        self.cmb_motor.addItems(["伸缩(ext)", "升降(lift)"])
        self.cmb_motor.currentIndexChanged.connect(self._on_motor_change)
        conn.addWidget(self.cmb_motor)
        self.btn_conn = QtWidgets.QPushButton("连接")
        self.btn_conn.clicked.connect(self.toggle_conn)
        conn.addWidget(self.btn_conn)
        self.lbl_status = QtWidgets.QLabel("未连接")
        self.lbl_status.setStyleSheet("color:#e08040")
        conn.addWidget(self.lbl_status)
        conn.addStretch(1)
        left.addLayout(conn)

        # 角度曲线
        self.plot_ang = pg.PlotWidget(title="角度 (转子度)")
        self.plot_ang.addLegend()
        self.plot_ang.showGrid(x=True, y=True, alpha=0.25)
        self.c_tar = self.plot_ang.plot(pen=pg.mkPen("#ff6060", width=2), name="目标角")
        self.c_act = self.plot_ang.plot(pen=pg.mkPen("#40c0ff", width=2), name="编码器角")
        left.addWidget(self.plot_ang, 3)

        # 速度曲线
        self.plot_spd = pg.PlotWidget(title="速度 (rpm)")
        self.plot_spd.addLegend()
        self.plot_spd.showGrid(x=True, y=True, alpha=0.25)
        self.s_tar = self.plot_spd.plot(pen=pg.mkPen("#ffd040", width=1), name="目标速度")
        self.s_act = self.plot_spd.plot(pen=pg.mkPen("#60ff90", width=1), name="实际速度")
        left.addWidget(self.plot_spd, 2)

        # 命令区
        gbox = QtWidgets.QGroupBox("目标 / 命令")
        gl = QtWidgets.QGridLayout(gbox)
        self.lbl_target = QtWidgets.QLabel("目标角度(转子度)")
        gl.addWidget(self.lbl_target, 0, 0)
        self.sp_target = QtWidgets.QDoubleSpinBox()
        self.sp_target.setRange(-TARGET_LIMIT_DEG, TARGET_LIMIT_DEG)
        self.sp_target.setDecimals(3)
        self.sp_target.setSingleStep(10.0)
        self.sp_target.setValue(0.0)
        gl.addWidget(self.sp_target, 0, 1)
        self.btn_step = QtWidgets.QPushButton("阶跃 T")
        self.btn_step.clicked.connect(self.send_step)
        gl.addWidget(self.btn_step, 0, 2)
        self.btn_hold = QtWidgets.QPushButton("保持 H")
        self.btn_hold.clicked.connect(lambda: self.cmd("H\n"))
        gl.addWidget(self.btn_hold, 1, 2)
        self.btn_zero = QtWidgets.QPushButton("复位PID Z")
        self.btn_zero.clicked.connect(lambda: self.cmd("Z\n"))
        gl.addWidget(self.btn_zero, 1, 1)
        self.btn_ping = QtWidgets.QPushButton("心跳 P")
        self.btn_ping.clicked.connect(lambda: self.cmd("P\n"))
        gl.addWidget(self.btn_ping, 1, 0)

        # 单位切换: 电机转子度 / 伸缩距离(mm)。协议不变, 只在界面换算。
        self.chk_mm = QtWidgets.QCheckBox("用距离(mm)")
        self.chk_mm.stateChanged.connect(self._on_unit_toggle)
        gl.addWidget(self.chk_mm, 2, 0)
        gl.addWidget(QtWidgets.QLabel("k(mm/度)"), 2, 1)
        self.sp_k = QtWidgets.QDoubleSpinBox()
        self.sp_k.setRange(1e-6, 1000.0)
        self.sp_k.setDecimals(6)
        self.sp_k.setSingleStep(0.0001)
        self.sp_k.setValue(0.008242)   # = 34*pi/36/360, 与 coord_tf.c 的 ext_k 一致
        self.sp_k.valueChanged.connect(self._on_unit_toggle)
        gl.addWidget(self.sp_k, 2, 2)
        gl.addWidget(QtWidgets.QLabel("方向±1"), 3, 1)
        self.sp_dir = QtWidgets.QDoubleSpinBox()
        self.sp_dir.setRange(-1.0, 1.0)
        self.sp_dir.setDecimals(0)
        self.sp_dir.setSingleStep(2.0)
        self.sp_dir.setValue(1.0)
        self.sp_dir.valueChanged.connect(self._invalidate_recommendation)
        gl.addWidget(self.sp_dir, 3, 2)

        # 相对移动(直接调用 mechanism 的 Ext_Move_Dist / Lift_Move_Dist)
        gl.addWidget(QtWidgets.QLabel("相对移动(mm)"), 4, 0)
        self.sp_rel = QtWidgets.QDoubleSpinBox()
        # 调参器只允许小范围试动；固件D/E本身没有机械行程保护。
        self.sp_rel.setRange(-100000.0, 100000.0)
        self.sp_rel.setDecimals(2)
        self.sp_rel.setSingleStep(1.0)
        self.sp_rel.setValue(10.0)
        gl.addWidget(self.sp_rel, 4, 1)
        self.btn_rel_ext = QtWidgets.QPushButton("伸缩 D")
        self.btn_rel_ext.clicked.connect(lambda: self.send_rel("D"))
        gl.addWidget(self.btn_rel_ext, 4, 2)
        self.btn_rel_lift = QtWidgets.QPushButton("升降 E")
        self.btn_rel_lift.clicked.connect(lambda: self.send_rel("E"))
        gl.addWidget(self.btn_rel_lift, 5, 2)
        right.addWidget(gbox)

        # PID 区
        pidbox = QtWidgets.QGroupBox("PID 参数")
        pl = QtWidgets.QGridLayout(pidbox)
        self.ang = self._pid_row(pl, 0, "角度环 A", DEF_ANG, "A")
        self.spd = self._pid_row(pl, 1, "速度环 S", DEF_SPD, "S")
        right.addWidget(pidbox)

        # 分析区
        abox = QtWidgets.QGroupBox("响应分析")
        al = QtWidgets.QVBoxLayout(abox)
        rowb = QtWidgets.QHBoxLayout()
        self.chk_auto = QtWidgets.QCheckBox("自动分析")
        self.chk_auto.setChecked(True)
        self.chk_auto.stateChanged.connect(lambda s: setattr(self, "auto_analyze", bool(s)))
        rowb.addWidget(self.chk_auto)
        b1 = QtWidgets.QPushButton("分析最近阶跃")
        b1.clicked.connect(self.do_analyze)
        rowb.addWidget(b1)
        b2 = QtWidgets.QPushButton("波形描述 / PID参考")
        b2.clicked.connect(self.do_suggest)
        rowb.addWidget(b2)
        al.addLayout(rowb)

        refrow = QtWidgets.QHBoxLayout()
        self.btn_apply_ref = QtWidgets.QPushButton("填入参考PID")
        self.btn_apply_ref.setEnabled(False)
        self.btn_apply_ref.clicked.connect(self.apply_recommendation)
        refrow.addWidget(self.btn_apply_ref)
        refrow.addWidget(QtWidgets.QLabel("只填输入框，不自动下发"))
        al.addLayout(refrow)

        row2 = QtWidgets.QHBoxLayout()
        self.btn_log = QtWidgets.QPushButton("开始记录CSV")
        self.btn_log.setCheckable(True)
        self.btn_log.clicked.connect(self.toggle_log)
        row2.addWidget(self.btn_log)
        b3 = QtWidgets.QPushButton("清空曲线")
        b3.clicked.connect(self.clear_plots)
        row2.addWidget(b3)
        al.addLayout(row2)

        self.txt = QtWidgets.QPlainTextEdit()
        self.txt.setReadOnly(True)
        self.txt.setStyleSheet("font-family: Consolas, monospace;")
        al.addWidget(self.txt)
        right.addWidget(abox, 1)

        self.lbl_stats = QtWidgets.QLabel("RX 0 帧 / TX 0 cmd")
        right.addWidget(self.lbl_stats)

    def _pid_row(self, grid, r, label, default, cmd):
        grid.addWidget(QtWidgets.QLabel(label), r, 0)
        boxes = []
        for j, name in enumerate(("P", "I", "D")):
            grid.addWidget(QtWidgets.QLabel(name), r, 1 + j * 2)
            sp = QtWidgets.QDoubleSpinBox()
            limits = (2000.0, 200.0, 500.0)
            sp.setRange(-limits[j], limits[j])
            sp.setDecimals(4)
            sp.setValue(default[j])
            sp.valueChanged.connect(self._invalidate_recommendation)
            sp.setMinimumWidth(80)
            grid.addWidget(sp, r, 2 + j * 2)
            boxes.append(sp)
        btn = QtWidgets.QPushButton("下发")
        btn.clicked.connect(lambda _=False, c=cmd, b=boxes: self.send_gains(c, b))
        grid.addWidget(btn, r, 7)
        return boxes

    # ---------------- 串口 ----------------
    def _invalidate_recommendation(self, *_):
        self.last_recommendation = None
        if hasattr(self, "btn_apply_ref"):
            self.btn_apply_ref.setEnabled(False)
            self.btn_apply_ref.setText("填入参考PID")

    def refresh_ports(self):
        self.cmb_port.clear()
        for p in list_ports.comports():
            self.cmb_port.addItem("%s (%s)" % (p.device, p.description), p.device)

    def toggle_conn(self):
        if self.ser is not None:
            self.ser.stop()
            self.ser = None
            self.pending_commands = []
            self.last_step = None
            self._moving = False
            self._invalidate_recommendation()
            self.last_recommended_step_t = None
            self.btn_conn.setText("连接")
            self.lbl_status.setText("未连接")
            self.lbl_status.setStyleSheet("color:#e08040")
            return
        if self.cmb_port.count() == 0:
            QtWidgets.QMessageBox.warning(self, "提示", "没有可用串口")
            return
        port = self.cmb_port.currentData()
        baud = int(self.cmb_baud.currentText())
        # 在主线程同步打开: "被占用/选错口"能立刻报明确错误, 而不是读的时候才崩
        try:
            ser = serial.Serial(port, baud, timeout=0.05)
        except serial.SerialException as e:
            QtWidgets.QMessageBox.critical(
                self, "打不开串口",
                "无法打开 %s\n\n%s\n\n常见原因:\n"
                "1) 被别的软件占用: 关掉串口助手 / VOFA+ / 没退干净的上一次上位机\n"
                "2) 选错 COM 口(要选那根 USB-TTL 对应的)\n"
                "3) USB-TTL 没插好 / 驱动异常" % (port, e))
            return
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "打不开串口", "%s\n%s" % (port, e))
            return
        self.ser = SerialThread(ser, port, baud)
        self.pending_commands = []
        self.last_step = None
        self._moving = False
        self._invalidate_recommendation()
        self.last_recommended_step_t = None
        self.ser.start()
        self.btn_conn.setText("断开")
        self.lbl_status.setText("已连接 %s @ %d" % (port, baud))
        self.lbl_status.setStyleSheet("color:#40c060")
        # READY只能证明板子->PC方向；主动P/ACK同时验证PC->板子方向。
        QtCore.QTimer.singleShot(300, lambda: self.cmd("P\n"))
        # 连接后把当前电机选择同步给板子(板子上电默认伸缩)
        QtCore.QTimer.singleShot(450, lambda: self.cmd("C %d\n" % self.cmb_motor.currentIndex()))

    def cmd(self, text):
        if self.ser is None:
            self.lbl_status.setText("请先连接串口")
            return False
        if not self.ser.send(text):
            self.lbl_status.setText("发送失败: %s" % self.ser.error)
            return False
        code = text.strip()[:1].upper()
        if code and code != "K":
            self.pending_commands.append((code, time.monotonic()))
        return True

    def send_gains(self, which, boxes):
        p, i, d = [b.value() for b in boxes]
        self.cmd("%s %.6g %.6g %.6g\n" % (which, p, i, d))
        self.append(">> %s P=%.6g I=%.6g D=%.6g" % (which, p, i, d))
        self._invalidate_recommendation()

    def send_step(self):
        self._invalidate_recommendation()
        deg = self._disp_to_deg(self.sp_target.value())
        self.cmd("T %.6g\n" % deg)
        if self.chk_mm.isChecked():
            self.append(">> T %.4g mm = %.6g 转子度" % (self.sp_target.value(), deg))
        else:
            self.append(">> T %.6g 转子度" % deg)

    def send_rel(self, which):
        self._invalidate_recommendation()
        v = self.sp_rel.value()
        self.cmd("%s %.6g\n" % (which, v))
        self.append(">> %s %.4g mm (相对移动)" % (which, v))

    # ---------------- 刷新 ----------------
    def refresh(self):
        if self.ser is None:
            return
        if self.ser.error:
            self.append("串口出错(多半是被别的软件抢占 / USB掉线 / 选错口): %s" % self.ser.error)
            self.ser.stop()
            self.ser = None
            self.pending_commands = []
            self.last_step = None
            self._moving = False
            self._invalidate_recommendation()
            self.btn_conn.setText("连接")
            self.lbl_status.setText("连接断开")
            return

        self.lbl_stats.setText("RX %d 字节 / %d 帧 / TX %d 命令"
                               % (self.ser.rx_bytes, self.ser.rx_frames, self.ser.tx_cmd))

        for ln in self.ser.drain_replies():
            self.append("◀ " + ln)
            reply_code = None
            if ln == "ACK":
                reply_code = "P"
            elif ln.startswith("OK ") or ln.startswith("ERR "):
                parts = ln.split()
                if len(parts) >= 2:
                    reply_code = parts[1][:1].upper()
            if reply_code is not None:
                for i, (code, _) in enumerate(self.pending_commands):
                    if code == reply_code:
                        del self.pending_commands[i]
                        break

        now = time.monotonic()
        expired = [(code, sent_at) for code, sent_at in self.pending_commands
                   if now - sent_at >= 0.8]
        if expired:
            for code, sent_at in expired:
                self.append("⚠ 板端未确认 %s：只有电脑发送记录，没有收到ACK；"
                            "请检查USB-TTL TX→STM32 PC7、共地和波特率。" % code)
            self.pending_commands = [item for item in self.pending_commands
                                     if now - item[1] < 0.8]

        t, ta, aa, ts, ass, cur, err = self.ser.snapshot()
        if not t:
            return

        # 到位提示: 先有明显误差(在追目标), 再收敛到阈值内才报"到位"(避免静止时误报)
        try:
            err_deg = abs(float(ta[-1]) - float(aa[-1]))
            if err_deg > 200.0:
                self._moving = True
            if getattr(self, "_moving", False) and err_deg < 20.0:
                self.append("★ 到位 (误差 %.1f 转子度)" % err_deg)
                self._moving = False
        except Exception:
            pass

        t = np.asarray(t)
        win = t[-1] - DISP_SECONDS
        m = t >= win
        self.c_tar.setData(t[m], self._to_disp(np.asarray(ta)[m]))
        self.c_act.setData(t[m], self._to_disp(np.asarray(aa)[m]))
        self.s_tar.setData(t[m], np.asarray(ts)[m])
        self.s_act.setData(t[m], np.asarray(ass)[m])

        if self.log_writer is not None and self.log_file is not None:
            start = 0
            if self.log_last_t is not None:
                start = int(np.searchsorted(t, self.log_last_t, side="right"))
            for k in range(start, len(t)):
                self.log_writer.writerow([t[k], ta[k], aa[k], ts[k], ass[k], cur[k], err[k]])
            if len(t) > start:
                self.log_last_t = float(t[-1])
            self.log_file.flush()

        if self.auto_analyze:
            res = analyze_step(t, self._to_disp(ta), self._to_disp(aa),
                               STEP_THRESH * self._disp_scale())
            if res is not None:
                res.update(analyze_drive_window(t, ts, ass, cur, res["t"]))
                previous = self.last_step
                self.last_step = res
                new_step = previous is None or res["t"] != previous["t"]
                state_changed = (not new_step
                                 and (previous.get("settled") != res.get("settled")
                                      or previous.get("tracking_state")
                                      != res.get("tracking_state")))
                if new_step or state_changed:
                    if new_step:
                        self._invalidate_recommendation()
                    elif state_changed:
                        self._invalidate_recommendation()
                    self.show_metrics(res)

    def show_metrics(self, m):
        u = "mm" if self.chk_mm.isChecked() else "度"
        self.append("── 阶跃 @ %.2fs  (单位:%s) ──" % (m["t"], u))
        rise_text = ("%.0fms" % (m["rise"] * 1000)
                     if np.isfinite(m["rise"]) else "未达到90%")
        settle_text = ("%.0fms" % (m["settle"] * 1000)
                       if m.get("settled", False) else "未整定")
        self.append("目标=%.2f 起=%.2f 幅值=%.2f | 上升=%s 超调=%.1f%% 整定=%s"
                    % (m["target"], m["y0"], m["amp"], rise_text,
                       m["overshoot"], settle_text))
        tail_name = "稳态" if m.get("settled", False) else "末窗"
        self.append("%s偏差=%.2f %s波动峰峰=%.2f RMS=%.3f"
                    % (tail_name, m["ss_err"], tail_name,
                       m["jitter_pp"], m["jitter_rms"]))
        self.append(describe_response(m))
        if (m.get("speed_saturation", 0.0) > 0.10
                or m.get("current_saturation", 0.0) > 0.10):
            self.append("⚠ 限幅占比：目标速度 %.1f%% / 电流指令 %.1f%%；请改用小阶跃。"
                        % (m.get("speed_saturation", 0.0) * 100.0,
                           m.get("current_saturation", 0.0) * 100.0))

    def do_analyze(self):
        if self.ser is None:
            return
        t, ta, aa, ts, ass, cur, _ = self.ser.snapshot()
        res = analyze_step(t, self._to_disp(ta), self._to_disp(aa),
                           STEP_THRESH * self._disp_scale())
        if res is not None:
            res.update(analyze_drive_window(t, ts, ass, cur, res["t"]))
        self.last_step = res
        if res is None:
            self._invalidate_recommendation()
            self.append("没有检测到完整阶跃（阶跃后需至少等待2秒）")
        else:
            self.show_metrics(res)

    def do_suggest(self):
        if self.ser is None:
            self.append("请先连接并完成一次小阶跃测试")
            return
        t, ta, aa, ts, ass, cur, _ = self.ser.snapshot()
        res = analyze_step(t, self._to_disp(ta), self._to_disp(aa),
                           STEP_THRESH * self._disp_scale())
        if res is not None:
            res.update(analyze_drive_window(t, ts, ass, cur, res["t"]))
        self.last_step = res
        angle_pid = tuple(b.value() for b in self.ang)
        speed_pid = tuple(b.value() for b in self.spd)
        if (res is not None and self.last_recommended_step_t is not None
                and res["t"] == self.last_recommended_step_t):
            if self.last_recommendation is not None:
                self.append("这条阶跃已经生成过PID参考；现有参考仍可填入。")
            else:
                self.append("这条阶跃已经使用过；请重新做一次小阶跃后再生成参考。")
            return
        self._invalidate_recommendation()
        self.last_recommendation = recommend_pid(
            res, angle_pid, speed_pid, mm_per_deg=float(self.sp_k.value()))
        self.btn_apply_ref.setEnabled(
            self.last_recommendation is not None
            and self.last_recommendation.get("changed", False)
            and not self.last_recommendation.get("blocked", False))
        if self.btn_apply_ref.isEnabled():
            self.btn_apply_ref.setText(
                "填入参考%s" % self.last_recommendation["primary_loop"])
            self.last_recommended_step_t = res["t"]
        self.append(suggest(res, angle_pid, speed_pid,
                            mm_per_deg=float(self.sp_k.value())))

    def apply_recommendation(self):
        rec = self.last_recommendation
        if rec is None or not rec.get("changed", False):
            return
        current_angle = tuple(b.value() for b in self.ang)
        current_speed = tuple(b.value() for b in self.spd)
        if (not np.allclose(current_angle, rec["source_angle"], rtol=0.0, atol=5e-5)
                or not np.allclose(current_speed, rec["source_speed"], rtol=0.0, atol=5e-5)):
            self.append("PID输入已改变，旧参考已失效；请重新阶跃后再生成。")
            self._invalidate_recommendation()
            return
        boxes = self.ang if rec["primary_loop"] == "A" else self.spd
        values = rec["angle"] if rec["primary_loop"] == "A" else rec["speed"]
        for box, value in zip(boxes, values):
            box.setValue(value)
        self.append("已填入参考%s：P=%.4f I=%.4f D=%.4f（尚未下发）"
                    % ((rec["primary_loop"],) + tuple(values)))
        self._invalidate_recommendation()

    def clear_plots(self):
        if self.ser:
            self.ser.clear()
        self.log_last_t = None
        self.last_step = None
        self.last_recommended_step_t = None
        self._invalidate_recommendation()

    # ---------------- CSV ----------------
    def toggle_log(self):
        if self.btn_log.isChecked():
            fn, _ = QtWidgets.QFileDialog.getSaveFileName(
                self, "保存CSV", "pid_log_%s.csv" % time.strftime("%Y%m%d_%H%M%S"),
                "CSV (*.csv)")
            if not fn:
                self.btn_log.setChecked(False)
                return
            self.log_file = open(fn, "w", newline="", encoding="utf-8")
            self.log_writer = csv.writer(self.log_file)
            self.log_writer.writerow(["t", "target_angle", "act_angle",
                                      "target_speed", "act_speed", "current", "error"])
            if self.ser is not None:
                current_t = self.ser.snapshot()[0]
                self.log_last_t = float(current_t[-1]) if current_t else None
            else:
                self.log_last_t = None
            self.btn_log.setText("停止记录")
            self.append("开始记录: %s" % fn)
        else:
            if self.log_file:
                self.log_file.close()
            self.log_file = None
            self.log_writer = None
            self.log_last_t = None
            self.btn_log.setText("开始记录CSV")
            self.append("停止记录")

    def append(self, s):
        self.txt.appendPlainText(s)
        self.txt.verticalScrollBar().setValue(self.txt.verticalScrollBar().maximum())

    def closeEvent(self, e):
        if self.ser:
            self.ser.stop()
        if self.log_file:
            self.log_file.close()
        e.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
