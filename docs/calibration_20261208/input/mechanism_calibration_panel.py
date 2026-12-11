# -*- coding: utf-8 -*-
"""搬运车机构标定面板：三轴机构、夹爪/料盘、方向测试和遥测记录。"""
import csv
import struct
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

MODEL = {"伸缩行程_mm": 188.0, "升降行程_mm": 148.0, "底板宽_mm": 190.0,
         "底板长_mm": 270.0, "夹持中心_mm": (44.8, 187.3, -17.3),
         "GF100-2相对夹持中心_mm": (2.6, 139.4, 1.9), "图像原点": "图像中心",
         "图像x正": "向下", "图像y正": "向右"}


class Link:
    """460800波特率调试串口和JustFloat接收。"""
    def __init__(self, callback):
        self.callback, self.ser, self.running = callback, None, False

    def open(self, name):
        if serial is None:
            raise RuntimeError("未安装pyserial")
        self.close(); self.ser = serial.Serial(name, 460800, timeout=.05)
        self.running = True; threading.Thread(target=self.read, daemon=True).start()

    def close(self):
        self.running = False
        if self.ser and self.ser.is_open: self.ser.close()
        self.ser = None

    def send(self, text):
        if not self.ser or not self.ser.is_open: raise RuntimeError("串口未连接")
        self.ser.write((text.rstrip() + "\n").encode("ascii"))

    def read(self):
        buf = bytearray()
        while self.running and self.ser:
            buf.extend(self.ser.read(256))
            i = buf.find(b"\x00\x00\x80\x7f")
            if i < 0: continue
            payload = bytes(buf[:i]); del buf[:i + 4]
            if payload and len(payload) % 4 == 0:
                try: self.callback(struct.unpack("<" + "f" * (len(payload) // 4), payload))
                except struct.error: pass


class App(tk.Tk):
    """快速调试窗口，通信断开时停止继续下发。"""
    def __init__(self):
        super().__init__(); self.title("机构标定 / PID 调试"); self.geometry("1050x700")
        self.link = Link(self.frame); self.rows = []; self.axis = tk.StringVar(value="伸缩")
        self.build(); self.ports()

    def build(self):
        top = ttk.Frame(self, padding=8); top.pack(fill="x")
        ttk.Label(top, text="CH343端口").pack(side="left")
        self.port = ttk.Combobox(top, width=12, state="readonly"); self.port.pack(side="left", padx=4)
        ttk.Button(top, text="刷新", command=self.ports).pack(side="left")
        ttk.Button(top, text="连接", command=self.connect).pack(side="left")
        ttk.Button(top, text="断开", command=self.disconnect).pack(side="left")
        self.state = ttk.Label(top, text="未连接"); self.state.pack(side="left", padx=12)
        model = ttk.LabelFrame(self, text="模型参数", padding=6); model.pack(fill="x", padx=8)
        ttk.Label(model, text="伸缩188mm  升降148mm  底板190×270mm  GF100-2：图像中心，x向下，y向右").pack(anchor="w")
        box = ttk.LabelFrame(self, text="机构与舵机", padding=6); box.pack(fill="x", padx=8, pady=6)
        ttk.Combobox(box, textvariable=self.axis, values=("伸缩", "升降", "云台"), width=8, state="readonly").grid(row=0, column=0)
        ttk.Label(box, text="相对量(mm/度)").grid(row=0, column=1); self.rel = ttk.Entry(box, width=9); self.rel.insert(0, "10"); self.rel.grid(row=0, column=2)
        ttk.Label(box, text="绝对目标(mm/度)").grid(row=0, column=3); self.abs = ttk.Entry(box, width=9); self.abs.insert(0, "0"); self.abs.grid(row=0, column=4)
        ttk.Button(box, text="相对+", command=lambda: self.move(1, True)).grid(row=0, column=5); ttk.Button(box, text="相对−", command=lambda: self.move(-1, True)).grid(row=0, column=6)
        ttk.Button(box, text="绝对", command=lambda: self.move(1, False)).grid(row=0, column=7); ttk.Button(box, text="停止/保持", command=lambda: self.cmd("H")).grid(row=0, column=8); ttk.Button(box, text="继续", command=lambda: self.cmd("P")).grid(row=0, column=9)
        ttk.Label(box, text="舵机角度").grid(row=1, column=0); self.servo_angle = ttk.Entry(box, width=9); self.servo_angle.insert(0, "20"); self.servo_angle.grid(row=1, column=1)
        ttk.Button(box, text="夹爪", command=lambda: self.cmd("AC " + self.servo_angle.get())).grid(row=1, column=2); ttk.Button(box, text="料盘", command=lambda: self.cmd("AT " + self.servo_angle.get())).grid(row=1, column=3)
        direction = ttk.LabelFrame(self, text="7电机方向测试", padding=6); direction.pack(fill="x", padx=8)
        self.motor = ttk.Combobox(direction, values=("底盘前左", "底盘前右", "底盘后左", "底盘后右", "升降", "伸缩", "云台"), width=12, state="readonly"); self.motor.current(0); self.motor.pack(side="left")
        self.dir_value = ttk.Entry(direction, width=8); self.dir_value.insert(0, "5"); self.dir_value.pack(side="left", padx=5); ttk.Button(direction, text="正向", command=lambda: self.direction(1)).pack(side="left"); ttk.Button(direction, text="反向", command=lambda: self.direction(-1)).pack(side="left")
        ttk.Label(direction, text="只记录编码器正负，不自动改方向").pack(side="left", padx=12)
        tele = ttk.LabelFrame(self, text="反馈记录", padding=6); tele.pack(fill="both", expand=True, padx=8, pady=6)
        self.text = tk.Text(tele, height=16, state="disabled"); self.text.pack(fill="both", expand=True)
        bottom = ttk.Frame(self, padding=8); bottom.pack(fill="x"); ttk.Button(bottom, text="保存实测CSV", command=self.save).pack(side="left"); ttk.Label(bottom, text="目标角/实际角/目标速/实际速/目标电流/实际电流/温度/帧龄/到位时间").pack(side="left", padx=12)

    def ports(self):
        values = [p.device for p in serial.tools.list_ports.comports()] if serial else []; self.port["values"] = values
        if values: self.port.current(0)
    def connect(self):
        try: self.link.open(self.port.get()); self.state.config(text="已连接 460800"); self.cmd("P")
        except Exception as e: messagebox.showerror("连接失败", str(e))
    def disconnect(self): self.link.close(); self.state.config(text="未连接")
    def cmd(self, text):
        try: self.link.send(text)
        except Exception as e: self.link.close(); self.state.config(text="断开：已停止"); messagebox.showwarning("调试链路", str(e))
    def move(self, sign, relative):
        value = float(self.rel.get()) * sign if relative else float(self.abs.get()); prefix = {"伸缩": ("JD", "AE"), "升降": ("JK", "AL"), "云台": ("JG", "AG")}[self.axis.get()]; self.cmd(prefix[0 if relative else 1] + " " + str(value))
    def direction(self, sign):
        prefix = {"升降": "JK", "伸缩": "JD", "云台": "JG"}.get(self.motor.get())
        if prefix: self.cmd(prefix + " " + str(float(self.dir_value.get()) * sign))
        else: self.state.config(text=self.motor.get() + "：请结合底盘反馈记录方向")
    def frame(self, values): self.rows.append([time.time()] + list(values)); self.after(0, self.show, values)
    def show(self, values):
        self.text.config(state="normal"); self.text.delete("1.0", "end"); self.text.insert("end", "目标角 实际角 目标速 实际速 目标电流 实际电流 温度 帧龄 状态\n"); self.text.insert("end", " ".join("%.3f" % x for x in values)); self.text.config(state="disabled")
    def save(self):
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=(("CSV", "*.csv"),))
        if path:
            with open(path, "w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f); w.writerow(["时间戳", "遥测通道..."]); w.writerows(self.rows)


if __name__ == "__main__": App().mainloop()
