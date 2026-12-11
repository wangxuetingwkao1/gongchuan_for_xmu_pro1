"""在断网电脑上逐步查看仿真事件，不打开串口。"""
import argparse
import tkinter as tk
from tkinter import ttk

from simulate import Run, parse_task

SCENARIOS = {
    "正常两批": "normal", "放完一件后只剩一个环": "one-ring",
    "原料相机断帧后恢复": "dropout", "重复旧帧": "replay",
    "转盘持续运动": "moving", "下降中丢失物块": "lost-before-close",
    "所有余环都不可见": "all-hidden", "进入允许盲降区前就遮挡": "early-cover",
    "目标在视野边缘": "edge-search", "手眼偏心误标 7 mm": "bias-7mm",
    "底层物块离环心 6 mm": "bottom-offset", "转盘先动后停": "moving-then-still",
}
STATIONS = {"raw": "原料区", "process": "粗加工", "storage": "暂存"}
ACTIONS = {"grab": "抓取", "place": "放置", "back": "抓回", "stack": "码垛"}
PHASES = {
    "observe-pose": "到观察姿态", "observe": "找本件目标", "wait-fresh": "等新观测",
    "search-at-height": "在观察高度搜索", "aligned": "水平对准", "vertical-commit": "进入下探",
    "field-close": "工位闭爪", "field-open": "工位张爪", "field-clear": "离开工位",
    "final-12mm": "受限盲降（仿真 12 mm）", "tray-above": "转到车盘上方",
    "tray-index": "选择车盘槽位", "tray-index-dwell": "等料盘舵机",
    "tray-contact-height": "到槽内取放高度", "tray-open": "车槽张爪",
    "tray-close": "车槽闭爪", "tray-clear": "离开车槽", "done": "本件完成",
    "survey-ring2": "寻找 2 号基准环", "row-recorded": "建立本区环图",
    "neighbour-anchor": "根据可见邻环定位", "hold": "停住等待", "contact-miss": "虚拟触点超差",
    "release-settled": "实测物块落点（模拟）", "block-vs-ring": "块中心与环中心的差",
    "wait-disk": "观测转动物块",
}
DETAILS = {
    "direct": "直接看到目标", "neighbour ring": "通过邻环定位",
    "target or usable anchor lost during descent": "下降中失去目标或可用邻环",
    "target stale or moved during descent": "下降中目标过期或移动",
    "no fresh stable alignment within demo budget": "等待时间内未得到连续有效的对准观测",
    "ring 2 or independent row direction unavailable": "尚未确认 2 号环和工位方向",
    "timed servo; no measured jaw angle": "PWM 计时；无实测爪角",
    "one completion after transfer": "本件转移结束，计数一次",
    "known ring spacing; observed ring 2 + row heading": "确认 2 号环和工位朝向",
    "XY held; calibrated descent": "保持水平位置，按已标定高度下降",
    "track raw target": "监视盘上目标", "static target; recent anchor and bounded XY": "静止工位进入模拟的最后盲区",
}


class Rehearsal(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent, padding=10)
        self.grid(sticky="nsew")
        parent.rowconfigure(0, weight=1)
        parent.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)
        self.columnconfigure(0, weight=1)
        bar = ttk.Frame(self)
        bar.grid(sticky="ew")
        ttk.Label(bar, text="任务码").pack(side="left")
        self.task = ttk.Entry(bar, width=21)
        self.task.insert(0, "156+123+516+231")
        self.task.pack(side="left", padx=5)
        self.scenario = ttk.Combobox(bar, state="readonly", values=list(SCENARIOS), width=28)
        self.scenario.current(0)
        self.scenario.pack(side="left", padx=5)
        ttk.Button(bar, text="运行演练", command=self.run).pack(side="left")
        self.status = ttk.Label(self)
        self.status.grid(row=1, sticky="w", pady=6)
        columns = ("时间/s", "批次", "区域", "动作", "颜色", "车槽", "地面工位", "步骤", "原因")
        self.table = ttk.Treeview(self, columns=columns, show="headings", selectmode="browse")
        for col, width in zip(columns, (65, 40, 65, 55, 40, 40, 70, 165, 250)):
            self.table.heading(col, text=col)
            self.table.column(col, width=width, minwidth=32, stretch=col in ("步骤", "原因"))
        self.table.grid(row=2, sticky="nsew")
        scroll = ttk.Scrollbar(self, command=self.table.yview)
        scroll.grid(row=2, column=1, sticky="ns")
        self.table.configure(yscrollcommand=scroll.set)
        self.table.tag_configure("hold", foreground="#933315")
        self.table.tag_configure("done", foreground="#126354")
        self.table.bind("<<TreeviewSelect>>", self.inspect)
        self.pose = ttk.Label(self)
        self.pose.grid(row=3, sticky="w", pady=6)
        self.events = []
        self.run()

    def run(self):
        self.table.delete(*self.table.get_children())
        self.events = []
        self.pose.configure(text="")
        try:
            orders = parse_task(self.task.get().strip())
        except argparse.ArgumentTypeError:
            self.status.configure(text="请填写四组三位数。两批为同三种颜色（1–6），每批工位是 1、2、3 的排列。")
            return
        model = Run(SCENARIOS[self.scenario.get()])
        finished = model.mission(orders)
        self.events = model.events
        for i, event in enumerate(model.events):
            t, batch, station, action, colour, slot, ring, phase, why = event[:9]
            values = (f"{t:.2f}", batch, STATIONS[station], ACTIONS[action], colour, slot,
                      ring or "—", PHASES.get(phase, phase), DETAILS.get(why, why))
            self.table.insert("", "end", iid=str(i), values=values,
                              tags=("hold" if phase in ("hold", "contact-miss") else phase,))
        self.status.configure(text=f"{'全程完成' if finished else '流程停住'}   {len(model.completed)}/24 次转移   ·   "
                                   f"模拟时间 {model.now:.2f} s（含作业，不含站间跑点）   ·   选一行看机构位置")
        selected = "0" if finished else str(len(self.events)-1)
        self.table.selection_set(selected)
        self.table.see(selected)
        self.inspect()

    def inspect(self, _event=None):
        selected = self.table.selection()
        if selected and int(selected[0]) < len(self.events):
            x, y, radius, yaw, z, seq = self.events[int(selected[0])][9:]
            self.pose.configure(text=f"本站底盘 ({x}, {y}) mm    伸出半径 {radius} mm    云台 {yaw}°    "
                                     f"爪心高度 {z} mm    最近帧号 {seq}")


if __name__ == "__main__":
    root = tk.Tk()
    root.title("四状态机离线演练")
    root.geometry("950x550")
    Rehearsal(root)
    root.mainloop()
