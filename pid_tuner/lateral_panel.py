"""车身横移单测：共用原面板事务和逐帧遥测。"""
import csv
import math
import time
from pathlib import Path
from PyQt5 import QtCore, QtWidgets as W

FIELDS = [
    ('distance','单程距离 mm',200,1,5000), ('speed','横移上限 mm/s',100,1,3.402823466e38),
    ('yaw_p','航向 P',6,.01,30), ('yaw_d','角速度阻尼 D',0,-3,3),
    ('low','低速范围 mm/s',50,0,500), ('ratio','最大纠偏比例',.65,.01,1),
    ('fp','前轮 P',6,.01,100), ('fi','前轮 I',.15,0,10), ('fd','前轮 D',.2,0,20),
    ('rp','后轮 P',6,.01,100), ('ri','后轮 I',.15,0,10), ('rd','后轮 D',.2,0,20),
    ('kv','后轮速度前馈 Kv',0,0,10), ('ka','后轮增量前馈 Ka',0,0,100)]
SWAY_FIELDS = ('lat_yaw_share','lat_sway_p','lat_sway_d','lat_slew_mix','lat_low_p','lat_low_d')
WHEELS = ('左前 ID1', '右前 ID2', '右后 ID3', '左后 ID4')
FF_FIELDS = tuple('lat_%s%d' % (k,i) for i in range(1,5) for k in ('kv','ka'))
FF_COLUMNS = ['lat_ff_applied%d' % i for i in range(1,5)]
STREAM = ['lat_ms','lat_phase','lat_running_mode','base_rel_state','loc_x','loc_y','loc_yaw',
          'base_rel_target_yaw','base_body_right','base_body_front','base_body_turn','lat_request',
          'lat_rate','lat_age'] + ['agv_w%d_%s'%(i,k) for i in range(4) for k in 'ta'] + [
          'lat_'+key+str(i) for key in ('raw','pid','out','can') for i in range(1,5)]
STREAM += ['base_rel_target_x','base_rel_target_y','base_rel_active','eye_station','eye_step']
STATES = ['空闲','运行','完成','取消','任务占用','定位无效','路径拦截','参数错误','超时','停止']


class LateralPanel(W.QWidget):
    def __init__(self, workspace):
        super().__init__()
        self.host, self.panel = workspace.host, workspace.panel
        self.host.lateral_page = self
        self.file = self.session = self.verified = None
        self.ff_peak = [0.0] * 4
        self.edits = {}
        layout = W.QVBoxLayout(self)
        self.mode = W.QComboBox()
        self.mode.addItems(['0  原版底盘（对照）','1  限纠偏 / 差速优先 / 前后轮 PID / 后轮前馈','2  原版底盘 + 四轮独立前馈','3  横移防摆 · 定位航向 PD + 纠航限幅 + 四轮前馈'])
        layout.addWidget(self.mode)
        self.share_box = W.QGroupBox('模式 3 · 用全场定位 yaw 回正，D 在回正过程中提前减力，无需独立陀螺仪')
        share_row = W.QHBoxLayout(self.share_box)
        self.yaw_share = W.QDoubleSpinBox()
        self.yaw_share.setDecimals(3)
        self.yaw_share.setRange(.01,1)
        self.yaw_share.setSingleStep(.05)
        self.yaw_share.setValue(.8)
        self.edits['lat_yaw_share'] = self.yaw_share
        share_row.addWidget(W.QLabel('最大纠航占比'))
        share_row.addWidget(self.yaw_share)
        for key, label, value, lo, hi, step in [
            ('lat_sway_p','高速航向 P',3.5,.01,30,.25),
            ('lat_sway_d','高速阻尼 D',.18,0,3,.02),
            ('lat_slew_mix','高速纠航优先权重',.75,0,1,.05)]:
            edit = W.QDoubleSpinBox()
            edit.setDecimals(3)
            edit.setRange(lo,hi)
            edit.setValue(value)
            edit.setSingleStep(step)
            self.edits[key] = edit
            share_row.addWidget(W.QLabel(label))
            share_row.addWidget(edit)
        self.edits['lat_slew_mix'].setToolTip(
            '按车身横移指令生效。≤100 mm/s 沿用原分配，100～200 渐入，≥200 用所填权重。'
            '填 0 可做旧版对照，填 1 完全优先纠航。')
        self.low_box = W.QGroupBox('模式 3 · 低速航向（按设定速度选组，≤100低速组，100～200渐变，≥200高速组）')
        low_row = W.QHBoxLayout(self.low_box)
        for key, label, value in [('lat_low_p','低速航向 P',4), ('lat_low_d','低速阻尼 D',.25)]:
            edit = W.QDoubleSpinBox()
            edit.setDecimals(3)
            edit.setRange(.01 if key=='lat_low_p' else 0, 30 if key=='lat_low_p' else 3)
            edit.setValue(value)
            edit.setSingleStep(.25 if key=='lat_low_p' else .02)
            self.edits[key] = edit
            low_row.addWidget(W.QLabel(label))
            low_row.addWidget(edit)
        layout.addWidget(self.share_box)
        layout.addWidget(self.low_box)
        grid = W.QGridLayout()
        layout.addLayout(grid)
        self.legacy_controls = []
        for i,(key,label,value,lo,hi) in enumerate(FIELDS):
            edit = W.QDoubleSpinBox()
            edit.setDecimals(4)
            edit.setRange(lo,hi)
            edit.setValue(value)
            if key == 'speed':
                edit.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Fixed)
                edit.setMinimumWidth(100)
            edit.setSingleStep(10 if i<2 else .01)
            self.edits['lat_'+key] = edit
            caption = W.QLabel(label)
            grid.addWidget(caption,i//3,2*(i%3))
            if i >= 2:
                self.legacy_controls.extend([caption, edit])
            grid.addWidget(edit,i//3,2*(i%3)+1)
        self.speed_hint = W.QLabel()
        self.speed_hint.setWordWrap(True)
        layout.addWidget(self.speed_hint)
        for name in ('lat_distance', 'lat_speed'):
            self.edits[name].valueChanged.connect(self.show_speed_limit)
        self.show_speed_limit()
        self.ff_box = W.QGroupBox('每轮独立补电流  ·  Kv × 目标转速 ＋ Ka × 每控制周期转速增量')
        table = W.QGridLayout(self.ff_box)
        for col, title in enumerate(('车轮', 'Kv 速度补偿', 'Ka 起步和减速补偿')):
            table.addWidget(W.QLabel(title),0,col)
        for i, wheel in enumerate(WHEELS,1):
            table.addWidget(W.QLabel(wheel),i,0)
            for col, key in enumerate(('kv','ka'),1):
                edit = W.QDoubleSpinBox()
                edit.setDecimals(4)
                edit.setRange(0,10 if key=='kv' else 100)
                edit.setSingleStep(.01 if key=='kv' else .5)
                edit.setValue(4 if key=='ka' and i<=2 else 0)
                self.edits['lat_%s%d' % (key,i)] = edit
                table.addWidget(edit,i,col)
        self.low_compare = W.QPushButton('100 低速对照 A · 右前 Ka 0')
        self.low_trial = W.QPushButton('100 低速试调 B · 右前 Ka 4')
        self.low_compare.clicked.connect(lambda: self.fill_low_test(0))
        self.low_trial.clicked.connect(lambda: self.fill_low_test(4))
        table.addWidget(self.low_compare, 5, 1)
        table.addWidget(self.low_trial, 5, 2)
        layout.addWidget(self.ff_box)
        self.mode.currentIndexChanged.connect(self.show_mode)
        self.show_mode(0)
        hint = W.QLabel('仅横移专项生效。模式 3 的 A/B 预填本次 100 mm/s 参数，保留单程距离。'
                        '回测原高速请选 A 再改速度。先应用并回读，再开始高速 CSV。')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        bar = W.QHBoxLayout()
        layout.addLayout(bar)
        for label,fn in [('读取板端',lambda:self.sync(False)),('应用并回读',lambda:self.sync(True)),
                         ('向左测试',lambda:self.run(1)),('向右测试',lambda:self.run(2)),
                         ('往返一次',lambda:self.run(3)),('停止单测',self.stop)]:
            b=W.QPushButton(label)
            b.clicked.connect(fn)
            if label=='停止单测': b.setStyleSheet('background:#ae2734;color:white;padding:6px')
            bar.addWidget(b)
        self.record=W.QPushButton('开始高速 CSV（USB）')
        self.record.clicked.connect(self.toggle)
        layout.addWidget(self.record)
        self.notice=W.QLabel('连接后先读取或应用并回读。')
        self.live=W.QLabel()
        self.log_path=W.QLabel()
        for text in (self.notice,self.live,self.log_path):
            text.setWordWrap(True)
            layout.addWidget(text)
        layout.addStretch()
        self.timer=QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)
        W.QApplication.instance().aboutToQuit.connect(self.close_csv)

    def show_mode(self, mode):
        for widget in self.legacy_controls:
            widget.setVisible(mode == 1)
        self.ff_box.setVisible(mode in (2,3))
        self.share_box.setVisible(mode == 3)
        self.low_box.setVisible(mode == 3)
        self.low_compare.setVisible(mode == 3)
        self.low_trial.setVisible(mode == 3)

    def show_speed_limit(self):
        # 对应 Action_MoveTo 的距离减速公式。轮速爬升和制动会进一步降低实际车速。
        distance = self.edits['lat_distance'].value()
        speed = self.edits['lat_speed'].value()
        limit = 0.8 * math.sqrt(600 * distance)
        self.speed_hint.setText(
            f'单程 {distance:g} mm，起步平移指令上限约 {min(speed, limit):.1f} mm/s'
            f'（距离减速上限 {limit:.1f} mm/s，实际车速还受加速过程影响）')

    def fill_low_test(self, right_ka):
        if self.file or self.panel.operation_busy:
            self.notice.setText('请先结束 CSV 或等待读写完成。')
            return
        # 低速参考增益，两前轮Ka对照。A/B只改变右前轮Ka。
        values = dict.fromkeys(FF_FIELDS, 0)
        values.update(lat_speed=100, lat_yaw_share=.8, lat_sway_p=3.5, lat_sway_d=.18,
                      lat_slew_mix=.75, lat_low_p=4, lat_low_d=.25, lat_ka1=4, lat_ka2=right_ka)
        for name, value in values.items():
            self.edits[name].setValue(value)
        self.verified = None
        self.notice.setText(f'已预填 100 mm/s，右前 Ka {right_ka}。尚未写入，请点“应用并回读”。')

    def values(self):
        mode = self.mode.currentIndex()
        return dict(lat_mode=mode, **{name:edit.value() for name,edit in self.edits.items()
            if name in ('lat_distance','lat_speed') or (mode==1 and name not in FF_FIELDS and name not in SWAY_FIELDS)
            or (mode in (2,3) and name in FF_FIELDS) or (mode==3 and name in SWAY_FIELDS)})

    def has_ff(self):
        return set(FF_FIELDS) <= {x['name'] for x in self.host.table.values()}

    def ready(self):
        h=self.host
        if not h.link or not h.parameters_loaded or not {'lat_cmd','lat_version',*self.values()} <= {x['name'] for x in h.table.values()}:
            self.notice.setText('未连接或固件缺少横移专项接口，请烧录本次配套固件。')
            return False
        return True

    def sync(self,write):
        if self.file:
            self.notice.setText('请先结束 CSV，再更改或读取参数。')
            return
        if not self.ready() or not self.panel.begin_operation(): return
        p=self.panel
        link=self.host.link
        self.verified=None
        values=self.values()
        # 回读全部参数，切换模式时保留板上的其他组。写入只覆盖屏幕可见参数。
        available = {entry['name'] for entry in self.host.table.values()}
        names = ['lat_version','lat_mode']+[n for n in self.edits if n in available]
        self.notice.setText('正在核对板端…')
        def finish():
            p.end_operation()
            mode = p.cache.get('lat_mode')
            if (link is not self.host.link or p.cache.get('lat_version') not in (1,2,3,4,5)
                    or mode not in (0,1,2,3) or (mode in (2,3) and not self.has_ff())
                    or (mode == 3 and (p.cache.get('lat_version') != 5 or not set(SWAY_FIELDS) <= available))):
                self.notice.setText('连接或接口版本变化，请重新读取。')
                return
            if write and any(abs(p.cache[n]-v)>.0006 for n,v in values.items()):
                self.notice.setText('回读不一致，请重新读取。')
                return
            self.mode.setCurrentIndex(int(p.cache['lat_mode']))
            for n,e in self.edits.items():
                if n in names: e.setValue(p.cache[n])
            self.verified=(link,self.values())
            self.notice.setText('已回读：'+self.mode.currentText()+'；参数保存在 RAM。')
        try:
            p.transact((p.commands(values.items()) if write else [])+p.queries(names),finish)
        except ValueError as exc: p.fail(str(exc))

    def confirmed(self):
        if not self.ready(): return False
        if self.verified!=(self.host.link,self.values()):
            self.notice.setText('请先应用并回读当前设置。')
            return False
        return True

    def run(self,cmd):
        if not self.confirmed(): return
        if self.file and self.relative_only:
            self.notice.setText('请先结束普通相对移动记录，再启动专项。')
            return
        if not self.panel.begin_operation(): return
        self.panel.transact(self.panel.takeover()+self.panel.commands([('lat_cmd',cmd)]),self.panel.end_operation)
        self.notice.setText('请看板端单测状态；重复启动不排队。')

    def stop(self):
        if not self.ready(): return
        if self.panel.operation_busy: self.panel.fail('停止单测，取消待发事务')
        self.host.send(self.panel.commands([('lat_cmd',4)])[0])
        self.notice.setText('停止命令已请求，请核对板端状态。')

    def refresh(self):
        h=self.host
        if self.file and self.session is not h.link: self.close_csv()
        if self.verified and self.verified[0] is not h.link: self.verified=None
        if not self.isVisible(): return
        if self.panel.transaction_error: self.notice.setText(str(self.panel.transaction_error))
        if not h.link or not h.parameters_loaded: self.live.setText('未连接'); return
        if not self.file and not self.panel.operation_busy and not self.panel.pending and self.verified and not getattr(h,'chassis_csv_active',False):
            if time.monotonic()-getattr(self,'last_query',0)>1 and self.ready():
                self.last_query=time.monotonic()
                for query in self.panel.queries(['lat_phase','base_rel_state','lat_age','lat_running_mode']):
                    h.send(query)
        data=h.mission_values if self.file else self.panel.cache
        state=int(data.get('base_rel_state',0));phase=int(data.get('lat_phase',0))
        self.live.setText('单测：%s　阶段：%s　角速度帧龄：%.0f ms（−1 无帧）'%(
            STATES[state] if 0<=state<len(STATES) else '未知',{0:'空闲',1:'去程',2:'返程'}.get(phase,'未知'),data.get('lat_age',-1)))
        if phase and int(data.get('lat_running_mode',-1)) == 3:
            self.live.setText(self.live.text().split('角速度帧龄')[0] + '阻尼取全场定位 yaw')
        if phase:
            self.live.setText(self.live.text()+'　板端执行模式 %d' % int(data.get('lat_running_mode',-1)))
        if self.file: self.log_path.setText('%d 帧 · %.1f Hz · %s'%(self.count,self.count/max(.01,time.monotonic()-self.t0),self.file.name) + self.peak_text())

    def toggle(self,checked=False,relative=False):
        if self.file: self.close_csv();return
        h=self.host
        if not (self.ready() if relative else self.confirmed()):return
        if h.bluetooth_mode() or getattr(h,'chassis_csv_active',False) or not set(STREAM)<={x['name'] for x in h.table.values()}:
            self.notice.setText('需 USB 和完整专项字段，请先关其他底盘 CSV。');return
        folder=Path(__file__).resolve().parent/'logs'/'lateral'
        try:
            folder.mkdir(exist_ok=True,parents=True)
            self.file=(folder/('lat_%d.csv'%time.time_ns())).open('x',encoding='utf-8-sig',newline='')
            self.writer=csv.writer(self.file)
            self.relative_only=relative
            self.cfg={} if relative else self.values()
            self.writer.writerow(['t','telemetry_received_mono','sample_valid','当前状态',*STREAM,*self.cfg,*FF_COLUMNS])
        except OSError as exc:
            if self.file: self.file.close();self.file=None
            self.notice.setText(str(exc));return
        self.saved=h.telemetry_names,h.fast_telemetry_names
        self.session=h.link
        self.count=0
        self.right_peak = 0.0
        self.ff_peak = [0.0] * 4
        self.t0=time.monotonic()
        self.last=None
        h.chassis_csv_active=True
        h.telemetry_names=STREAM
        h.fast_telemetry_names=STREAM[:12]
        self.record.setText('结束并保存 CSV')
        self.panel.relative_csv.setText('结束并保存横移 CSV')
        h.fill_params()

    def sample(self,fr,received):
        if self.session is not self.host.link or [self.host.id2name.get(i) for i in self.host.sel]!=STREAM or fr[0]==self.last:return
        self.last=fr[0]
        try:
            d=dict(zip(STREAM,fr))
            status={1:'专项去程',2:'专项返程'}.get(d['lat_phase'])
            if not status:
                status='相对移动' if d['base_rel_active'] else '非单测'
            # 同帧限幅后下发值减去原 PID 输出。单位是 C610 指令值，不代表实测电流。
            applied = [d['lat_out%d'%i]-d['lat_pid%d'%i] for i in range(1,5)]
            if d['lat_phase'] in (1, 2) and abs(d['base_body_right']) <= self.cfg.get('lat_speed', 0) + 1:
                self.right_peak = max(self.right_peak, abs(d['base_body_right']))
            if d['lat_phase'] and d['lat_running_mode'] in (2,3):
                self.ff_peak = [max(prev,abs(cur)) for prev,cur in zip(self.ff_peak,applied)]
            self.writer.writerow([received-self.t0,received,1,status,*fr,*self.cfg.values(),*applied])
            self.count+=1
            if self.count%100==0:self.file.flush()
        except OSError as exc:
            self.notice.setText(str(exc));self.close_csv()

    def peak_text(self):
        if self.relative_only:
            return ''
        text = f'  ｜  横移指令峰值 {self.right_peak:.1f} mm/s'
        if self.cfg.get('lat_mode') in (2,3):
            text += '  ｜  本次前馈指令峰值 ID1～4  %d / %d / %d / %d' % tuple(self.ff_peak)
        return text

    def close_csv(self):
        if not self.file:return
        h=self.host
        self.log_path.setText('记录 %d 帧：%s'%(self.count,self.file.name) + self.peak_text())
        try:self.file.close()
        except OSError as exc:self.notice.setText(str(exc))
        self.file=None
        self.record.setText('开始高速 CSV（USB）')
        self.panel.relative_csv.setText('开始横移 CSV（USB）')
        self.notice.setText(self.log_path.text())
        h.telemetry_names,h.fast_telemetry_names=self.saved
        h.chassis_csv_active=False
        if h.link and h.parameters_loaded:h.fill_params()
