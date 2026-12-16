"""面板全量记录：后台写盘，记录所有收到/发送的数据，不向板子多发命令。"""
import csv
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time


def clean(value):
    if isinstance(value,float) and not math.isfinite(value):
        return {'nonfinite':str(value)}
    if isinstance(value,dict):return {str(k):clean(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [clean(v) for v in value]
    return value


class SessionRecorder:
    def __init__(self, root=None):
        root=Path(root) if root else Path(__file__).resolve().parent/'logs'/'full_sessions'
        name=datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-'+str(os.getpid())
        self.directory=root/name
        self.queue=queue.SimpleQueue()
        self.lock=threading.Lock()
        self.closed=False
        self.error=''
        self.sequence=0
        self.written=0
        self.worker=threading.Thread(target=self._run,name='AGV-full-recorder',daemon=True)
        self.worker.start()
        code={}
        for name in ('dbg_panel.py','action_tuner.py','mission_panel.py','session_recorder.py','lateral_panel.py','agv_setup_panel.py'):
            path=Path(__file__).resolve().parent/name
            if path.exists():code[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
        self.record('session_start',pid=os.getpid(),python=sys.executable,argv=list(sys.argv),code_sha256=code)

    def record(self,kind,**fields):
        with self.lock:
            if self.closed or self.error:return False
            self.sequence+=1
            item=dict(sequence=self.sequence,pc_time=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                      monotonic_ns=time.monotonic_ns(),event=kind,**fields)
            self.queue.put(item)
        return True

    def _run(self):
        try:
            self.directory.mkdir(parents=True,exist_ok=False)
            with (self.directory/'events.jsonl').open('w',encoding='utf-8') as events, \
                 (self.directory/'debug.csv').open('w',encoding='utf-8-sig',newline='') as debug, \
                 (self.directory/'operations.csv').open('w',encoding='utf-8-sig',newline='') as actions, \
                 (self.directory/'raw_rx.bin').open('wb') as rx, \
                 (self.directory/'raw_tx.bin').open('wb') as tx:
                writer=csv.writer(actions);writer.writerow(['pc_time','sequence','event','detail'])
                log=csv.writer(debug)
                status=['eye_active','eye_station','eye_step','eye_substep','eye_wait','eye_error',
                        'eye_block','eye_front_x','eye_grab_goal_x','loc_x','loc_y','loc_yaw',
                        'base_rel_active','base_rel_state','lat_phase','route_busy','mis_phase','mis_nav_point',
                        'base_body_right','base_body_front','base_body_turn']
                log.writerow(['pc_time','sequence','event','当前页面','当前状态',*status,'数据与操作_JSON'])
                page=''
                flushed=time.monotonic()
                while True:
                    try:item=self.queue.get(timeout=.25)
                    except queue.Empty:
                        for file in (events,actions,rx,tx,debug):file.flush()
                        continue
                    if item is None:break
                    item=dict(item)
                    if item['event'] in ('raw_rx','tx_wire'):
                        data=item.pop('data');file=rx if item['event']=='raw_rx' else tx
                        item['offset']=file.tell();item['length']=len(data);file.write(data)
                    item=clean(item)
                    events.write(json.dumps(item,ensure_ascii=False,allow_nan=False)+'\n')
                    self.written+=1
                    kind=item['event']
                    if kind=='ui_action' and item.get('page'):page=item['page']
                    if kind not in ('raw_rx','tx_wire'):
                        frame={}
                        detail={k:v for k,v in item.items() if k not in ('sequence','pc_time','monotonic_ns','event')}
                        if kind=='telemetry' and item.get('accepted'):
                            frame=dict(zip(item['names'],item['values']))
                            detail=frame
                        state=''
                        if frame.get('lat_phase'):state='横移专项去程' if frame['lat_phase']==1 else '横移专项返程'
                        elif frame.get('base_rel_active'):state='相对移动'
                        elif frame.get('eye_test_active'):state='单Case'
                        elif frame.get('eye_active'):state={1:'抓取',2:'放置',3:'抓回',4:'暂存',5:'码垛'}.get(frame.get('eye_station'),'站内动作')
                        elif frame.get('route_busy') or frame.get('mis_nav_running'):state='跑点'
                        elif kind=='command_requested' and item.get('command','')[:1] in ('J','A'):state='机构点动指令'
                        elif frame:state='其他或未订阅状态'
                        log.writerow([item['pc_time'],item['sequence'],kind,page,state,
                                      *(frame.get(k,'') for k in status),json.dumps(detail,ensure_ascii=False,separators=(',',':'))])
                    if item['event'] in ('command_requested','tx_wire','ui_action','ui_edit','ui_log','connection'):
                        writer.writerow([item['pc_time'],item['sequence'],item['event'],
                                         json.dumps({k:v for k,v in item.items()if k not in ('pc_time','sequence','event')},ensure_ascii=False)])
                    if item['event'] in ('session_start','catalog','snapshot'):
                        target={'session_start':'manifest.json','catalog':'catalog.json','snapshot':'latest_snapshot.json'}[item['event']]
                        (self.directory/target).write_text(json.dumps(item,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
                    if time.monotonic()-flushed>=.25:
                        for file in (events,actions,rx,tx,debug):file.flush()
                        flushed=time.monotonic()
                for file in (events,actions,rx,tx,debug):file.flush()
        except Exception as error:
            self.error=repr(error)

    def close(self):
        with self.lock:
            if self.closed:return
            self.sequence+=1
            self.queue.put(dict(sequence=self.sequence,pc_time=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                                monotonic_ns=time.monotonic_ns(),event='session_end'))
            self.closed=True;self.queue.put(None)
        self.worker.join(2)
