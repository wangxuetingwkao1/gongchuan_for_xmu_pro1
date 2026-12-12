"""Run actual vision flow methods against current station C and delayed motor feedback.

No camera, YOLO inference, ROS or real serial is opened. Detection measurements are
synthetic; protocol encoding, flow transitions and MCU station code are real.
"""
import ast
import argparse
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import types
from unittest.mock import Mock, patch

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--mcu', type=Path, default=Path(r'C:\Users\16844\Desktop\agv_stm32_eye_hand_stations_20261209'))
parser.add_argument('--vision', type=Path, default=Path(r'C:\Users\16844\Documents\Codex\2026-10-19\c-users-16844-desktop-downloads-agv\review_vision_20261212\agv_vision_pro-main\agv_vision'))
options = parser.parse_args()
MCU, VISION = options.mcu, options.vision
sys.path.append(r'C:\Users\16844\Documents\AGVPanel\venv\Lib\site-packages')
sys.path[:0] = [str(VISION), str(VISION / 'test')]
for name in ('termios', 'tty'):
    sys.modules[name] = types.ModuleType(name)  # Linux terminal UI is not exercised.
os.environ['PATH'] = r'D:\BaiduNetdiskDownload\MinGW\bin;' + os.environ['PATH']
import numpy as np
from agv_vision.serial_protocol import STM32Protocol
from agv_vision.tasks import turntable_grab as tt, ring_place_grab as rp
from agv_vision.tasks.stack_place import StackPlaceFlow, parse_args as stack_args
from test_ring_place_grab import RingPlacementObservationTests
from agv_vision.ring_process_task import RingProcessTask

SERVER = r'''
int main(void){
 char command,hex[100];int station,batch,n;
 while(scanf(" %c",&command)==1){
  if(command=='I'){
   scanf("%d %d",&station,&batch);
   eye_cmd=3;EyeStation_Update();ArmPreset_Cancel();arm_holding=0;
   pos=(Loc_Pose){0,0,0,0,1,0};us=1000000;loc_zeroed=arm_feedback_ok=1;
   arm_work_yaw=-155;arm_yaw_now=arm_ext_now=arm_lift_now=0;ArmMotor_Hold();
   eye_setup_ready=eye_task_valid=1;eye_auto_back=0;mis_stop=act_kind=0;
   EyeStation_OnQr("123+123+321+321",15);
   eye_station=station;eye_batch=batch;eye_cmd=1;EyeStation_Update();
  }else if(command=='F'){
   scanf("%99s",hex);uint8_t data[16],checksum=0;
   for(int i=0;i<16;i++){unsigned x;sscanf(hex+2*i,"%2x",&x);data[i]=x;}
   for(int i=1;i<14;i++)checksum^=data[i];
   assert(data[0]==0x39&&data[1]==0x35&&data[15]==0xff&&data[14]==checksum);
   EyeLink_Frame(0x35,data+2,12,us);
   continue;
  }else if(command=='T'){
   scanf("%d",&n);for(int i=0;i<n;i++){plant();EyeStation_Update();}
  }else return 0;
  printf("%u %u %u %u %u %u %u %u %d %u\n",eye_step,eye_substep,eye_target_label,
   EyeStation_VisionJob(),eye_done,eye_error,eye_rx_reason,eye_active,done43,eye_teach_mask);
  fflush(stdout);
 }
 return 0;
}
'''


class Mcu:
    instances = []
    def __init__(self, exe, station, batch=1):
        self.process = subprocess.Popen([str(exe)], stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE, text=True)
        self.instances.append(self)
        self.state = self.command(f'I {station} {batch}')

    def command(self, command):
        self.process.stdin.write(command + '\n')
        self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('MCU simulator terminated')
        return list(map(int, line.split()))

    def tick(self, frames=()):
        for frame in frames:
            if len(frame) == 16 and frame[1] == 0x35:
                self.process.stdin.write('F ' + frame.hex() + '\n')
        self.state = self.command('T 4')  # 20 ms, firmware still runs in 5ms ticks.
        return self.state

    def close(self):
        if self.process.poll() is None:
            self.process.stdin.close()
            self.process.wait(timeout=5)


def protocol():
    obj = STM32Protocol()
    obj._connected = True
    obj._serial = Mock(is_open=True, write=Mock(side_effect=len))
    return obj


def frames(p):
    sent = [c.args[0] for c in p._serial.write.call_args_list]
    p._serial.write.reset_mock()
    return sent


def feedback(p, old, state):
    if state[8] > old:
        p._parse_rx_buffer(bytearray(b'\x43\xff\xff\x43' * (state[8] - old)))
    return state[8]


def run(exe):
    result = {}
    image = np.zeros((480, 640, 3), np.uint8)
    now = [10.0]
    p = protocol()
    args = tt.parse_args(['--order', '1', '2', '3', '--task', '123+123', '--no-ros'])
    args.order = [1, 2, 3]  # Same explicit override as task_manager_node_manual.
    args.count = 3
    args.task_map = {1: 1, 2: 2, 3: 3}
    with patch.object(tt, 'YoloDetector'), patch.object(tt, 'open_camera'):
        flow = tt.MergeTurntableLoop(args, protocol=p)
    flow.detector.detect_all.return_value = [dict(color_id=c, cy=100, conf=1., box=(10,10,30,30)) for c in (1,2,3)]
    flow.detector.box_width_to_mm.return_value = (4., 8., 200.)
    flow._alignment_center = lambda points: (-1., 39., 200.)
    mcu = Mcu(exe, 1)
    done = 0
    trace = []
    sent_types = {}
    with patch.object(tt.time, 'time', side_effect=lambda: now[0]):
        for i in range(5000):
            now[0] += .02
            flow.step_frame(image)
            packets = frames(p)
            for f in packets:
                key = str((f[4] >> 4, f[4] & 15, f[5]))
                sent_types[key] = sent_types.get(key, 0) + 1
            state = mcu.tick(packets)
            if not trace or trace[-1][1] != state[0]:trace.append([round(i*.02,2),state[0],state[6]])
            done = feedback(p, done, state)
            if not state[7] or state[5]:
                break
    result['grab_current_3s_debounce'] = {'mcu': state, 'vision_done': flow.done_count,
                             'vision_phase': flow.phase, 'seconds': round(i*.02, 2),
                             'trace':trace, 'sent_types':sent_types}
    assert state[4] == 2 and flow.done_count == 1 and state[6] == 4, result['grab_current_3s_debounce']
    flow.close(); mcu.close()

    # Proposed shortened debounce only in simulation; the ZIP is not modified.
    p = protocol()
    with patch.object(tt, 'YoloDetector'), patch.object(tt, 'open_camera'):
        flow = tt.MergeTurntableLoop(args, protocol=p)
    flow.detector.detect_all.return_value = [dict(color_id=c, cy=100, conf=1., box=(10,10,30,30)) for c in (1,2,3)]
    flow.detector.box_width_to_mm.return_value = (4.,8.,200.)
    flow._alignment_center = lambda points: (-1.,39.,200.)
    mcu = Mcu(exe,1); done = 0
    with patch.object(tt.time,'time',side_effect=lambda:now[0]), patch.object(tt,'CRANE_DONE_DEBOUNCE',.05):
        for i in range(5000):
            now[0] += .02; flow.step_frame(image)
            state = mcu.tick(frames(p)); done = feedback(p,done,state)
            if not state[7] or state[5]:break
    result['grab_proposed_50ms_debounce']={'mcu':state,'vision_done':flow.done_count,'seconds':round(i*.02,2)}
    assert state[4] == flow.done_count == 3 and not state[5],result['grab_proposed_50ms_debounce']
    flow.close();mcu.close()

    # Grab-back follows task order with slot/job advancing on the real 43 packet.
    p = protocol()
    args_back = rp.parse_args(['--colors','1','2','3','--positions','1','2','3','--grab-colors','1','2','3','--ring-id-mode','tracking','--res','640'])
    with patch.object(rp,'create_material_detector'), patch('agv_vision.ring_process_task.RingIdentityVision'):
        flow = RingProcessTask(args_back, protocol=p)
    flow.phase=rp.PHASE_GRAB;flow.grab_idx=0;flow.target_ring=flow.grab_order[0]
    flow.material_detector.detect_all.return_value=[dict(color_id=c,conf=1.,cy=110,box=(100,100,120,120)) for c in (1,2,3)]
    flow.material_detector.box_width_to_mm.return_value=(-1.,7.,200.)
    p._parse_rx_buffer(bytearray(b'\x43\xff\xff\x43'))
    early_43_handled=flow._consume_step_done('抓取')
    assert not early_43_handled and not p.is_crane_done
    mcu=Mcu(exe,3);done=0
    for i in range(5000):
        p.begin_vision_frame((640,480));flow.step_grab(image)
        state=mcu.tick(frames(p));done=feedback(p,done,state)
        if not state[7] or state[5]:
            if p.is_crane_done:flow._consume_step_done('抓取')
            break
    result['grab_back_three']={'mcu':state,'vision_grab_count':flow.grab_count,'phase':flow.phase,'early_manual43_ignored':not early_43_handled}
    assert state[4]==flow.grab_count==3 and not state[5],result['grab_back_three']
    flow.close();mcu.close()

    # Reference circle is only generated with three different material detections.
    p = protocol()
    with patch.object(tt, 'YoloDetector'), patch.object(tt, 'open_camera'):
        flow = tt.MergeTurntableLoop(args, protocol=p)
    flow.detector.detect_all.return_value = [dict(color_id=1, cy=100, conf=1., box=(10,10,30,30))]
    flow.detector.box_width_to_mm.return_value = (4.,8.,200.)
    for _ in range(8):flow.step_frame(image)
    sent = frames(p)
    result['grab_missing_circle'] = {'material_frames': sum((f[4]>>4)==1 for f in sent),
                                     'circle_frames': sum((f[4]>>4)==6 for f in sent)}
    assert result['grab_missing_circle']['circle_frames'] == 0
    flow.close()

    # Real process flow switches away from ring2 using pixels, without MCU readiness.
    args = rp.parse_args(['--colors','1','2','3','--positions','1','2','3','--grab-colors','1','2','3','--ring-id-mode','tracking','--res','640'])
    p = protocol()
    with patch.object(rp, 'create_material_detector'), patch('agv_vision.ring_process_task.RingIdentityVision'):
        flow = RingProcessTask(args, protocol=p)
    flow.identity.rois = []
    flow._slot_px = {1:(200,240),2:(320,240),3:(440,240)}
    flow._slot_depths = {}
    # Force known metric observations; pixel reference is already centered.
    flow.target_filter.update = lambda value: value
    mcu = Mcu(exe, 2)
    for i in range(800):
        p.begin_vision_frame((640,480))
        flow.step_place({'detected':True}, {1:(-1.,-4.),2:(-1.,-4.),3:(-1.,-4.)})
        state = mcu.tick(frames(p))
        if state[5]:break
    result['place_reference_race'] = {'mcu':state,'vision_ring':flow.target_ring,
                                      'vision_waiting':flow._waiting_done,'centering_active':flow.centering.active}
    assert state[0] == 251 and state[5] == 14 and state[4] == 0
    flow.close();mcu.close()

    # Reference alignment is completed first to isolate the per-item handoff.
    # The ZIP's pixel-only initial ALIGN still needs the same reference fix as placement.
    mcu = Mcu(exe,5,2);p = protocol()
    for i in range(1000):
        p.begin_vision_frame((640,480));p.observe(5,1,4,2,xy=(-1.,-4.))
        state=mcu.tick(frames(p))
        if state[0]==1:break
    assert state[0]==1
    args=stack_args(['--dry-run','--first-round-colors','1','2','3','--first-round-positions','1','2','3','--slot-colors','3','2','1'])
    flow=StackPlaceFlow(args,p,emit=lambda _:None,clock=lambda: now[0])
    flow.phase='SEND';flow.centering.frames=3
    candidates=[(dict(color_id=c,cx=320,cy=240,box=(300,220,340,260)),(-3.,8.,200.)) for c in (1,2,3)]
    done=0;first_ack_mask=None;first_record_done=None
    for i in range(3000):
        now[0]+=.02;flow.step(candidates)
        state=mcu.tick(frames(p))
        if state[9] and first_record_done is None:first_record_done=state[8]
        if state[8] and first_ack_mask is None:first_ack_mask=state[9]
        done=feedback(p,done,state)
        if not state[7] or state[5]:
            if p.is_crane_done:flow.step(candidates)
            break
    result['stack_current_per_item']={'mcu':state,'vision_phase':flow.phase,'vision_placed':flow.place_count,
        'received_43':done,'first_record_had_43':first_record_done,'first_43_teach_mask':first_ack_mask,
        'note':'reference alignment primed; current ZIP per-item flow is otherwise unchanged'}
    assert state[4]==flow.place_count==done==3 and state[9]==7 and not state[5]
    assert first_record_done==0 and first_ack_mask==1
    mcu.close()

    # Proposed contract, NOT the current ZIP: keep ring2 during fixed placement;
    # during stack teaching use station/case/job already present in 0x29.
    for station,batch,name in ((2,1,'place_proposed_ring2_policy'),(5,2,'stack_proposed_state29_policy')):
        p=protocol();mcu=Mcu(exe,station,batch);completed=0
        for i in range(5000):
            st=mcu.state;job=st[3]
            if job:
                if station==2:typ,label,xy=2,2,(-1.,-4.)
                else:
                    typ=4;label=2 if st[0]==0 else 4-job
                    xy=(-1.,-4.) if st[0]==0 else (-3.,8.)
                p.begin_vision_frame((640,480));p.observe(station,job,typ,label,xy=xy)
            state=mcu.tick(frames(p));completed=feedback(p,completed,state)
            if not state[7] or state[5]:break
        result[name]={'mcu':state,'received_43':completed,'note':'proposed producer policy, not current ZIP'}
        assert state[4]==completed==3 and not state[5],result[name]
        if station==5:assert state[9]==7
        mcu.close()
    return result


def main():
    tree=ast.parse((MCU/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
    data={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
          and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
    with tempfile.TemporaryDirectory(prefix='vision_mcu_review_') as folder:
        tmp=Path(folder)
        for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:
            shutil.copy2(MCU/'USER'/name,tmp/name)
        (tmp/'host.h').write_text(data['HEAD'],encoding='utf-8')
        for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:
            (tmp/name).write_text('#include "host.h"\n',encoding='utf-8')
        (tmp/'server.c').write_text(data['MAIN'].split('int main(void){')[0]+SERVER,encoding='utf-8')
        subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(tmp),str(tmp/'server.c'),'-lm','-o',str(tmp/'server.exe')],check=True)
        log=io.StringIO()
        try:
            with contextlib.redirect_stdout(log):result=run(tmp/'server.exe')
        finally:
            for instance in Mcu.instances: instance.close()
            (MCU/'docs/eye_station/VISION_CROSS_SIM_20261212.log').write_text(log.getvalue(),encoding='utf-8')
        out=MCU/'docs/eye_station'
        (out/'VISION_CROSS_SIM_20261212.log').write_text(log.getvalue(),encoding='utf-8')
        (out/'VISION_CROSS_SIM_20261212.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    main()
