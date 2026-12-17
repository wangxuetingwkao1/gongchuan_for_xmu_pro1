"""Vision encoder + actual MCU C with ideal detections and motor feedback.
No camera, ROS, serial hardware or real navigation is exercised.
"""
import argparse, ast, contextlib, io, shutil, subprocess, sys, tempfile, time
from pathlib import Path
from types import SimpleNamespace
ROOT=Path(__file__).resolve().parents[2]
ap=argparse.ArgumentParser()
ap.add_argument('--vision-dir',type=Path,default=ROOT/'reviews/vision_20261217_correct/agv_vision')
args=ap.parse_args();sys.path.insert(0,str(args.vision_dir))
from dataclasses import dataclass
import math, threading
# Compile the original pure encoder methods without importing ROS/runtime YAML.
protocol_tree=ast.parse((args.vision_dir/'agv_vision/serial_protocol.py').read_text(encoding='utf-8-sig'))
selected=[]
for node in protocol_tree.body:
    if not isinstance(node,ast.ClassDef):continue
    if node.name in ('VisionObservationMixin','McuState'):
        selected.append(node)
    elif node.name=='STM32Protocol':
        node.bases=[ast.Name(id='VisionObservationMixin',ctx=ast.Load())]
        node.body=[part for part in node.body if isinstance(part,ast.Assign) or isinstance(part,ast.FunctionDef) and part.name in ('is_connected','_calc_xor','_send_frame','vision_obs_send')]
        selected.append(node)
protocol_ns=dict(dataclass=dataclass,math=math,struct=__import__('struct'),serial=SimpleNamespace(SerialException=OSError))
exec(compile(ast.fix_missing_locations(ast.Module(body=selected,type_ignores=[])),'actual_vision_encoder','exec'),protocol_ns)
STM32Protocol=protocol_ns['STM32Protocol'];McuState=protocol_ns['McuState']
from agv_vision.task_code import parse_task_code
from agv_vision.tasks.manual_step import StepGuard
from agv_vision.tasks.ring_feedback import RingFeedback, serialized

# Import only actual feedback methods, avoiding ROS/YOLO/camera imports.
tree=ast.parse((args.vision_dir/'agv_vision/tasks/ring_place_grab.py').read_text(encoding='utf-8-sig'))
cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='RingPlaceGrabTest')
names={'_consume_step_done','_enter_grab_phase','_finish_grab_centering','_on_step_done'}
subset=ast.ClassDef(name='WireFlow',bases=[],keywords=[],decorator_list=[],body=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in names])
ns=dict(serialized=serialized,time=time,CENTER_RING=2,PHASE_PLACE='place',PHASE_GRAB='grab',PHASE_DONE='done')
exec(compile(ast.fix_missing_locations(ast.Module(body=[subset],type_ignores=[])),'actual_vision_feedback','exec'),ns)
WireFlow=ns['WireFlow']

tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
parts={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
code=parts['MAIN'].split('int main(void){')[0].replace('eye_batch=station==5?2:1;','')+r'''
static void report(void){
 volatile EyeSetting*p=Setting();float x=p->target_v,y=p->target_u;
 if(eye_station==1&&eye_step==3){
  float k=fmaxf(0,fminf(1,(arm_lift_now-eye_grab.observe_lift)/(eye_grab.contact_lift-eye_grab.observe_lift)));
  x+=k*(eye_grab_low_x-x);y+=k*(eye_grab_low_y-y);
 }
 if(eye_station==5&&eye_step==0){x=eye_stack_align_x;y=eye_stack_align_y;}
 printf("S %u %u %u %u %u %u %d %u %.2f %.2f %u\n",eye_active,eye_step,EyeStation_VisionJob(),eye_target_label,eye_target,eye_done,done43,eye_ring,x,y,eye_rx_reason);fflush(stdout);
}
int main(void){
 EyeStation_OnQr("412+321+214+312",15);eye_verify_enable=0;
 char op[4],hex[40];unsigned st,batch;
 while(scanf("%3s",op)==1){
  if(op[0]=='R'){
   assert(scanf("%u %u",&st,&batch)==2);eye_batch=batch;pos.valid=1;pos.yaw=0;pos.t_us=us;reset(st);
  }else if(op[0]=='F'){
   assert(scanf("%39s",hex)==1);uint8_t d[16];unsigned v;
   for(int i=0;i<16;i++){assert(sscanf(hex+2*i,"%2x",&v)==1);d[i]=v;}
   uint8_t checksum=0;for(int i=1;i<14;i++)checksum^=d[i];
   assert(d[0]==0x39&&d[1]==0x35&&d[14]==checksum&&d[15]==0xff);
   plant();EyeLink_Frame(0x35,d+2,12,us);EyeStation_Update();
  }else if(op[0]=='T'){plant();EyeStation_Update();}
  else break;
  report();
 }
 return 0;
}
'''
qr=parse_task_code('412+321+214+312')
frames=[]
protocol=STM32Protocol()
protocol._lock=threading.Lock()
protocol._connected=True
protocol._serial=SimpleNamespace(is_open=True,write=lambda b:(frames.append(bytes(b)) or len(b)),flush=lambda:None)

def new_flow(batch, phase='place'):
    flow=WireFlow()
    flow.phase=phase
    flow.stm32=protocol
    flow.feedback=RingFeedback(2)
    flow.step_guard=StepGuard()
    flow.place_order=tuple(qr[f'batch{batch}_positions'])
    flow.grab_order=flow.place_order
    flow.place_colors=qr[f'batch{batch}_colors']
    flow.ring_colors=dict(zip(flow.place_order,flow.place_colors))
    flow.center_grab_slot=flow.grab_order.index(2)+1
    flow.place_count=flow.place_idx=flow.grab_count=flow.grab_idx=0
    flow.target_ring=flow.place_order[0]
    flow.manual_step=False
    flow._grab_centering=False
    flow._ros_log=lambda _:None
    def reset_observations():
        flow._waiting_done=False
        flow._send_t0=None
        flow.last_mm=None
    flow._reset_ring_state=reset_observations
    reset_observations()
    return flow

with tempfile.TemporaryDirectory(prefix='vision_wire_interop_') as folder:
    p=Path(folder)
    for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:
        shutil.copy2(ROOT/'USER'/name,p/name)
    (p/'host.h').write_text(parts['HEAD'],encoding='utf-8')
    for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:
        (p/name).write_text('#include "host.h"\n',encoding='utf-8')
    (p/'test.c').write_text(code,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
    board=subprocess.Popen([str(p/'test.exe')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
    def exchange(line):
        board.stdin.write(line+'\n');board.stdin.flush()
        out=board.stdout.readline().split()
        assert out and out[0]=='S',(line,out,board.poll())
        vals=list(map(float,out[1:]))
        return dict(zip('active step job label type done sent43 ring x y reason'.split(),vals))
    total=0
    skipped=set()
    try:
        for batch in (1,2):
            flow=new_flow(batch)
            for station in (1,2,3,4 if batch==1 else 5):
                state=exchange(f'R {station} {batch}')
                before=int(state['sent43']);upper_done=0
                if station==3:
                    assert flow.phase=='grab' and flow._grab_centering
                for tick in range(20000):
                    if not state['active']:break
                    if station in (2,3):
                        if station==2:
                            job=flow.place_idx+1;label=flow.target_ring
                        else:
                            job=0 if flow._grab_centering else flow.grab_idx+1
                            label=flow.center_grab_slot if flow._grab_centering else job
                    else:
                        job=upper_done+1
                        if station==4:label=qr['batch1_positions'][upper_done]
                        elif station==5:
                            ground=dict(zip(qr['batch1_positions'],qr['batch1_colors']))
                            label=qr['batch2_colors'].index(ground[upper_done+1])+1
                        else:label=job
                    assert (int(state['job']),int(state['label']))==(job,label),(batch,station,state,job,label)
                    if tick%6==0:
                        protocol.begin_vision_frame((640,480),tick&255)
                        assert protocol.observe(station,job,int(state['type']),label,xy=(state['x'],state['y']))
                        if station in (2,3):flow._waiting_done=True
                        state=exchange('F '+frames[-1].hex())
                        # Motion frames are logged but deliberately not used. Job/label/seq errors fail.
                        if state['reason'] in (10,11):
                            assert station in (2,3,4) and state['reason']==(11 if station==3 else 10)
                            skipped.add(station)
                        else:
                            assert state['reason']==0,(batch,station,state)
                    else:
                        state=exchange('T')
                    count=int(state['sent43'])-before
                    if count>upper_done:
                        assert count==upper_done+1
                        if station in (2,3):
                            flow.feedback.record_state(McuState(20,station,int(state['step']),int(state['job']),int(state['done']),0,0,2,0,time.monotonic_ns()))
                            protocol.is_crane_done=True
                            with contextlib.redirect_stdout(io.StringIO()):
                                assert flow._consume_step_done()
                            if station==3 and count==1:
                                assert flow.grab_count==0 and not flow._grab_centering and state['done']==0
                        upper_done=count
                expected=4 if station==3 else 3
                assert not state['active'] and state['done']==3 and upper_done==expected,(batch,station,state,upper_done)
                total+=upper_done
                print(f'PASS batch{batch} station{station}: 0x43={upper_done}, done=3')
            assert flow.phase=='done' and flow.place_count==3 and flow.grab_count==3
    finally:
        board.stdin.close()
        assert board.wait(timeout=5)==0
    assert skipped=={2,3,4},skipped
    assert total==26,total
    print(f'PASS actual vision 16B encoder + MCU station C: {len(frames)} frames, 26 completions; navigation/camera/real PID excluded')

