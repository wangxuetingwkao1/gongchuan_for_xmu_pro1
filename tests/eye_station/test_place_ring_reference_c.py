"""Actual C: three-ring capture, per-piece visual re-reference, hold baseline and stack labels."""
from pathlib import Path
import ast, shutil, subprocess, tempfile
ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
parts = {n.targets[0].id: ast.literal_eval(n.value) for n in tree.body
         if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
code = parts['MAIN'].split('int main(void){')[0] + r'''
static float bias_x,bias_y;
static void ring_camera(uint8_t ring,uint8_t flags){
 seq++;
 int x=lroundf(eye_align_x)+(ring-2)*80+lroundf(pos.x-bias_x);
 int y=lroundf(eye_align_y)+(ring-2)*7+lroundf(pos.y-bias_y);
 frame(2,flags,x,y,ring,EyeStation_VisionJob(),eye_station);
}
static void vision_tick(void){
 plant();
 if(us%30000==0){
  if(eye_step==0){for(uint8_t ring=1;ring<=3;ring++)ring_camera(ring,1);}
  else ring_camera(eye_ring,1);
 }
 EyeStation_Update();
}
static void new_place(uint8_t station){
 reset(station);bias_x=bias_y=0;pos.x=pos.y=pos.yaw=0;
 arm_yaw_now=arm_work_yaw;arm_ext_now=Setting()->observe_ext;arm_lift_now=Setting()->observe_lift;
 ArmMotor_Hold();eye_home_done=1;transit_started=0;
}
int main(void){
 EyeStation_OnQr("412+321+214+312",15);
 new_place(2);
 int old43=done43,n=5000;
 while(!(eye_step==0&&eye_substep==1)&&--n)vision_tick();
 assert(n&&done43==old43&&eye_target_label==2);
 assert(eye_place_ref_mask==0);
 // Wrong station/job/invalid observations cannot complete the reference set.
 seq++;frame(2,1,-70,1,1,EyeStation_VisionJob(),4);assert(eye_rx_reason==5);
 seq++;frame(2,1,-70,1,1,2,2);assert(eye_rx_reason==4);
 ring_camera(1,1);assert(eye_rx_reason==0&&eye_object.label==2);
 ring_camera(2,1);ring_camera(3,0);EyeStation_Update();
 assert(eye_step==0&&eye_substep==1&&eye_place_ref_mask==3);
 // Ring2 duplicate must not be refreshed by auxiliary ring frames.
 uint32_t count=eye_ring_view[0].count;seq=eye_ring_view[0].seq;
 frame(2,1,999,999,1,EyeStation_VisionJob(),2);assert(eye_rx_reason==8&&eye_ring_view[0].count==count);
 seq=eye_ring_view[2].seq;ring_camera(3,1);EyeStation_Update();
 assert(eye_step==1&&eye_place_ref_mask==7&&eye_ring==3&&eye_target_label==3);
 assert(eye_place_ref_x[0]!=eye_place_ref_x[1]&&eye_place_ref_x[1]!=eye_place_ref_x[2]);
 float refs_x[3],refs_y[3],fixed_ext[3],fixed_yaw[3];
 for(int i=0;i<3;i++){refs_x[i]=eye_place_ref_x[i];refs_y[i]=eye_place_ref_y[i];fixed_ext[i]=eye_place.ring_ext[i];fixed_yaw[i]=eye_place.ring_yaw[i];}
 uint8_t injected[3]={0},aligned[3]={0};
 n=22000;
 while(eye_active&&eye_step<250&&--n){
  if(eye_step==1&&!injected[eye_item]){
   float next_x=(eye_item+1)*25.f,next_y=(eye_item+1)*-17.f;
   pos.x+=next_x-bias_x+9;pos.y+=next_y-bias_y-7;
   bias_x=next_x;bias_y=next_y;injected[eye_item]=1;
  }
  uint8_t previous_step=eye_step,previous_item=eye_item;
  vision_tick();
  if(previous_step==1&&eye_step==2){
   assert(eye_item==previous_item&&done43==old43+eye_item);
   assert(fabsf(pos.x-bias_x)<2.1f&&fabsf(pos.y-bias_y)<2.1f);
   assert(fabsf(home_x-pos.x)<.01f&&fabsf(home_y-pos.y)<.01f);
   assert(eye_place_align_x==refs_x[eye_ring-1]&&eye_place_align_y==refs_y[eye_ring-1]);
   aligned[eye_item]=1;
  }
  for(int i=0;i<3;i++){
   assert(eye_place_ref_x[i]==refs_x[i]&&eye_place_ref_y[i]==refs_y[i]);
   assert(eye_place.ring_ext[i]==fixed_ext[i]&&eye_place.ring_yaw[i]==fixed_yaw[i]);
  }
 }
 if(eye_active)printf("stuck P%d sub%d item%d block%d error%d\n",eye_step,eye_substep,eye_item,eye_block,eye_error);
 assert(n>0&&!eye_active&&done43==old43+3&&aligned[0]&&aligned[1]&&aligned[2]);
 // New station must not reuse preceding station's image references.
 new_place(4);assert(!eye_place_ref_mask&&!eye_ring_view[0].count);
 n=5000;while(eye_step!=1&&--n)vision_tick();assert(n&&eye_place_ref_mask==7);
 eye_step=1;EyeStation_CoarseDone();assert(eye_step==1&&eye_target_label==eye_ring);
 // Stack must use the current piece slot at start AND after coarse search.
 reset(5);assert(eye_ring==1&&eye_target_label==eye_slot&&eye_slot!=TraySlotForColor(storage_color[1]));
 EyeStation_CoarseDone();assert(eye_step==0&&eye_target_label==eye_slot);
 for(uint8_t item=0;item<3;item++){
  eye_item=item;NewItem();Enter(0);assert(eye_ring==item+1&&eye_target_label==eye_slot);
  EyeStation_CoarseDone();assert(eye_target_label==eye_slot&&eye_ring==item+1);
 }
 puts("PASS actual C: capture three independent ring XY; per-piece 3/2/1 visual correction with GPS bias; fixed poses unchanged; exactly three43; temp reset; coarse return; stack 1/2/3 slot mapping");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='place_ring_') as directory:
 tmp=Path(directory)
 for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:
  shutil.copy2(ROOT/'USER'/name,tmp/name)
 (tmp/'host.h').write_text(parts['HEAD'],encoding='utf-8')
 for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:
  (tmp/name).write_text('#include "host.h"\n',encoding='utf-8')
 (tmp/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-misleading-indentation','-Wno-unused-function','-I',str(tmp),str(tmp/'test.c'),'-lm','-o',str(tmp/'test.exe')],check=True)
 subprocess.run([str(tmp/'test.exe')],check=True)
