"""Actual station + new verification link, including automatic same-target retry and timeout hold."""
from pathlib import Path
import ast,subprocess,tempfile,shutil
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8-sig'))
d={n.targets[0].id:ast.literal_eval(n.value)for n in tree.body if isinstance(n,ast.Assign)and isinstance(n.targets[0],ast.Name)and n.targets[0].id in ('HEAD','MAIN')}
main=d['MAIN'].split('int main(void){')[0]
old='uint8_t Vision_Comm_Send_Data(uint8_t c,const uint8_t*p,uint8_t n){assert(c==0x29&&n==10);(void)p;status29++;return 1;}'
new="""static uint8_t request[6];static int requests;
uint8_t Vision_Comm_Send_Data(uint8_t c,const uint8_t*p,uint8_t n){
 if(c==0x2c){assert(n==6);memcpy(request,p,6);requests++;return 1;}
 assert(c==0x29&&n==10);status29++;return 1;
}"""
assert old in main
main=main.replace(old,new)+r"""
int main(void){
 eye_verify_enable=1;reset(1);
 int old=done43, answered=0, failures=0, timeout_tested=0;
 for(int n=0;n<30000&&eye_active;n++){
  tick(1);
  if(eye_step==12&&eye_verify_state==1&&requests>answered){
   assert(arm_holding==0&&fabsf(arm_lift_now-eye_verify_pose.lift)<1.5f);
   assert(done43-old==eye_done && eye_done==eye_item);
   uint8_t reply[6];memcpy(reply,request,4);reply[4]=request[4];reply[5]=0;
   assert(request[1]==eye_batch&&request[2]==eye_item+1&&request[3]==eye_slot&&request[4]==run_colors[eye_batch-1][eye_item]);
   reply[0]--;assert(!EyeVerify_Frame(reply,6,us));reply[0]++;
   answered=requests;
   if(eye_item==0&&!timeout_tested){
    int before=done43;uint8_t job=eye_job;
    for(int j=0;j<700;j++)tick(1);
    assert(eye_step==12&&eye_verify_state==4&&done43==before&&eye_job==job);
    assert(!EyeVerify_Frame(reply,6,us)); /* A late pass cannot release this item. */
    answered=requests;timeout_tested=1;eye_verify_cmd=1;
   }else if(eye_item>0&&!(failures&(1<<eye_item))){
    uint8_t item=eye_item,job=eye_job,slot=eye_slot,label=eye_target_label;
    uint8_t before_done=eye_done;int before43=done43;
    float entry_x=home_x,entry_y=home_y,front=forward_limit,back=reverse_limit;
    reply[4]=0;reply[5]=1;assert(EyeVerify_Frame(reply,6,us));
    tick(0);assert(eye_step==0&&eye_item==item&&eye_job==job&&eye_slot==slot);
    assert(eye_done==before_done&&done43==before43&&eye_target_label==label);
    assert(eye_verify_state==3&&eye_verify_result==1&&eye_verify_seen==0);
    assert(!EyeVerify_Frame(reply,6,us)); /* Duplicate old failure is ignored. */
    int limit=2000;
    while(eye_step==0&&--limit){tick(0);assert(vx==0&&vy==0);}
    assert(limit>0&&eye_step==1&&fabsf(arm_yaw_now-arm_work_yaw)<.6f);
    assert(fabsf(arm_ext_now-eye_grab.observe_ext)<1.5f);
    assert(fabsf(arm_lift_now-eye_grab.observe_lift)<1.5f);
    assert(home_x==entry_x&&home_y==entry_y&&forward_limit==front&&reverse_limit==back);
    for(int j=0;j<40;j++)tick(0); /* No fresh picture, so no recycled grab. */
    assert(eye_step==1&&done43==before43&&eye_item==item);
    assert(eye_job==job&&eye_slot==slot&&eye_target_label==label);
    failures|=1<<item;
   }else assert(EyeVerify_Frame(reply,6,us));
  }
 }
 assert(!eye_active&&eye_done==3&&done43-old==3&&requests>=6);
 assert(failures==6&&timeout_tested);
 puts("PASS actual grab verification: matching failure returns camera to work angle and retries SAME job/slot/color, including third item; stale frames cannot restart; no early43; timeout holds; fresh-seq reverify; 3 successes");
}
"""
with tempfile.TemporaryDirectory()as dd:
 t=Path(dd)
 for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h']:
  shutil.copy2(ROOT/'USER'/name,t/name)
 (t/'host.h').write_text(d['HEAD'],encoding='utf8')
 for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h']:
  (t/name).write_text('#include "host.h"\n',encoding='utf8')
 (t/'test.c').write_text(main,encoding='utf8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-misleading-indentation','-Wno-unused-function','-I',str(t),str(t/'test.c'),'-lm','-o',str(t/'test.exe')],check=True)
 subprocess.run([str(t/'test.exe')],check=True)
