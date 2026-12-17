"""S0 response at fixed pose using the actual firmware, a synthetic camera and a lagged base."""
from pathlib import Path
import ast,shutil,subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
tree=ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
d={n.targets[0].id:ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
   and isinstance(n.targets[0],ast.Name) and n.targets[0].id in ('HEAD','MAIN')}
code=d['MAIN'].split('int main(void){')[0].replace('Vec3 Cam_Vec_To_Base(Vec3 v){return v;}',
      'Vec3 Cam_Vec_To_Base(Vec3 v){return (Vec3){v.y,v.x,0};}') + r'''
static float run(int start,int lag,int delay,int bias,int noise){
 pos.x=pos.y=pos.yaw=0;vx=vy=wz=0;reset(5);eye_home_done=1;Enter(0);
 arm_yaw_now=arm_work_yaw;arm_ext_now=eye_stack.observe_ext;arm_lift_now=eye_stack.observe_lift;
 ArmMotor_Hold();gimbal_motor.Speed=ext_motor.Speed=lift_motor.Speed=0;
 transit_started=1;transit_step=4;
 transit_stage=transit_goal=Pose(arm_work_yaw,eye_stack.observe_ext,eye_stack.observe_lift);
 float right=0,omega=0,alpha=5.f/(lag+5.f),x[4001]={0};
 for(int i=0;i<=4000;i++){
  us+=5000;pos.t_us=us;
  right+=alpha*(vy-right);
  omega+=alpha*(wz+bias*.0001f*right-omega);
  pos.y-=right*.005f;pos.yaw+=omega*.005f/DEG2RAD;
  x[i]=start+pos.y+300*pos.yaw*DEG2RAD;
  if(i%10==0){
   int n=noise*((i/10*17)%3-1);
   seq++;frame(4,1,lroundf(eye_stack_align_x+x[i>delay?i-delay:0]+n),
                lroundf(eye_stack_align_y),eye_target_label,1,5);
  }
  EyeStation_Stack();
  if(eye_step==1)return i*.005f;
 }
 return 20;
}
/* Compare only S0 tuning on identical control code. No measured wheel dynamics here.
   20 Hz pictures, 50..150 ms camera delay, 50..150 ms velocity lag, 300 mm lever arm,
   synthetic lateral/yaw coupling of both signs, 0 or +/-1 mm quantization disturbance. */
static float benchmark(int start){
 float sum=0; int count=0;
 for(int lag=50;lag<=150;lag+=50)
  for(int delay=10;delay<=30;delay+=10)
   for(int b=-12;b<=12;b+=6)
    for(int n=0;n<=1;n++){
     float t=run(start,lag,delay,b,n);
     assert(t<20);
     sum+=t;
     count++;
    }
 return sum/count;
}
int main(void){
 const float accel=eye_stack_align_accel,gain=eye_stack_base_gain,dead=eye_stack_align_dead;
 const int start[]={30,100,150};
 for(int k=0;k<3;k++){
  eye_stack_align_accel=80;eye_stack_base_gain=.6f;eye_stack_align_dead=3;
  float old=benchmark(start[k]);
  eye_stack_align_accel=accel;eye_stack_base_gain=gain;eye_stack_align_dead=dead;
  float tuned=benchmark(start[k]);
  printf("S0 simulated %dmm, 90 cases: previous tuning %.3fs -> current %.3fs\n",start[k],old,tuned);
  assert(tuned<old);
 }
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='stack_speed_')as folder:
 p=Path(folder)
 for n in ['eye_station.c','eye_station.h','eye_params.c','arm_preset.c','arm_preset.h','eye_link.c','eye_link.h']:shutil.copy2(ROOT/'USER'/n,p/n)
 (p/'host.h').write_text(d['HEAD'],encoding='utf-8')
 for n in ['rcs.h','agv_actions.h','agv_mission.h','agv_navigation.h','arm_motor.h','coord_tf.h','loc_source.h','screen_hmi.h','vision_cmd.h','route_exec.h','vision_comm.h']:(p/n).write_text('#include "host.h"\n',encoding='utf-8')
 (p/'test.c').write_text(code,encoding='utf-8')
 subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(p),str(p/'test.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
