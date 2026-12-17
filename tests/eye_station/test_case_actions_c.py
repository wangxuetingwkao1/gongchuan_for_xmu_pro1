"""Actual C single-case executor + shared presets with delayed mechanism feedback."""
from pathlib import Path
import ast, shutil, subprocess, tempfile
ROOT = Path(__file__).resolve().parents[2]
tree = ast.parse((ROOT/'tests/eye_station/test_actual_c.py').read_text(encoding='utf-8'))
parts = {node.targets[0].id: ast.literal_eval(node.value) for node in tree.body
         if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
         and node.targets[0].id in ('HEAD', 'MAIN')}
head = parts['HEAD'].replace('#endif', 'extern uint8_t route_busy,route_estop,mech_cal_enabled,mech_cal_state;\nuint8_t MechCal_Enable(uint8_t);\n#endif')
main = parts['MAIN'].split('int main(void){')[0] + r'''
uint8_t route_busy,route_estop,mech_cal_enabled,mech_cal_state;
uint8_t MechCal_Enable(uint8_t x){mech_cal_enabled=x;return 0;}
#include "eye_case_test.c"
static void request(uint8_t s,uint8_t c,uint8_t slot,uint8_t ring){
 eye_test_station=s;eye_test_case=c;eye_test_slot=slot;eye_test_ring=ring;eye_test_cmd=1;
 assert(EyeCaseTest_Update());
}
static void complete(void){
 int n=10000;
 while(eye_test_active&&--n){plant();assert(EyeCaseTest_Update());}
 if(eye_test_state!=2)printf("test station=%u case=%u state=%u err=%u phase=%u\n",eye_test_station,eye_test_case,eye_test_state,eye_test_error,eye_test_phase);
 assert(n>0&&eye_test_state==2&&!eye_test_active);
}
int main(void){
 // No QR task or localization or camera at all.
 eye_setup_ready=eye_task_valid=loc_zeroed=0;pos.valid=0;int wire_done=done43;
 request(1,0,1,1);complete();assert(claw_tar==eye_open_deg);
 eye_grab_min_ext=arm_ext_now+5;request(1,3,1,1);
 assert(eye_test_state==5&&eye_test_error==9);eye_grab_min_ext=0;
 request(1,1,1,1);assert(eye_test_state==4&&!eye_test_active);
 request(1,2,1,1);assert(eye_test_state==4);
 request(1,3,1,1);complete();assert(claw_tar==eye_close_deg&&arm_holding);
 request(1,5,1,1);complete();
 request(1,6,1,1);complete();request(1,7,1,1);complete();assert(claw_tar==160&&!arm_holding);
 request(1,5,1,1);assert(eye_test_state==5&&eye_test_error==8);
 for(int slot=1;slot<=3;slot++){
  request(2,2,slot,slot);complete();assert(claw_tar==eye_place_pick_close_deg&&arm_holding);
  request(2,3,slot,slot);complete();assert(claw_tar==eye_place_pick_close_deg&&arm_holding);
  eye_place_extra_mm=12;
  request(2,4,slot,slot);complete();assert(fabsf(arm_ext_now-eye_place_fixed_ext)<1.5f&&arm_holding);
  assert(fabsf(arm_lift_now-eye_place.contact_lift)<1.5f);arm_holding=0;
 }
 request(4,0,1,1);complete(); // Real temporary-placement defaults now match process placement.
 request(4,3,1,1);complete();assert(fabsf(arm_ext_now-eye_temp.observe_ext)<1.5f);
 request(3,7,2,2);complete();assert(claw_tar==70&&eye_test_ms>=600&&fabsf(arm_ext_now-70)<1.5f);
 request(3,0,2,2);complete();request(3,1,2,2);assert(eye_test_state==4);
 request(3,2,2,2);complete();request(3,3,2,2);complete();
 request(3,4,2,2);complete();assert(arm_holding);request(3,5,2,2);complete();assert(claw_tar==160);
 request(3,6,2,2);complete();
 assert(fabsf(arm_lift_now-eye_back.safe_lift)<1.5f&&fabsf(arm_yaw_now-arm_work_yaw)<.6f);
 assert(fabsf(arm_ext_now)<1.5f&&fabsf(tray_servo.Servo_angle-eye_tray_after_deg[1])<=1);
 // B0 must not lower to the observation height on an unsafe edited preset.
 eye_back.ring_ext[2]=84.26f;request(3,0,3,3);assert(eye_test_error==10&&!eye_test_active);
 eye_back.ring_ext[2]=100;request(3,0,3,3);complete();
 assert(fabsf(arm_yaw_now-(arm_work_yaw-35))<.6f&&fabsf(arm_ext_now-100)<1.5f);
 arm_ext_now=ext_motor.Out_Angle=84.26f;
 for(int step=2;step<=4;step++){
   request(3,step,3,3);assert(eye_test_state==5&&eye_test_error==(step==4?8:10)); /* B4 also requires low lift */
   assert(!arm_holding&&fabsf(arm_lift_now-eye_back.approach_lift)<1.5f);
 }
 arm_ext_now=ext_motor.Out_Angle=100;
 eye_back_min_ext_mm=110;
 request(3,2,3,3);assert(eye_test_error==10);
 eye_back_min_ext_mm=84.27f;
 request(3,2,3,3);complete();
 eye_back_min_ext_mm=110;request(3,4,3,3);assert(eye_test_error==10&&!arm_holding);
 eye_back_min_ext_mm=84.27f;request(3,4,3,3);complete();
 request(3,5,3,3);complete();assert(claw_tar==eye_grab_last_clear_deg);
 request(3,6,3,3);complete();assert(claw_tar==eye_release_deg);
 request(5,1,2,2);complete();assert(arm_holding&&claw_tar==eye_tray_pick_close_deg);
 request(5,2,2,2);complete();assert(fabsf(arm_ext_now-eye_stack_view_ext)<1.5f);
 eye_stack_extra_mm=10;float before=arm_ext_now;
 request(5,3,2,2);complete();assert(fabsf(arm_ext_now-eye_stack_view_ext)<1.5f&&fabsf(arm_ext_now-before)<1.5f&&arm_holding);
 arm_holding=0;
 // Single test ownership blocks normal starts and calibrator/route arbitration uses Owns.
 request(1,0,1,1);assert(eye_test_active&&EyeStation_Owns());
 eye_cmd=1;EyeCaseTest_Update();assert(eye_cmd==0&&!eye_active);
 eye_test_cmd=2;EyeCaseTest_Update();assert(eye_test_state==3&&!eye_test_active);
 assert(ext_motor.Out_Angle==arm_ext_now&&lift_motor.Out_Angle==arm_lift_now);
 eye_active=1;request(1,0,1,1);assert(eye_test_error==1&&!eye_test_active);eye_active=0;
 mech_cal_enabled=1;mech_cal_state=1;request(1,0,1,1);assert(eye_test_error==1);mech_cal_state=0;
 request(1,0,1,1);assert(!mech_cal_enabled);mis_stop=1;EyeCaseTest_Update();assert(eye_test_state==3);mis_stop=0;
 request(1,0,1,1);arm_feedback_ok=0;EyeCaseTest_Update();assert(eye_test_error==2&&!eye_test_active);arm_feedback_ok=1;
 request(1,0,1,1);us+=13000000;EyeCaseTest_Update();assert(eye_test_error==7&&!eye_test_active);
 assert(done43==wire_done&&eye_done==0&&vx==0&&vy==0&&wz==0);
 puts("PASS actual C case checks: no camera/task/loc, all mechanical paths, actual close/release gates, selected slots/rings, separate taught poses, busy/stop/loss/timeout, no chassis or43/progress");
 return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='eye_case_checks_') as directory:
    tmp=Path(directory)
    for name in ['eye_station.c','eye_params.c','eye_link.c','arm_preset.c','eye_station.h','eye_link.h','arm_preset.h','eye_case_test.c','eye_case_test.h']:
        shutil.copy2(ROOT/'USER'/name,tmp/name)
    (tmp/'host.h').write_text(head,encoding='utf-8')
    for name in ['rcs.h','arm_motor.h','loc_source.h','coord_tf.h','agv_mission.h','agv_actions.h','vision_cmd.h','screen_hmi.h','vision_comm.h','mechanism_control.h','agv_navigation.h','route_exec.h','mech_calibration.h']:
        (tmp/name).write_text('#include "host.h"\n',encoding='utf-8')
    (tmp/'test.c').write_text(main,encoding='utf-8')
    subprocess.run(['gcc','-std=c11','-Wall','-Werror','-Wno-unused-function','-I',str(tmp),str(tmp/'test.c'),'-lm','-o',str(tmp/'test.exe')],check=True)
    subprocess.run([str(tmp/'test.exe')],check=True)
