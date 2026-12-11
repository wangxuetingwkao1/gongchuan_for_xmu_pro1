"""闭环运行真实控制源文件，检验输出及人为阻断后能否恢复。"""
from pathlib import Path
import math,sys,json
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from simulation.runtime import Engine

def write(e,name,value):e.set(name,value);e.tick(.005)
def start_batch(e,kind=1):write(e,'mis_debug_action',kind);write(e,'mis_debug_visual_start',1)
def start_point(e):
    write(e,'mis_debug_station',1);write(e,'mis_debug_enter',1);write(e,'mis_next',1)

def safe_engine():
    # The measured XY directions and boundary fixtures below belong to start area 1.
    e=Engine()
    write(e,'nav_area_request',1);write(e,'nav_area_cmd',1)
    assert e.get('nav_start_area')==1
    return e

checks=[]
e=safe_engine()
try:
    assert e.get('mis_skip_vision')==1 and e.get('mis_auto_nav')==0
    write(e,'test_send_resp',4)
    assert e.get('mis_skip_vision')==0 and e.get('mis_auto_nav')==1 and e.get('manual_tx45_count')==1
    e.sim_fault(5,1)
    max_wheel=0
    for _ in range(800):
        e.tick(.5);max_wheel=max(max_wheel,*map(abs,e.data['wheels']))
        if e.get('mis_phase')==3:break
    assert e.get('mis_phase')==3 and e.get('mis_station')==8,e.values()
    assert e.get('mis_qr_valid')==1
    assert e.sim_count(0)==8 and e.sim_count(1)==24,e.data['counts']
    assert max_wheel>100 and e.sim_count(2)>1000
    checks.append('上电默认只跑点→0x45统一启动→全流程8站24件、8个39/24个43')
finally:e.close()

e=safe_engine()
try:
    start_point(e)
    for point in range(1,12):
        assert e.get('mis_nav_point')==point
        for _ in range(160):
            e.tick(.25)
            if not e.get('mis_nav_running'):break
        assert not e.get('mis_nav_running') and e.get('nav_fault')==0,(point,e.values())
        old=e.data['pose'][:];e.tick(.25)
        assert max(abs(a-b) for a,b in zip(old,e.data['pose']))<.5
        if point<11:write(e,'mis_next',1)
    assert e.get('mis_phase')==3 and e.sim_count(0)==0 and e.sim_count(1)==0
    checks.append('11个运行点逐点停等，不需要视觉，不自动越过下一点')
finally:e.close()

e=safe_engine()
try:
    start_point(e);e.tick(.1);e.sim_fault(0,0);e.tick(.8)
    assert e.get('mis_wait')==12 and max(map(abs,e.data['wheels']))<1
    before=e.sim_physical(0);e.sim_fault(0,1);e.tick(1)
    assert e.sim_physical(0)<before-20
    checks.append('定位断流停车，恢复后继续导航')
finally:e.close()

e=safe_engine()
try:
    write(e,'grab_place_gim',33)
    start_batch(e)
    for _ in range(3000):
        if e.get('grab_test')==14:break
        e.tick(.005)
    assert e.get('grab_test')==14
    e.sim_fault(1,0)
    for _ in range(400):
        e.tick(.005)
        if e.sim_count(1)==1:break
    angle_name='gimbal_servo.Servo_angle'
    angle=e.get(angle_name)
    home=e.get('grab_home_gim')
    assert e.sim_count(1)==1 and abs(angle-33)<10
    e.sim_frame(0x33,22,-50,2,0)
    e.tick(.05)
    assert e.get('grab_test')==2 and e.get('act_slot')==2 and e.get(angle_name)<home-1
    # The fixture projects camera (22,-50) to gimbal (171.6,-16),
    # and the calibrated home pickup point is (-171.6,6) in body coordinates.
    yaw=math.radians(180+angle-home)
    expected=math.hypot(math.cos(yaw)*171.6+math.sin(yaw)*16+171.6,
                        math.sin(yaw)*171.6-math.cos(yaw)*16-6)
    assert abs(e.get('servo_dbg_dist')-expected)<.025
    assert max(map(abs,e.data['wheels']))>1
    e.tick(.6)
    assert e.get('grab_test')==2 and e.get('servo_dbg_state')==5 and max(map(abs,e.data['wheels']))==0
    checks.append('云台从33度回正时即接下一槽0x33；按接收角换算偏差，断帧后停车')
finally:e.close()

e=safe_engine()
try:
    start_batch(e);e.tick(.05);assert e.get('act_slot')==1
    e.sim_fault(6,3);e.tick(.2)
    assert e.get('servo_dbg_state')==4 and e.get('act_slot')==1 and max(map(abs,e.data['wheels']))<1
    e.sim_fault(6,0);e.tick(.05);e.sim_fault(1,0);e.tick(.8)
    assert e.get('servo_dbg_state')==5 and max(map(abs,e.data['wheels']))<1
    e.sim_fault(1,1);e.tick(25)
    assert e.get('mis_count')==3 and e.get('act_kind')==0
    checks.append('错槽/视觉断流不误抓，恢复后抓满三件')
finally:e.close()

for kind in (2,3,4):
    e=safe_engine()
    try:
        start_batch(e,kind);e.tick(35)
        assert e.get('mis_count')==3 and e.get('act_kind')==0,(kind,e.values())
        checks.append('动作%d独立三件入口完成'%kind)
    finally:e.close()

e=safe_engine()
try:
    e.sim_fault(2,0);e.sim_fault(6,3);start_batch(e);e.tick(.2)
    assert e.get('act_wait')==0 and max(map(abs,e.data['wheels']))>100
    e.tick(6)
    assert e.get('grab_test')==8 and e.get('act_wait')==1 and e.get('mis_count')==0 and max(map(abs,e.data['wheels']))<1
    e.sim_fault(2,1);e.tick(3);assert e.get('act_wait')==0
    checks.append('料盘未到位照常逼近/抓取，到回盘步骤才等待，恢复后放行')
finally:e.close()

e=safe_engine()
try:
    e.sim_fault(3,0);start_batch(e);e.tick(4)
    assert e.get('grab_test')==4 and e.get('act_kind')==1 and e.get('mis_count')==0
    e.sim_fault(3,1);e.tick(25);assert e.get('mis_count')==3
    checks.append('升降未到位不跳步，恢复后完成三件')
finally:e.close()

e=safe_engine()
try:
    e.sim_fault(4,0);start_point(e);e.tick(2)
    assert abs(e.sim_physical(0))<.1 and max(map(abs,e.data['wheels']))>100
    write(e,'mis_stop',1);e.tick(.5)
    assert e.get('mis_phase')==4 and max(map(abs,e.data['wheels']))<1
    checks.append('轮速有输出但车不位移可复现；H仍能停止')
finally:e.close()

e=safe_engine()
try:
    e.sim_fault(1,0);start_batch(e)
    e.sim_frame(0x22,50,0,0);e.tick(3.9)
    assert e.get('mis_search_state')==2 and e.sim_count(0)==1 and e.get('mis_count')==0,e.values()
    assert 49<e.sim_physical(0)<51
    checks.append('原料搜索50mm到位，只有39，不误增作业件数')
finally:e.close()

e=safe_engine()
try:
    write(e,'nav_edit_point',1);write(e,'nav_edit_ready',0);write(e,'nav_edit_cmd',5)
    start_point(e);e.tick(.1)
    assert e.get('nav_fault')==1 and max(map(abs,e.data['wheels']))<1
    write(e,'nav_edit_ready',1);write(e,'nav_edit_cmd',5);write(e,'mis_next',1);e.tick(.5)
    assert e.get('nav_fault')==0 and max(map(abs,e.data['wheels']))>100
    checks.append('目标未启用会拒绝，应用启用位后下一点可恢复')
finally:e.close()

e=safe_engine()
try:
    write(e,'hold_case',2);start_batch(e);e.tick(1)
    assert e.get('act_step')==2 and max(map(abs,e.data['wheels']))<1
    write(e,'hold_case',0);e.tick(25);assert e.get('mis_count')==3
    checks.append('人工冻结步骤可复现，取消冻结后完成')
finally:e.close()

e=safe_engine()
try:
    e.sim_fault(6,1);start_batch(e);e.tick(9)
    assert e.get('mis_count')==1 and e.get('mis_wait')==9
    e.sim_fault(6,0);e.tick(25);assert e.get('mis_count')==3
    checks.append('重复槽去重停车，下一有效槽到来后继续')
finally:e.close()

e=safe_engine()
try:
    e.sim_fault(1,0);start_batch(e);e.sim_frame(0x33,12,-50,0);e.tick(.05)
    assert e.get('mis_wait')==8 and e.get('act_kind')==0
    checks.append('抓取槽号0不能启动，明确进入ID无效等待')
finally:e.close()

e=safe_engine()
try:
    write(e,'base_rel_dx',100);write(e,'base_rel_cmd',1);e.tick(.1)
    assert e.get('base_rel_active')==1 and e.get('act_kind')==0
    write(e,'mis_stop',1);e.tick(.5);assert e.get('base_rel_active')==0
    checks.append('相对单测占用可见，H会同时取消单测')
finally:e.close()

# Boundary scenarios keep the production wheel dispatch in the loop.
e=safe_engine()
try:
    assert e.get('field_guard_enabled')==1 and e.get('field_center_mode')==1
    e.sim_pose(0,0,.3);start_point(e);e.tick(.2)
    assert max(map(abs,e.data['wheels']))>100 and e.get('nav_fault')==0
    checks.append('起始中心0/0及小角差不重复扣车身，可正常发轮速')
finally:e.close()

e=safe_engine()
try:
    # A direct-X first leg crosses the lower-left block; the other axis order is safe.
    write(e,'field_warn_only',0)
    e.sim_pose(-100,500,0);write(e,'mis_nav_speed',200)
    for n,v in [('nav_edit_point',1),('nav_edit_kind',0),('nav_edit_x',-1500),('nav_edit_y',1050),('nav_edit_order',0),('nav_edit_cmd',2)]:write(e,n,v)
    start_point(e);e.tick(.05)
    assert e.get('nav_fault')==3 and e.get('field_hit')==4 and max(map(abs,e.data['wheels']))<1
    for n,v in [('nav_edit_order',1),('nav_edit_cmd',2),('mis_next',1)]:write(e,n,v)
    e.tick(15)
    assert e.get('nav_fault')==0 and abs(e.sim_physical(0)+1500)<1 and abs(e.sim_physical(1)-1050)<1
    checks.append('穿禁区拒绝并显示编号；仅改轴顺序、下一点即可恢复，无故障锁死')
finally:e.close()

e=safe_engine()
try:
    # An old recorded boundary event cannot block a safe inward relative move.
    write(e,'field_warn_only',0)
    write(e,'base_rel_dx',100);write(e,'base_rel_cmd',1);e.tick(.02)
    assert e.get('field_fault')==3
    e.sim_pose(15,100,0)
    write(e,'base_rel_dx',-100);write(e,'base_rel_cmd',1);e.tick(4)
    assert e.get('base_rel_state')==2 and e.sim_physical(0)<-84
    checks.append('定位误差在外框外时，允许向内退回，完成后可继续')
finally:e.close()

e=safe_engine()
try:
    write(e,'field_warn_only',0)
    e.sim_pose(-100,200,0)
    write(e,'base_rel_dx',150);write(e,'base_rel_cmd',1);e.tick(.1)
    assert e.get('base_rel_state')==6 and abs(e.sim_physical(0)+100)<1
    write(e,'base_rel_dx',90);write(e,'base_rel_cmd',1);e.tick(5)
    assert e.get('base_rel_state')==2 and -11<e.sim_physical(0)<-9
    checks.append('越外框的相对移动拒绝；改成范围内目标即可再跑')
finally:e.close()

for check in checks:print('PASS:',check)
print('PASS: %d closed-loop scenarios using production C controllers and wheel dispatch.'%len(checks))
