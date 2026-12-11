"""四状态机：料盘冻结时仍有逼近输出，仅在取/回盘前等待。"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from simulation.runtime import Engine


def write(e,name,value):
    e.set(name,value)
    e.tick(.005)


for kind in (1,2,3,4):
    e=Engine()
    try:
        e.sim_fault(2,0)
        e.sim_fault(6,3)
        write(e,'mis_debug_action',kind)
        write(e,'mis_debug_visual_start',1)
        e.tick(.2)
        assert e.get('act_kind')==kind and e.get('act_slot')==3
        assert e.get('act_wait')==0 and max(map(abs,e.data['wheels']))>100,(kind,e.data['wheels'])
        assert abs(e.get('tray_tar')-e.get('tray_servo.Servo_angle'))>100
        e.tick(8)
        expected_step=8 if kind in (1,4) else 3
        assert e.get('act_wait')==1 and e.get('act_step')==expected_step,(kind,e.get('act_step'))
        assert e.get('mis_count')==0 and e.sim_count(1)==0
        assert max(map(abs,e.data['wheels']))<1
        # Place/stack cannot reach into the rotating tray; grab/back may pick up from ground first.
        if kind in (2,3):
            assert abs(e.get('ext.Out_Angle'))<.01 and abs(e.get('lift.Out_Angle'))<.01
        e.sim_fault(2,1)
        # 第一个槽强制3，后续明确发未使用的1、2，不能误把3再算一件。
        for completed,next_slot in ((1,1),(2,2),(3,0)):
            for _ in range(800):
                e.tick(.05)
                if e.get('mis_count')==completed:
                    break
            assert e.get('mis_count')==completed,(kind,completed,e.get('mis_count'))
            e.sim_fault(6,next_slot)
        assert e.get('mis_count')==3 and e.get('act_kind')==0,(kind,e.get('mis_count'))
        assert e.sim_count(1)==3
    finally:
        e.close()
print('PASS: all4 approach immediately with frozen tray; proper3/8 interaction barriers; tray recovery completes3pieces, exactly3x43')

e=Engine()
try:
    write(e,'mis_debug_action',2)
    write(e,'mis_debug_visual_start',1)
    for _ in range(400):
        e.tick(.025)
        if e.get('act_tray_next'):
            break
    assert e.get('act_tray_next')==1
    e.sim_fault(2,0)  # freeze only the speculative next-slot turn
    for _ in range(100):
        e.tick(.025)
        if e.get('mis_count')==1:
            break
    assert e.get('mis_count')==1
    assert abs(e.get('tray_tar')-e.get('tray_servo.Servo_angle'))>1
    e.tick(.2)
    assert e.get('act_kind')==2 and e.get('act_wait')==0
    assert max(map(abs,e.data['wheels']))>50
finally:
    e.close()
print('PASS: place next-slot preposition cannot hold old tail or prevent next approach')
