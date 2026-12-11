"""Production mission must return to the selected area's point11, retaining the selection across reset."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from simulation.runtime import Engine
e=Engine()
def put(name,value):e.set(name,value);e.tick(.005)
try:
    put('nav_area_request',1);put('nav_area_cmd',1)
    assert e.get('nav_start_area')==1
    original=e.sim_route(10,0),e.sim_route(10,1)
    put('nav_area_request',2);put('nav_area_cmd',1)
    assert e.get('nav_start_area')==2
    put('field_guard_enabled',0)
    for index,target in [(10,(-120,100,0)),(11,(-35,45,0))]:
        for n,v in [('nav_edit_point',index),('nav_edit_kind',0),('nav_edit_order',0),
                    ('nav_edit_x',target[0]),('nav_edit_y',target[1]),('nav_edit_yaw',target[2]),('nav_edit_cmd',2)]:put(n,v)
    e.sim_pose(0,0,0)
    put('mis_skip_vision',0);put('mis_auto_nav',1);put('mis_debug_station',8);put('mis_debug_enter',1)
    for _ in range(80):
        e.tick(.25)
        if e.get('mis_phase')==3:break
    assert e.get('mis_phase')==3 and e.get('mis_station')==8,e.values()
    assert abs(e.sim_physical(0)+35)<1 and abs(e.sim_physical(1)-45)<1,e.data['pose']
    put('mis_reset',1)
    assert e.get('nav_start_area')==2 and abs(e.sim_route(10,0)+35)<.01
    put('nav_area_request',1);put('nav_area_cmd',1)
    assert e.get('nav_start_area')==1
    assert abs(e.sim_route(10,0)-original[0])<.01 and abs(e.sim_route(10,1)-original[1])<.01
    print('PASS: real-C return transition10 -> selected area2 point11; final XY reached; reset retains area; area1 return point restored')
finally:e.close()
