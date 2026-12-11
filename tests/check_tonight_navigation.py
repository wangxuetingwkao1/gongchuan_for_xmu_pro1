"""今晚实车入口：两区11点全流程和几何告警策略。"""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from simulation.runtime import Engine


def write(e, name, value):
    e.set(name, value)
    e.tick(.005)


def start_station(e, station):
    for name, value in [('mis_debug_station',station),('mis_debug_enter',1),('mis_next',1)]:
        write(e,name,value)


for area in (1, 2):
    e = Engine()
    try:
        write(e,'nav_area_request',area);write(e,'nav_area_cmd',1)
        assert e.get('nav_start_area') == area
        assert e.get('mis_nav_speed') == 500 and e.get('field_warn_only') == 1
        assert all(p[8] for p in e.data['routes'])
        write(e,'test_send_resp',4)
        assert e.get('manual_tx45_count') == 1
        e.sim_fault(5,1)
        visited=[]
        for _ in range(1600):
            e.tick(.25)
            point = int(e.get('mis_nav_point'))
            if point and (not visited or visited[-1] != point):
                visited.append(point)
            if e.get('mis_phase') == 3 and e.data['peer'][0] == 3:
                break
        assert e.get('mis_phase') == 3 and e.data['peer'][0] == 3, (area,visited,e.data['counts'])
        assert e.sim_count(0) == 8 and e.sim_count(1) == 24
        assert visited == list(range(1,12)), (area,visited)
        assert e.get('nav_fault') == 0
    finally:
        e.close()
print('PASS: both onsite routes visit points 1–11 in order and complete 8 stations / 24 pieces')

e = Engine()
try:
    # Explicit area1 geometry fixture, independent of the onsite boot-area selection.
    write(e,'nav_area_request',1);write(e,'nav_area_cmd',1)
    write(e,'field_warn_only',0)
    write(e,'mis_skip_vision',0)
    e.sim_fault(1,0)
    e.sim_pose(-1400,1000,180)
    start_station(e,4)
    e.tick(.1)
    assert e.get('nav_fault') == 3 and max(map(abs,e.data['wheels'])) < 1
    write(e,'field_warn_only',1)
    write(e,'mis_next',1)
    e.tick(12)
    target = e.data['routes'][4][:3]
    assert e.get('nav_fault') == 0 and e.get('mis_nav_point') == 5
    assert max(abs(value - goal) for value, goal in zip(e.data['pose'], target)) < .5
    write(e,'mis_stop',1)
    e.tick(.5)
    assert max(map(abs,e.data['wheels'])) < 1
finally:
    e.close()
print('PASS: strict collision stop remains optional; switching to warn and next recovers; H still stops')
