"""Both real-C route banks: pause after each raw transition, send 0x39 once at the rough point."""
from pathlib import Path
import math
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from simulation.runtime import Engine

e = Engine()


def put(name, value):
    e.set(name, value)
    e.tick(.005)


def wait_for_motion():
    for _ in range(160):
        e.tick(.10)
        assert not e.get('nav_fault')
        if not e.get('mis_nav_running'):
            return
    raise AssertionError('navigation did not complete')


try:
    e.sim_fault(1, 0)
    for area in (1, 2):
        put('mis_reset', 1)
        put('nav_area_request', area)
        put('nav_area_cmd', 1)
        assert e.get('nav_start_area') == area
        for station, point in ((3, 3), (6, 7)):
            put('mis_reset', 1)
            put('field_guard_enabled', 0)
            put('mis_skip_vision', 0)
            put('mis_auto_nav', 0)
            put('nav_turn_first', 0)
            raw, middle, rough = [p[:3] for p in e.data['routes'][point-2:point+1]]
            e.sim_pose(raw[0], raw[1]+30, raw[2])
            origin = e.data['pose'][:2]
            tx39, tx43 = e.sim_count(0), e.sim_count(1)
            put('mis_debug_station', station)
            put('mis_debug_enter', 1)
            put('mis_next', 1)
            assert e.get('mis_nav_point') == point and e.get('nav_phase') == 5
            e.tick(.5)
            assert e.get('nav_phase') == 5 and math.dist(e.data['pose'][:2], origin) < 1
            wait_for_motion()
            assert math.dist(e.data['pose'][:2], middle[:2]) < 1
            yaw_error = (e.data['pose'][2]-rough[2]+180)%360-180
            assert abs(yaw_error) < 1
            assert e.get('mis_nav_point') == point+1 and e.get('mis_wait') == 2
            assert e.sim_count(0) == tx39 and e.sim_count(1) == tx43
            e.tick(.2)
            assert not e.get('mis_nav_running') and math.dist(e.data['pose'][:2], middle[:2]) < 1
            put('mis_next', 1)
            assert e.get('nav_axis') == 0 and not e.get('nav_turning')
            assert abs(e.get('nav_command_x')-rough[0]) < .002
            wait_for_motion()
            assert math.dist(e.data['pose'][:2], rough[:2]) < 1
            assert e.get('mis_phase') == 2 and e.get('mis_nav_point') == point+1
            assert e.sim_count(0) == tx39+1 and e.sim_count(1) == tx43
    print('PASS: both areas and rounds, forced turn first, pause at points 3/7, 0x39 only at points 4/8')
finally:
    e.close()
