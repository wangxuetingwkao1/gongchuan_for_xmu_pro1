"""QR to raw material remains a direct XY point in both start areas."""
from pathlib import Path
import math
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'pid_tuner'))
from simulation.runtime import Engine

e = Engine()


def put(name, value):
    e.set(name, value)
    e.tick(.005)


try:
    e.sim_fault(1, 0)
    for area in (1, 2):
        put('mis_reset', 1)
        put('nav_area_request', area)
        put('nav_area_cmd', 1)
        assert e.get('nav_start_area') == area
        put('field_guard_enabled', 0)
        put('mis_skip_vision', 0)
        raw = e.data['routes'][1][:3]
        e.sim_pose(raw[0]-250, raw[1]-300, raw[2])
        before39 = e.get('mis_tx39_count')
        put('mis_debug_station', 2)
        put('mis_debug_enter', 1)
        put('mis_next', 1)
        assert e.get('mis_nav_point') == 2
        assert e.get('nav_stage') == 0
        assert abs(e.get('nav_command_x')-raw[0]) < .002
        assert abs(e.get('nav_command_y')-(raw[1]-300)) < .002
        for _ in range(160):
            e.tick(.10)
            if e.get('mis_phase') == 2:
                break
            assert e.get('mis_tx39_count') == before39
        assert e.get('mis_phase') == 2 and e.get('mis_nav_point') == 2
        assert e.get('mis_tx39_count') == before39+1
        assert math.dist(e.data['pose'][:2], raw[:2]) < 1
    print('PASS: direct QR-to-raw XY point 2 in both areas; one 0x39 at the raw-material point')
finally:
    e.close()
