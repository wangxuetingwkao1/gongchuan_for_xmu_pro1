"""旧路线只转换一次，边界上下限、航向、轴顺序和启用状态不能被改乱。"""
import json
from pathlib import Path
import re
import sys

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'pid_tuner'))
from route_frame import OLD_FRAME, CURRENT_FRAME, current_route

old = dict(frame=OLD_FRAME,
           points=[dict(target=[1100, 0, 90], begin=[20, -30], end=[40, -50], order=1, ready=1)],
           departures=[dict(target=[90, -1050, 180], order=0, ready=0)],
           rectangles=[dict(bounds=[0, 2100, -2100, 0], ready=1)])
new = current_route(old)
assert old['points'][0]['target'] == [1100, 0, 90]
assert new['frame'] == CURRENT_FRAME and current_route(new) == new
assert new['points'][0] == dict(target=[-1100, 0, 90], begin=[-20, 30], end=[-40, 50], order=1, ready=1)
assert new['departures'][0] == dict(target=[-90, 1050, 180], order=0, ready=0)
assert new['rectangles'][0] == dict(bounds=[-2100, 0, 0, 2100], ready=1)

route = json.loads((root / 'pid_tuner/onsite_route.json').read_text(encoding='utf-8'))
assert route['frame'] == CURRENT_FRAME
assert route['points'][0]['target'] == [-1100, 0, 0]
source = (root / 'USER/agv_navigation.c').read_text(encoding='utf-8')
assert len(route['points']) == 11
for point in route['points']:
    match = re.search(r'volatile Action_Pose ' + point['name'] + r' = \{([^}]+)\}', source)
    assert match and [float(x.strip().rstrip('f')) for x in match[1].split(',')] == point['target']
for rect in route['rectangles']:
    x0, x1, y0, y1 = rect['bounds']
    assert x0 < x1 and y0 < y1
print('PASS: route conversion is idempotent; 11 firmware/JSON targets match; scanner X=-1100; bounds remain ordered')
