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

# 调试面板按启停区保存两份路线。旧 onsite_route.json 仅为历史估算备份。
source = (root / 'USER/agv_navigation.c').read_text(encoding='utf-8-sig')
profile = (root / 'USER/agv_route_profiles.c').read_text(encoding='utf-8-sig')
area2 = re.findall(r'\{\{([^{}]+)\},\s*\{(NAV_XY|NAV_YX),\s*([01])U\}\}', profile)

for area in (1, 2):
    route = json.loads((root / f'pid_tuner/onsite_route_area{area}.json').read_text(encoding='utf-8-sig'))
    assert route['frame'] == CURRENT_FRAME and route['start_area'] == area
    assert len(route['points']) == len(area2) == 11
    for row, point in enumerate(route['points']):
        if area == 1:
            name = point['name']
            xyz = re.search(r'volatile Action_Pose ' + name + r' = \{([^}]+)\}', source)[1]
            order, ready = re.search(r'volatile AgvNav_Setting ' + name +
                                     r'_route = \{(NAV_XY|NAV_YX),\s*([01])U\}', source).groups()
        else:
            xyz, order, ready = area2[row]
        assert [float(x.strip().rstrip('f')) for x in xyz.split(',')] == point['target'], (area, point)
        assert int(order == 'NAV_YX') == point['order'] and int(ready) == point['ready'], (area, point)
    for rect in route['rectangles']:
        x0, x1, y0, y1 = rect['bounds']
        if rect['ready']:
            assert x0 < x1 and y0 < y1
        else:
            assert area == 2 and x0 == x1 == y0 == y1 == 0
print('PASS: route conversion idempotent; area1/2 firmware and JSON match all 22 poses, orders and enables')
