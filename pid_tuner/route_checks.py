"""只检查运行点启用状态和参数，地图标记不参与路线判定。"""
import math


def check_route(config, point_ids=None):
    results = []
    for row, p in enumerate(config['points'], 1):
        if point_ids is not None and row not in point_ids:
            continue
        if not p['ready'] & 1:
            problem = '目标未启用'
        elif not all(math.isfinite(float(v)) for v in p['target']):
            problem = '目标含无效数值'
        elif p['order'] not in (0, 1):
            problem = '轴顺序无效'
        else:
            continue
        results.append(dict(point=row, text='点%d %s：%s' % (row, p['name'], problem)))
    return results
