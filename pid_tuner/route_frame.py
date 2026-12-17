"""旧路线转到当前实测坐标：XY取反，yaw、轴顺序和启用状态不变。"""
import copy

OLD_FRAME = 'field_x_up_y_left_initial_body_center'
CURRENT_FRAME = 'field_xy_reversed_initial_body_center'


# 主表保留11行；点3、7只兼容旧表，不参与实际运行。
POINTS = (
    ('qr_point', '1 扫码区', -90, 0),
    ('material_1', '2 原料①', 0, 1),
    ('raw_exit_1', '3 原料→粗加工过渡①', 180, 1),
    ('process_1', '4 粗加工①', 180, 0),
    ('storage_1', '5 暂存①', 90, 1),
    ('material_2', '6 原料②', 0, 0),
    ('raw_exit_2', '7 原料→粗加工过渡②', 180, 1),
    ('process_2', '8 粗加工②', 180, 0),
    ('storage_2', '9 码垛', 90, 1),
    ('to_start', '10 返程过渡', 90, 0),
    ('start_point', '11 返回所选启停区', 0, 1),
)
TRANSITION_ROWS = (2, 6)
ROUTE_SCHEMA = 2
ROUTE_SNAPSHOT_VERSION = 5
LEGACY_POINTS = (
    'qr_point', 'qr_exit', 'material_1', 'process_1', 'to_storage_1', 'storage_1',
    'to_material_2', 'material_2', 'process_2', 'to_storage_2', 'storage_2', 'to_start', 'start_point',
)


def point_yaw(points, row):
    return points[row + (row in TRANSITION_ROWS)]['target'][2]


def current_route_layout(config):
    """导入旧13点JSON时，按名称搬入新的11点表。"""
    config = current_route(config)
    points = config.get('points', [])
    if config.get('schema') != 1 or tuple(p.get('name') for p in points) != LEGACY_POINTS:
        return config

    by_name = {p['name']: p for p in points}
    saved = {p['name']: p for p in config.pop('departures', [])}
    for round_no in (1, 2):
        material = by_name[f'material_{round_no}']
        process = by_name[f'process_{round_no}']
        name = f'raw_exit_{round_no}'
        previous = saved.get(name)
        x1, y1, _ = material['target']
        x2, _, yaw = process['target']
        if previous and previous.get('ready') == 1:
            x, y = previous['target'][:2]
            ready = 1
        else:
            x, y = round((float(x1) + float(x2)) / 2, 4), y1
            ready = int(bool(material.get('ready', 0) & process.get('ready', 0) & 1))
        by_name[name] = dict(name=name, target=[x, y, yaw], begin=[0, 0], end=[0, 0], order=1, ready=ready)
        process['order'] = 0

    config['points'] = [by_name[name] for name, _, _, _ in POINTS]
    config['schema'] = ROUTE_SCHEMA
    return config


def negative(value):
    return -value if value else 0


def current_route(config):
    config = copy.deepcopy(config)
    if config.get('frame') != OLD_FRAME:
        return config
    for point in config.get('points', []) + config.get('departures', []):
        point['target'][:2] = [negative(value) for value in point['target'][:2]]
        for key in ('begin', 'end'):
            if key in point:
                point[key] = [negative(value) for value in point[key]]
    for rect in config.get('rectangles', []):
        x_min, x_max, y_min, y_max = rect['bounds']
        rect['bounds'] = [negative(value) for value in (x_max, x_min, y_max, y_min)]
    config['frame'] = CURRENT_FRAME
    config.setdefault('estimate_notes', []).append('XY已从旧路线整体取反；扫码点为负X，yaw保持原值。')
    return config
