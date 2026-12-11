"""Station-only panel. Reads local metadata, never requests the full Q table.

Layout: ttk.Notebook with one page per action, so the four state machines are
readable at a glance. Transport, worker, protocol and parameter IDs are
unchanged; only the widget arrangement is different.
"""
import csv, json, queue, re, sys, threading, time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial
from serial.tools import list_ports
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'pid_tuner'))
try:
    from ble_transport import BleSerial, scan_devices, device_address
    BLE_OK = True
except Exception:
    BleSerial = scan_devices = device_address = None
    BLE_OK = False
ITEMS = []
metadata='\n'.join((ROOT/'USER'/n).read_text('utf-8') for n in ['eye_debug_table.inc','route_debug_table.inc'])
metadata+='\n'+'\n'.join(line for line in (ROOT/'USER/dbg_link.c').read_text('utf-8',errors='replace').splitlines() if '"ring_shift' in line)
for line in metadata.splitlines():
    m = re.match(r'\s*(\w+)\((.*)\),', line)
    if m:
        a = next(csv.reader([m[2]], skipinitialspace=True))
        ITEMS.append(dict(id=int(a[0]), name=a[1], rw=m[1].endswith('RW'), desc=a[-1]))
BYNAME = {a['name']: a for a in ITEMS}
BYID = {a['id']: a for a in ITEMS}
STATIONS = ['1 原料抓取', '2 粗加工放置', '3 粗加工抓回', '4 暂存平放', '5 暂存码垛']
MONITOR = ['eye_active','eye_station','eye_step','eye_substep','eye_done','eye_missing','eye_error',
           'eye_state_ms','eye_job','eye_slot','eye_du','eye_dv','arm_yaw_now','arm_ext_now','arm_lift_now',
           'loc_x','loc_y','loc_yaw','loc_valid','loc_zeroed','loc_result','eye_rx_count','eye_rx_bad','eye_rx_old','arm_feedback_ok',
           'arm_rx_5','arm_rx_6','arm_rx_7','eye_claw_target','eye_claw_soft','eye_obs_seq','eye_obs_job','route_state','route_error','route_owner','route_node_now','route_node_next','route_edit_x','route_edit_y','route_edit_yaw','route_edit_ready','route_edit_result']

# ---- 视觉主题 ---------------------------------------------------------------
BG = '#eef2f7'
CARD = '#ffffff'
BORDER = '#d3dce6'
INK = '#1f2a37'
MUTED = '#62707e'
ACCENT = '#0b63c5'
ACCENT_D = '#0a4f9e'
SUCCESS = '#0a7d43'
WARN = '#a35f00'
DANGER = '#c02626'
FAMILY = 'Microsoft YaHei UI'
FONT_S = (FAMILY, 9)
FONT_M = (FAMILY, 10)
FONT_B = (FAMILY, 10, 'bold')

# 每个动作页对应固件里的 eye_<动作>_* 参数前缀；高级参数统一去“全部参数”改。
STATION_INFO = {
    1: dict(title='① 原料抓取', prefix='eye_grab',
            desc='从原料区抓取工件：观测 → 逼近 → 接触闭爪 → 安全抬升。到站后视觉按 0x35 毫米观测给出目标。'),
    2: dict(title='② 粗加工放置', prefix='eye_place',
            desc='把已抓工件放到粗加工台：观测 → 逼近 → 下降释放 → 安全抬升。'),
    3: dict(title='③ 粗加工抓回', prefix='eye_back',
            desc='从粗加工台把工件抓回料盘：观测 → 逼近 → 接触闭爪 → 安全抬升。'),
    4: dict(title='④ 暂存平放', prefix='eye_temp',
            desc='把暂存的工件平放到料盘/暂存位：观测 → 逼近 → 下降释放 → 安全抬升。'),
    5: dict(title='⑤ 暂存码垛', prefix='eye_stack',
            desc='在暂存区码垛：观测 → 逼近 → 接触/释放 → 按层抬升。'),
}
# 站点页只放少量最常看的参数；完整表在“全部参数”页，写值只走那一页。
KEY_SUFFIX = [
    ('observe_lift', '观测升降位'), ('approach_lift', '逼近升降位'),
    ('contact_lift', '接触升降位'), ('safe_lift', '安全抬升位'),
    ('observe_ext', '观测伸缩位'), ('window_u', '到位窗口 U'),
    ('window_v', '到位窗口 V'), ('gain_u', '逼近增益 U'),
    ('gain_v', '逼近增益 V'), ('max_step_mm', '单步上限 mm'),
]


# ---- ⑧ 标定清单数据 ---------------------------------------------------------
# 清单只做记录与导出，不依赖板端；var 是能一一对应的 C 变量名，None 表示纯记录项。
def _cal(key, name, method, target, var=None):
    return dict(key=key, name=name, method=method, target=target, var=var)


P3_FIELDS = [
    ('observe_lift', '观测高度 mm', '示教观察位后回读 arm_lift_now'),
    ('approach_lift', '逼近高度 mm', '点动到逼近位后回读'),
    ('contact_lift', '接触高度 mm', '夹爪接触工件时记录'),
    ('safe_lift', '安全抬升 mm', '抬到净空高度后回读'),
    ('observe_ext', '观测伸出 mm', '观察位伸出后回读 arm_ext_now'),
    ('target_u', '目标像点 u', '标定点观察帧 u 均值'),
    ('target_v', '目标像点 v', '标定点观察帧 v 均值'),
    ('contact_u', '接触像点 u', '接触帧 u 均值'),
    ('contact_v', '接触像点 v', '接触帧 v 均值'),
    ('window_u', '横向窗口 mm', '连续帧抖动上限'),
    ('window_v', '纵向窗口 mm', '连续帧抖动上限'),
    ('gain_u', '横向增益', '闭环收敛后微调'),
    ('gain_v', '伸缩增益', '闭环收敛后微调'),
    ('max_step_mm', '单帧位移上限 mm', '限制每帧伸缩修正'),
    ('max_step_deg', '单帧角度上限 deg', '限制每帧云台修正'),
]


def _setting_rows(prefix, title, ring=False):
    rows = [_cal(f'p3_{prefix}_{f}', f'{title} · {label}', method,
                 'eye_params.c', f'{prefix}.{f}') for f, label, method in P3_FIELDS]
    if ring:
        for i in range(3):
            rows.append(_cal(f'p3_{prefix}_ring_yaw_{i+1}', f'{title} · 环{i+1}粗转角',
                             '三槽粗转输出轴角 deg', 'eye_params.c', f'{prefix}.ring_yaw[{i}]'))
        for i in range(3):
            rows.append(_cal(f'p3_{prefix}_ring_ext_{i+1}', f'{title} · 环{i+1}粗伸出',
                             '三槽粗定位伸出 mm', 'eye_params.c', f'{prefix}.ring_ext[{i}]'))
    return rows


def _pid_rows(axis, title, target):
    rows = []
    for loop, loop_name in (('spd', '速度'), ('ang', '位置')):
        for field, field_name in (('P', 'P'), ('I', 'I'), ('D', 'D'),
                                  ('Limit_Output', '输出上限')):
            rows.append(_cal(f'p1_{axis}_{loop}_{field.lower()}',
                             f'{title} {loop_name} {field_name}', '空载/带载阶跃看响应',
                             target, f'{axis}_{loop}_pid.{field}'))
    return rows


P0_ITEMS = [
    _cal('p0_ext_dir', '伸缩方向（正=回收）', '点动 +5mm 看实际方向', 'coord_tf.c', 'ext_dir'),
    _cal('p0_lift_dir', '升降方向（正=下降）', '点动 +5mm 看实际方向', 'coord_tf.c', 'lift_dir'),
    _cal('p0_gim_dir', '云台方向（正=逆时针）', '点动 +5° 看实际方向', 'coord_tf.c', 'gim_dir'),
    _cal('p0_arm_ext_zero', '伸缩上电零位', '上电首组反馈记 0，确认不漂移', 'arm_motor.c'),
    _cal('p0_arm_lift_zero', '升降上电零位', '上电首组反馈记 0，确认不漂移', 'arm_motor.c'),
    _cal('p0_gim_zero', '云台上电零位', '人工摆正后上电记 0', 'arm_motor.c'),
    _cal('p0_ext_k', '伸缩比例 ext_k', '走已知距离 ÷ 转子度', 'coord_tf.c', 'ext_k'),
    _cal('p0_lift_k', '升降比例 lift_k', '走已知距离 ÷ 转子度', 'coord_tf.c', 'lift_k'),
    _cal('p0_arm_yaw_ratio', '云台比例 arm_yaw_ratio', '36×69÷41，实测复核', 'arm_motor.c', 'arm_yaw_ratio'),
    _cal('p0_eye_ext_min', '伸缩行程下限 mm', '回到最小位读 arm_ext_now', 'eye_params.c', 'eye_ext_min'),
    _cal('p0_eye_ext_max', '伸缩行程上限 mm', '伸到最大位读 arm_ext_now', 'eye_params.c', 'eye_ext_max'),
    _cal('p0_lift_travel_max', '升降行程上限 mm', '下降到机械限位前记录（约 148）', '实测/机械限位'),
    _cal('p0_arm_yaw_min', '云台行程下限 deg', '手动转到负极限前记录', 'arm_motor.c', 'arm_yaw_min'),
    _cal('p0_arm_yaw_max', '云台行程上限 deg', '手动转到正极限前记录', 'arm_motor.c', 'arm_yaw_max'),
    _cal('p0_arm_work_yaw', '云台作业角 deg', '实车作业姿态记录', 'arm_motor.c', 'arm_work_yaw'),
    _cal('p0_eye_open_deg', '夹爪准备角 deg', '张开准备位实测', 'eye_params.c', 'eye_open_deg'),
    _cal('p0_eye_close_deg', '夹爪闭合角 deg', '夹紧工件不外滑', 'eye_params.c', 'eye_close_deg'),
    _cal('p0_eye_release_deg', '夹爪放料角 deg', '放料不甩件', 'eye_params.c', 'eye_release_deg'),
    _cal('p0_eye_claw_open_ms', '夹爪开时间 ms', '从命令到张开到位', 'eye_params.c', 'eye_claw_open_ms'),
    _cal('p0_eye_claw_close_ms', '夹爪合时间 ms', '从命令到夹紧到位', 'eye_params.c', 'eye_claw_close_ms'),
    _cal('p0_eye_tray_1_yaw', '料盘 1 槽角 deg', '舵机对 1 槽记录', 'eye_params.c', 'eye_tray_pose[0].yaw'),
    _cal('p0_eye_tray_2_yaw', '料盘 2 槽角 deg', '舵机对 2 槽记录', 'eye_params.c', 'eye_tray_pose[1].yaw'),
    _cal('p0_eye_tray_3_yaw', '料盘 3 槽角 deg', '舵机对 3 槽记录', 'eye_params.c', 'eye_tray_pose[2].yaw'),
    _cal('p0_eye_tray_ms', '料盘转位时间 ms', '从命令到槽位到位', 'eye_params.c', 'eye_tray_ms'),
]

P1_ITEMS = (
    _pid_rows('ext', '伸缩', 'mechanism_control.c') +
    _pid_rows('lift', '升降', 'mechanism_control.c') +
    _pid_rows('gimbal', '云台', 'arm_motor.c') +
    [
        _cal('p1_no_load_time', '空载到位时间（三轴）', '阶跃后到窗口内所用 ms', '实测记录'),
        _cal('p1_load_time', '带载到位时间（三轴）', '带额定负载重复阶跃', '实测记录'),
        _cal('p1_overshoot', '过冲量（三轴）', '峰值减目标值', '实测记录'),
        _cal('p1_static_osc', '静止是否来回', '停在目标后看转速抖动（是/否）', '实测记录'),
    ]
)

P2_ITEMS = []
for _i, _axis in enumerate(('x', 'y', 'z')):
    P2_ITEMS.append(_cal(f'p2_grip_org_{_axis}', f'grip_org {_axis}',
                         '模型零位夹爪坐标，实测后填', 'coord_tf.c', f'grip_org[{_i}]'))
for _i, _axis in enumerate(('x', 'y', 'z')):
    P2_ITEMS.append(_cal(f'p2_cam_grip_{_axis}', f'cam_grip_offset {_axis}',
                         '相机相对夹爪安装偏置', 'coord_tf.c', f'cam_grip_offset[{_i}]'))
for _i, _axis in enumerate(('x', 'y', 'z')):
    P2_ITEMS.append(_cal(f'p2_c2g_t_{_axis}', f'c2g_t {_axis}',
                         '相机→云台平移 mm', 'coord_tf.c', f'c2g_t[{_i}]'))
for _i in range(3):
    for _j in range(3):
        P2_ITEMS.append(_cal(f'p2_c2g_r_{_i}_{_j}', f'c2g_r[{_i}][{_j}]',
                             '相机→云台旋转矩阵元素', 'coord_tf.c', f'c2g_r[{_i}][{_j}]'))
for _i, _axis in enumerate(('x', 'y', 'z')):
    P2_ITEMS.append(_cal(f'p2_base_gim_t_{_axis}', f'base_gim_t {_axis}',
                         '云台基座平移 mm', 'coord_tf.c', f'base_gim_t[{_i}]'))
P2_ITEMS.append(_cal('p2_cam_yaw', 'cam_yaw 安装偏航角', '相机安装角实测 deg',
                     'coord_tf.c', 'cam_yaw'))
for _key, _name, _note in [
    ('obs_target_u', '观察高度 target_u', '已知点观察帧 u 均值'),
    ('obs_target_v', '观察高度 target_v', '已知点观察帧 v 均值'),
    ('app_target_u', '逼近高度 target_u', '已知点逼近帧 u 均值'),
    ('app_target_v', '逼近高度 target_v', '已知点逼近帧 v 均值'),
    ('con_u', '接触高度 contact_u', '接触帧 u 均值'),
    ('con_v', '接触高度 contact_v', '接触帧 v 均值'),
]:
    P2_ITEMS.append(_cal(f'p2_{_key}', _name, _note, '记录后填到 P3 各站'))

P3_ITEMS = []
P3_ITEMS += _setting_rows('eye_grab', '原料抓取')
P3_ITEMS += [
    _cal('p3_eye_grab_lateral_max', '原料抓取 · 进站横向最大偏移 mm',
         '底盘进站横向可接受范围', 'eye_params.c', 'eye_grab_lateral_max'),
    _cal('p3_eye_grab_back_max', '原料抓取 · 后退最大 mm',
         '视觉修正向后允许量', 'eye_params.c', 'eye_grab_back_max'),
    _cal('p3_eye_grab_forward_max', '原料抓取 · 前进最大 mm',
         '视觉修正向前允许量', 'eye_params.c', 'eye_grab_forward_max'),
    _cal('p3_eye_circle_stop_v', '原料抓取 · 转盘停止速度',
         '转盘停稳速度阈值', 'eye_params.c', 'eye_circle_stop_v'),
    _cal('p3_eye_circle_margin', '原料抓取 · 转盘停止余量',
         '停盘位置余量', 'eye_params.c', 'eye_circle_margin'),
]
P3_ITEMS += _setting_rows('eye_place', '粗加工放置', ring=True)
P3_ITEMS.append(_cal('p3_eye_second_align', '粗加工放置 · 二次低位精定位',
                     '需要时置 1 再试放', 'eye_params.c', 'eye_second_align'))
P3_ITEMS += _setting_rows('eye_temp', '暂存平放', ring=True)
P3_ITEMS += _setting_rows('eye_back', '粗加工抓回', ring=True)
P3_ITEMS += _setting_rows('eye_stack', '暂存码垛', ring=True)
for _i in range(3):
    for _axis, _label in (('yaw', '云台'), ('ext', '伸缩'), ('lift', '升降')):
        P3_ITEMS.append(_cal(f'p3_eye_tray_{_i+1}_{_axis}',
                             f'暂存码垛 · 料盘{_i+1}槽{_label}姿态',
                             '三槽姿态实测记录', 'eye_params.c',
                             f'eye_tray_pose[{_i}].{_axis}'))
for _i in range(3):
    for _axis, _label in (('yaw', '云台'), ('ext', '伸缩'), ('lift', '升降')):
        P3_ITEMS.append(_cal(f'p3_eye_taught_{_i+1}_{_axis}',
                             f'暂存码垛 · 第{_i+1}底块{_label}示教',
                             '到实车底块位记录当前三轴', 'eye_params.c',
                             f'eye_taught[{_i}].{_axis}'))
P3_ITEMS += [
    _cal('p3_eye_stack_layer_height', '暂存码垛 · 层高 mm',
         '第一层顶面到下一层顶面实测', 'eye_station.c'),
    _cal('p3_eye_teach_drift', '暂存码垛 · 示教漂移上限 mm',
         '偏离示教位超过即回安全位', 'eye_params.c', 'eye_teach_drift'),
]

P4_ITEMS = []
for _i in range(4):
    _expect = '顺' if _i in (0, 3) else '逆'
    P4_ITEMS.append(_cal(f'p4_wheel_dir_{_i+1}', f'ID{_i+1} 轮方向（应 {_expect}）',
                         '单轮给正转指令，看实际转向', 'RCSLIB/RCS_BaseMove.c'))
P4_ITEMS += [
    _cal('p4_wheel_radius', '轮径 mm', '实测直径 ÷ 2；对照 GPS_WHEEL_RADIUS', 'GpsTask.h'),
    _cal('p4_wheel_track', '轮距 mm', '左右轮中心距，运动学用', 'ChassisTask.c'),
]
for _i in range(4):
    for _f in ('P', 'I', 'D'):
        P4_ITEMS.append(_cal(f'p4_wheel_{_i+1}_{_f.lower()}', f'ID{_i+1} 速度环 {_f}',
                             '单轮速度阶跃看跟随', 'RCSLIB/RCS_BaseMove.c',
                             f'base_speed_pid[{_i}].{_f}'))
P4_ITEMS += [
    _cal('p4_route_speed', '路径巡航速度 mm/s', '整圈实测可接受速度', 'route_exec.c', 'route_speed'),
    _cal('p4_route_turn_speed', '路径转向速度', '原地/弯道转向速度', 'route_exec.c', 'route_turn_speed'),
    _cal('p4_route_accel', '路径加减速 mm/s²', '起步与停车冲击可接受', 'route_exec.c', 'route_accel'),
    _cal('p4_g431_dir_x', '场地 X 轴向', '推车 +X 看定位增减', 'loc_source.c', 'g431_dir_x'),
    _cal('p4_g431_dir_y', '场地 Y 轴向', '推车 +Y 看定位增减', 'loc_source.c', 'g431_dir_y'),
    _cal('p4_g431_yaw_dir', 'yaw 正方向', '顺时针/逆时针转动看增减', 'loc_source.c', 'g431_yaw_dir'),
    _cal('p4_g431_yaw_off', 'yaw 零点偏置 deg', '对正场地后记录', 'loc_source.c', 'g431_yaw_off'),
    _cal('p4_g431_rx_format', 'G431 收帧格式', '0=旧14B 1=新17B；切源前选', 'RCSLIB/G431_GPS.c', 'g431_rx_format'),
    _cal('p4_zone2_x', '启停区2 对齐 X mm', '现场对齐后记录', 'loc_source.c', 'zone2_x'),
    _cal('p4_zone2_y', '启停区2 对齐 Y mm', '现场对齐后记录', 'loc_source.c', 'zone2_y'),
    _cal('p4_zone2_yaw', '启停区2 对齐 yaw deg', '现场对齐后记录', 'loc_source.c', 'zone2_yaw'),
    _cal('p4_loc_source', '定位源选择（Action/G431）', '确认当前实际使用哪一路', 'loc_source.c'),
]

P5_ITEMS = [
    _cal('p5_eye_min_frames', 'eye_min_frames 到位帧数', '连续新帧数达到才认到位', 'eye_params.c', 'eye_min_frames'),
    _cal('p5_eye_frame_ms', 'eye_frame_ms 帧超时 ms', '超过视为旧帧', 'eye_params.c', 'eye_frame_ms'),
    _cal('p5_eye_lost_ms', 'eye_lost_ms 丢目标保持 ms', '丢目标先停住的时间', 'eye_params.c', 'eye_lost_ms'),
    _cal('p5_eye_timeout_ms', 'eye_timeout_ms 总超时 ms', '长时间丢失回观察姿态', 'eye_params.c', 'eye_timeout_ms'),
    _cal('p5_eye_teach_drift', 'eye_teach_drift 示教漂移 mm', '示教位允许漂移', 'eye_params.c', 'eye_teach_drift'),
    _cal('p5_eye_base_dead', 'eye_base_dead 底盘死区', '底盘微调死区 mm', 'eye_params.c', 'eye_base_dead'),
    _cal('p5_eye_align_dead', 'eye_align_dead 精定位死区', 'xy 到位死区 mm', 'eye_params.c', 'eye_align_dead'),
    _cal('p5_eye_align_yaw_dead', 'eye_align_yaw_dead 航向死区', 'yaw 到位死区 deg', 'eye_params.c', 'eye_align_yaw_dead'),
    _cal('p5_eye_align_gain', 'eye_align_gain 平移增益', '毫米闭环增益', 'eye_params.c', 'eye_align_gain'),
    _cal('p5_eye_align_yaw_gain', 'eye_align_yaw_gain 航向增益', 'yaw 闭环增益', 'eye_params.c', 'eye_align_yaw_gain'),
]

CALIB_GROUPS = [
    dict(title='P0 运动基础',
         desc='先确认方向与零位，再量比例、行程和夹爪/料盘角；数值可直接写回变量。',
         items=P0_ITEMS),
    dict(title='P1 三轴 PID',
         desc='空载先调，带载复核；记录到位时间、过冲和静止抖动。',
         items=P1_ITEMS),
    dict(title='P2 相机 / 坐标',
         desc='相机与夹爪/云台坐标；三个高度的像点各记一次，最终填到 P3 各站。',
         items=P2_ITEMS),
    dict(title='P3 四站参数',
         desc='按站实测高度、伸出、像点、窗口与增益；环形角和示教位同页记录。',
         items=P3_ITEMS),
    dict(title='P4 底盘 / 定位',
         desc='单轮方向、轮径轮距、速度环与路径加减速；以及定位轴向和启停区对齐。',
         items=P4_ITEMS),
    dict(title='P5 时序 / 异常',
         desc='视觉帧、丢目标、超时与底盘微调；逐项勾选确认即可。',
         items=P5_ITEMS),
]

_NUM_RE = re.compile(r'^[-+]?(\d+(\.\d*)?|\.\d+)([eE][-+]?\d+)?$')


def _is_number(text):
    return bool(_NUM_RE.match(str(text).strip()))


def _display(v):
    """把板端 float 回包显示成紧凑文本。"""
    if v is None:
        return '—'
    try:
        f = float(v)
        if f.is_integer():
            return str(int(f))
        return f'{f:g}'
    except Exception:
        return str(v)


class ScrollFrame(ttk.Frame):
    """垂直可滚动画布；窗口变窄时内层自动跟随宽度。"""

    def __init__(self, master):
        super().__init__(master)
        self.canvas = tk.Canvas(self, bg=BG, highlightthickness=0, bd=0)
        self.vsb = ttk.Scrollbar(self, orient='vertical', command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=self.vsb.set)
        self.vsb.pack(side='right', fill='y')
        self.canvas.pack(side='left', fill='both', expand=True)
        self.inner = ttk.Frame(self.canvas)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor='nw')
        self.inner.bind('<Configure>', self._sync)
        self.canvas.bind('<Configure>', self._resize)

    def _sync(self, _=None):
        self.canvas.configure(scrollregion=self.canvas.bbox('all'))

    def _resize(self, event):
        self.canvas.itemconfigure(self._win, width=event.width)

    def scroll(self, delta):
        self.canvas.yview_scroll(int(-delta / 120), 'units')


class Panel(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title('眼在手上 · 四状态机调试（新副本专用）')
        self.geometry('1240x860')
        self.configure(bg=BG)
        self.values = {}
        self.events = queue.Queue()
        self.tx = queue.Queue()
        self.port = None
        self.closing = False
        self.ble_devices = {}
        self.scanning = False
        self.ble_connecting = False
        self.live_labels = {}          # 参数名 -> [值 Label]
        self.tab_read_ids = {}         # 页签路径 -> 该页需要轮询的参数 ID
        self.batch_var = tk.StringVar(value='1')
        self.filter = tk.StringVar()
        self.transport = tk.StringVar(value='BLE 蓝牙')
        self._setup_style()
        self._build_header()

        # 底部常驻状态条先于 Notebook 打包，保证始终可见。
        self._build_footer()

        self.nb = ttk.Notebook(self)
        self.nb.pack(fill='both', expand=True, padx=12, pady=(2, 8))

        self.tab_over = ScrollFrame(self.nb)
        self.tab_grab = ScrollFrame(self.nb)
        self.tab_place = ScrollFrame(self.nb)
        self.tab_back = ScrollFrame(self.nb)
        self.tab_stack = ScrollFrame(self.nb)
        self.tab_vision = ScrollFrame(self.nb)
        self.tab_jog = ScrollFrame(self.nb)
        self.tab_all = ttk.Frame(self.nb)
        self.tab_log = ttk.Frame(self.nb)

        self._build_overview(self.tab_over.inner)
        self._build_station_page(self.tab_grab, [1])
        self._build_station_page(self.tab_place, [2, 4])
        self._build_station_page(self.tab_back, [3])
        self._build_station_page(self.tab_stack, [5])
        self._build_vision(self.tab_vision.inner)
        self._build_jog(self.tab_jog.inner)
        self._build_params(self.tab_all)
        self._build_log(self.tab_log)

        for widget, text in [
            (self.tab_over, '① 连接与总览'),
            (self.tab_grab, '② 原料抓取'),
            (self.tab_place, '③ 放置 / 平放'),
            (self.tab_back, '④ 抓回'),
            (self.tab_stack, '⑤ 码垛'),
            (self.tab_vision, '⑥ 视觉收帧'),
            (self.tab_jog, '⑦ 机构点动'),
            (self.tab_all, '⑧ 全部参数'),
            (self.tab_log, '⑨ 日志'),
        ]:
            self.nb.add(widget, text=text)

        self.refresh()
        self.after(100, self.tick)
        self.after(500, self.poll)
        self.protocol('WM_DELETE_WINDOW', self.close)
        self.bind_all('<MouseWheel>', self._wheel)

    # ---- 外观 ---------------------------------------------------------------
    def _setup_style(self):
        st = ttk.Style(self)
        try:
            st.theme_use('clam')
        except Exception:
            pass
        try:
            st.configure('.', background=BG, foreground=INK, font=FONT_M)
            st.configure('TFrame', background=BG)
            st.configure('TLabel', background=BG, foreground=INK)
            st.configure('Muted.TLabel', background=BG, foreground=MUTED)
            st.configure('Name.TLabel', background=BG, foreground=INK, font=FONT_M)
            st.configure('CalibHead.TLabel', background=BG, foreground=ACCENT, font=FONT_S)
            st.configure('TLabelframe', background=BG, bordercolor=BORDER, relief='solid')
            st.configure('TLabelframe.Label', background=BG, foreground=ACCENT, font=FONT_B)
            st.configure('TNotebook', background=BG, borderwidth=0, tabmargins=(2, 6, 2, 0))
            st.configure('TNotebook.Tab', padding=(16, 8), font=FONT_M,
                         background='#dfe6ef', foreground=MUTED)
            st.map('TNotebook.Tab', background=[('selected', CARD)],
                   foreground=[('selected', ACCENT)])
            st.configure('TButton', padding=(9, 4), font=FONT_M)
            st.configure('Start.TButton', font=FONT_B, padding=(8, 10))
            st.map('Start.TButton',
                   background=[('active', '#d7e6fa'), ('!active', '#e8f0fb')],
                   foreground=[('active', ACCENT_D), ('!active', ACCENT)])
            st.configure('Accent.TButton', font=FONT_B, padding=(10, 6),
                         background=ACCENT, foreground='#ffffff')
            st.map('Accent.TButton', background=[('active', ACCENT_D)], foreground=[('active', '#ffffff')])
            st.configure('Danger.TButton', font=FONT_B, padding=(10, 6),
                         background=DANGER, foreground='#ffffff')
            st.map('Danger.TButton', background=[('active', '#9c1e1e')])
            st.configure('Treeview', rowheight=28, font=FONT_M, background=CARD,
                         fieldbackground=CARD, borderwidth=0)
            st.configure('Treeview.Heading', font=FONT_B, background='#e4ebf3', foreground=INK)
            st.map('Treeview', background=[('selected', '#cfe2fb')], foreground=[('selected', INK)])
            st.configure('TEntry', padding=4)
            st.configure('TCombobox', padding=4)
        except Exception:
            pass

    def _build_header(self):
        head = tk.Frame(self, bg=BG)
        head.pack(fill='x', padx=14, pady=(10, 0))
        tk.Label(head, text='眼在手上 · 四状态机调试台', bg=BG, fg=INK,
                 font=(FAMILY, 17, 'bold')).pack(side='left')
        tk.Label(head, text='连接 115200 · 按动作分页 · 参数写入仅 RAM',
                 bg=BG, fg=MUTED, font=FONT_S).pack(side='left', padx=(14, 0), pady=(6, 0))

    def _build_footer(self):
        foot = tk.Frame(self, bg='#dde5ee')
        foot.pack(fill='x', side='bottom')
        self.foot_conn = tk.Label(foot, text='● 未连接', bg='#dde5ee', fg=MUTED, font=FONT_B)
        self.foot_conn.pack(side='left', padx=(14, 12), pady=5)
        self.foot_state = tk.Label(foot, text='等待回读', bg='#dde5ee', fg=MUTED, font=FONT_S)
        self.foot_state.pack(side='left', pady=5)

    def _wheel(self, event):
        w = event.widget
        try:
            if w.winfo_class() in ('TCombobox', 'Listbox', 'Treeview', 'Text'):
                return
        except Exception:
            pass
        while w is not None:
            if isinstance(w, ScrollFrame):
                w.scroll(event.delta)
                return
            w = getattr(w, 'master', None)

    # ---- 小部件工厂 ---------------------------------------------------------
    def _section(self, parent, title):
        lf = ttk.LabelFrame(parent, text=title, padding=(12, 8))
        lf.pack(fill='x', padx=14, pady=(10, 4))
        return lf

    def _live_grid(self, parent, columns, items, big=False):
        for c in range(columns):
            parent.columnconfigure(c, weight=1, uniform='live')
        for idx, (name, title) in enumerate(items):
            r, c = divmod(idx, columns)
            card = tk.Frame(parent, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
            card.grid(row=r, column=c, sticky='nsew', padx=4, pady=4)
            tk.Label(card, text=title, bg=CARD, fg=MUTED, font=FONT_S,
                     anchor='w').pack(fill='x', padx=8, pady=(5, 0))
            val = tk.Label(card, text='—', bg=CARD, fg=INK,
                           font=(FAMILY, 15 if big else 11, 'bold'), anchor='w')
            val.pack(fill='x', padx=8, pady=(1, 6))
            self.live_labels.setdefault(name, []).append(val)

    @staticmethod
    def _note(parent, text, wrap=1100):
        tk.Label(parent, text=text, bg=BG, fg=MUTED, font=FONT_S, justify='left',
                 anchor='w', wraplength=wrap).pack(fill='x')

    # ---- ① 连接与总览 -------------------------------------------------------
    def _build_overview(self, inner):
        self._note(inner, '操作顺序：连接 → 核对定位与三轴反馈 → 选批次 → 启动对应站。'
                          '每个动作也可在各自页签单独启动；高级参数统一在“全部参数”页修改。')

        conn = self._section(inner, '连接')
        row1 = ttk.Frame(conn)
        row1.pack(fill='x')
        ttk.Label(row1, text='传输').pack(side='left')
        ttk.Combobox(row1, textvariable=self.transport, values=['BLE 蓝牙', 'USB/SPP'],
                     width=10, state='readonly').pack(side='left', padx=(4, 14))
        ttk.Label(row1, text='端口 / 设备').pack(side='left')
        self.com = ttk.Combobox(row1, values=[x.device for x in list_ports.comports()], width=26)
        self.com.pack(side='left', padx=(4, 10))
        if self.com['values']:
            self.com.current(0)
        ttk.Button(row1, text='刷新串口',
                   command=lambda: self.com.configure(values=[x.device for x in list_ports.comports()])
                   ).pack(side='left', padx=(0, 6))
        ttk.Button(row1, text='扫描BLE', command=self.scan_ble).pack(side='left')

        row2 = ttk.Frame(conn)
        row2.pack(fill='x', pady=(8, 0))
        ttk.Button(row2, text='连接 115200', style='Accent.TButton', command=self.connect).pack(side='left')
        ttk.Button(row2, text='修复重连',
                   command=lambda: self.connect(repair=True)).pack(side='left', padx=(8, 0))
        ttk.Button(row2, text='断开', command=self.disconnect).pack(side='left', padx=(8, 0))
        ttk.Button(row2, text='心跳 P', command=lambda: self.send('P')).pack(side='left', padx=(18, 0))
        ttk.Button(row2, text='停止 H', style='Danger.TButton',
                   command=lambda: self.send('H', urgent=True)).pack(side='left', padx=(8, 0))
        self.status = ttk.Label(row2, text='未连接；只轮询当前页，不拉全表')
        self.status.pack(side='left', padx=(16, 0))

        loc = self._section(inner, '定位（Action / G431 共用 USART2）')
        lrow = ttk.Frame(loc)
        lrow.pack(fill='x')
        ttk.Button(lrow, text='切 Action', command=lambda: self.write('loc_request', 1)).pack(side='left')
        ttk.Button(lrow, text='切 G431', command=lambda: self.write('loc_request', 2)).pack(side='left', padx=(8, 0))
        ttk.Button(lrow, text='启停区1 清零', command=lambda: self.write('loc_zero_cmd', 1)).pack(side='left', padx=(18, 0))
        ttk.Button(lrow, text='启停区2 对齐', command=lambda: self.write('loc_zero_cmd', 2)).pack(side='left', padx=(8, 0))
        lgrid = ttk.Frame(loc)
        lgrid.pack(fill='x', pady=(8, 0))
        self._live_grid(lgrid, 6, [
            ('loc_src', '定位源'), ('loc_valid', '定位有效'), ('loc_zeroed', '已清零'),
            ('loc_result', '定位结果'), ('g431_status', 'G431 状态'), ('loc_age_ms', '数据龄 ms'),
        ])

        st = self._section(inner, '站点启动（先选批次，再点站；运行中不能切站）')
        self._note(st, '批次 1/2 对应 eye_batch；启动会依次写 eye_station → eye_batch → eye_cmd=1。'
                       '先校准机械姿态与方向后写 eye_setup_ready=1；扫码或手填 colors/rings 后 task_valid=1。'
                       '参数写入仅在 RAM。')
        srow = ttk.Frame(st)
        srow.pack(fill='x', pady=(6, 8))
        ttk.Label(srow, text='批次').pack(side='left')
        self.batch = ttk.Combobox(srow, textvariable=self.batch_var, values=['1', '2'],
                                  width=4, state='readonly')
        self.batch.pack(side='left', padx=(4, 16))
        ttk.Button(srow, text='复位本站', command=self.reset_station).pack(side='left')
        ttk.Button(srow, text='跑点副面板', command=self.route_window).pack(side='left', padx=(8, 0))
        grid = ttk.Frame(st)
        grid.pack(fill='x')
        for i, text in enumerate(STATIONS, 1):
            grid.columnconfigure(i - 1, weight=1, uniform='station')
            ttk.Button(grid, text='启动 ' + text, style='Start.TButton',
                       command=lambda n=i: self.start(n)).grid(
                row=0, column=i - 1, sticky='ew', padx=4)

        summ = self._section(inner, '总览摘要')
        self.summary = ttk.Label(summ, text='等待回读', font=(FAMILY, 13))
        self.summary.pack(fill='x', pady=(2, 2))

        key = self._section(inner, '关键状态')
        kgrid = ttk.Frame(key)
        kgrid.pack(fill='x')
        self._live_grid(kgrid, 4, [
            ('eye_active', '运行中'), ('eye_station', '当前站'), ('eye_step', '主步'),
            ('eye_substep', '子步'), ('eye_done', '完成计数'), ('eye_error', '错误码'),
            ('loc_valid', '定位有效'), ('arm_feedback_ok', '三轴反馈'),
        ], big=True)

        grab = self._section(inner, '抓取方式（原料抓取）')
        grow = ttk.Frame(grab)
        grow.pack(fill='x')
        self.fixed_mode = tk.StringVar(value='0')
        ttk.Label(grow, text='模式').pack(side='left')
        ttk.Combobox(grow, textvariable=self.fixed_mode,
                     values=['0 动态跟随', '1 静止后固定伸出'], width=18,
                     state='readonly').pack(side='left', padx=(4, 14))
        ttk.Label(grow, text='固定伸出 mm').pack(side='left')
        self.fixed_ext = tk.StringVar(value='100')
        ttk.Entry(grow, textvariable=self.fixed_ext, width=8).pack(side='left', padx=(4, 10))
        ttk.Button(grow, text='写入', command=self.write_fixed).pack(side='left')
        ttk.Button(grow, text='读取', command=lambda: [self.send('Q 8269'), self.send('Q 8270')]).pack(side='left', padx=(8, 0))

        tray = self._section(inner, '料盘三槽角（RAM）')
        trow = ttk.Frame(tray)
        trow.pack(fill='x')
        self.tray_vars = [tk.StringVar() for _ in range(3)]
        for i in range(3):
            ttk.Label(trow, text=f'{i+1}号').pack(side='left')
            ttk.Entry(trow, textvariable=self.tray_vars[i], width=8).pack(side='left', padx=(2, 6))
        ttk.Button(trow, text='写入料盘角', command=self.write_tray).pack(side='left', padx=(6, 4))
        ttk.Button(trow, text='读取', command=lambda: [self.send('Q 8266'), self.send('Q 8267'), self.send('Q 8268')]).pack(side='left')

        # 总览页额外回读这些不在 MONITOR 里的状态量。
        ids = [BYNAME[n]['id'] for n in
               ['loc_src', 'loc_valid', 'loc_zeroed', 'loc_result', 'g431_status', 'loc_age_ms',
                'eye_grab_fixed_mode', 'eye_grab_extend_mm',
                'tray_id1_deg', 'tray_id2_deg', 'tray_id3_deg']
               if n in BYNAME]
        self.tab_read_ids[str(self.tab_over)] = ids

    # ---- ②③④⑤ 站点页 ------------------------------------------------------
    def _build_station_page(self, tab, seats):
        inner = tab.inner
        self._note(inner, '本站页只放启动/停止/复位与关键观测；本动作参数只读，'
                          '需要写入请点“在全部参数中筛选本动作”，统一在参数树读写。')
        read_ids = []
        for seat in seats:
            info = STATION_INFO[seat]
            self._station_block(inner, seat, read_ids)
        extras = ['eye_wait', 'eye_label', 'eye_ring', 'eye_stable']
        read_ids += [BYNAME[n]['id'] for n in extras if n in BYNAME]
        self.tab_read_ids[str(tab)] = read_ids

    # ---- ⑥ 视觉收帧 --------------------------------------------------------
    def _build_vision(self, inner):
        self._note(inner, '0x35 收帧计数与最近一帧。计数持续增长=在收；长时间不涨=视觉断/没发。')
        sec = self._section(inner, '0x35 收帧')
        g = ttk.Frame(sec)
        g.pack(fill='x')
        self._live_grid(g, 3, [
            ('eye_rx_count', '收帧计数'), ('eye_rx_bad', '坏帧'), ('eye_rx_old', '旧帧'),
        ], big=True)
        sec2 = self._section(inner, '最近一帧')
        g2 = ttk.Frame(sec2)
        g2.pack(fill='x')
        self._live_grid(g2, 3, [
            ('eye_obs_seq', 'seq'), ('eye_obs_job', 'job'), ('eye_obs_flags', 'flags'),
            ('eye_obs_u', 'x / down'), ('eye_obs_v', 'y / right'), ('eye_disk_v', '圆心 v'),
        ])
        self.vision_state = ttk.Label(inner, text='等待收帧…', font=(FAMILY, 13, 'bold'))
        self.vision_state.pack(anchor='w', padx=18, pady=(10, 4))
        ids = [BYNAME[n]['id'] for n in
               ['eye_rx_count', 'eye_rx_bad', 'eye_rx_old', 'eye_obs_seq', 'eye_obs_job',
                'eye_obs_flags', 'eye_obs_u', 'eye_obs_v', 'eye_disk_v'] if n in BYNAME]
        self.tab_read_ids[str(self.tab_vision)] = ids

    # ---- ⑦ 机构点动 --------------------------------------------------------
    def _build_jog(self, inner):
        self._note(inner, '调试机构点动：先 CE1 进入采集保持；MC 相对/绝对；MS 独立转速；H 停；CZ 设零。')
        sec = self._section(inner, '机构点动')
        row = ttk.Frame(sec)
        row.pack(fill='x')
        self.jog_axis = tk.StringVar(value='1')
        ttk.Label(row, text='轴').pack(side='left')
        ttk.Combobox(row, textvariable=self.jog_axis,
                     values=['1 伸缩', '2 升降', '3 云台', '4 料盘', '5 夹爪'],
                     width=10, state='readonly').pack(side='left', padx=(4, 10))
        self.jog_value = tk.StringVar(value='5')
        ttk.Entry(row, textvariable=self.jog_value, width=8).pack(side='left')
        ttk.Button(row, text='相对 MC', command=lambda: self.jog(1)).pack(side='left', padx=(6, 0))
        ttk.Button(row, text='绝对 MC', command=lambda: self.jog(0)).pack(side='left', padx=(6, 0))
        ttk.Button(row, text='CE1 进入', command=lambda: self.send('CE 1')).pack(side='left', padx=(12, 0))
        ttk.Button(row, text='CE0 退出', command=lambda: self.send('CE 0')).pack(side='left', padx=(6, 0))
        ttk.Button(row, text='H 停', style='Danger.TButton',
                   command=lambda: self.send('H', urgent=True)).pack(side='left', padx=(6, 0))
        ttk.Button(row, text='CZ 设零', command=self.jog_zero).pack(side='left', padx=(6, 0))
        row2 = ttk.Frame(sec)
        row2.pack(fill='x', pady=(8, 0))
        self.jog_rpm = tk.StringVar(value='300')
        self.jog_ms = tk.StringVar(value='500')
        ttk.Label(row2, text='MS 转子 rpm').pack(side='left')
        ttk.Entry(row2, textvariable=self.jog_rpm, width=6).pack(side='left', padx=(4, 8))
        ttk.Label(row2, text='时长 ms').pack(side='left')
        ttk.Entry(row2, textvariable=self.jog_ms, width=6).pack(side='left', padx=(4, 8))
        ttk.Button(row2, text='±转速测试', command=self.jog_speed).pack(side='left')

    def _station_block(self, parent, seat, read_ids):
        info = STATION_INFO[seat]
        prefix = info['prefix']
        lf = ttk.LabelFrame(parent, text=info['title'], padding=(12, 10))
        lf.pack(fill='x', padx=14, pady=(10, 2))
        tk.Label(lf, text=info['desc'], bg=BG, fg=MUTED, font=FONT_S, justify='left',
                 wraplength=1080, anchor='w').pack(fill='x')

        bar = ttk.Frame(lf)
        bar.pack(fill='x', pady=(8, 6))
        ttk.Button(bar, text='启动本动作', style='Accent.TButton',
                   command=lambda n=seat: self.start(n)).pack(side='left')
        ttk.Button(bar, text='停止 H', style='Danger.TButton',
                   command=lambda: self.send('H', urgent=True)).pack(side='left', padx=(8, 0))
        ttk.Button(bar, text='复位本站', command=self.reset_station).pack(side='left', padx=(8, 0))
        tk.Label(bar, text='批次', bg=BG, fg=MUTED, font=FONT_S).pack(side='left', padx=(18, 4))
        ttk.Combobox(bar, textvariable=self.batch_var, values=['1', '2'],
                     width=4, state='readonly').pack(side='left')
        ttk.Button(bar, text='在全部参数中筛选本动作',
                   command=lambda p=prefix: self._jump_filter(p)).pack(side='right')

        tk.Label(lf, text='主状态', bg=BG, fg=ACCENT, font=FONT_B, anchor='w').pack(fill='x', pady=(4, 2))
        g = ttk.Frame(lf)
        g.pack(fill='x')
        self._live_grid(g, 6, [
            ('eye_active', '运行中'), ('eye_step', '主步'), ('eye_substep', '子步'),
            ('eye_wait', '等待原因'), ('eye_error', '错误码'), ('eye_done', '完成计数'),
        ], big=True)

        tk.Label(lf, text='机构与定位实时', bg=BG, fg=ACCENT, font=FONT_B,
                 anchor='w').pack(fill='x', pady=(10, 2))
        g2 = ttk.Frame(lf)
        g2.pack(fill='x')
        self._live_grid(g2, 6, [
            ('arm_ext_now', '伸缩 mm'), ('arm_lift_now', '升降 mm'), ('arm_yaw_now', '云台 °'),
            ('arm_feedback_ok', '三轴反馈'), ('eye_claw_target', '夹爪命令'), ('eye_claw_soft', '夹爪软角'),
            ('loc_x', '定位 X'), ('loc_y', '定位 Y'), ('loc_yaw', '航向 °'),
        ])

        tk.Label(lf, text='任务信息', bg=BG, fg=ACCENT, font=FONT_B,
                 anchor='w').pack(fill='x', pady=(10, 2))
        g3 = ttk.Frame(lf)
        g3.pack(fill='x')
        self._live_grid(g3, 6, [
            ('eye_job', '任务号'), ('eye_slot', '槽号'), ('eye_label', '标签'),
            ('eye_ring', '环'), ('eye_stable', '稳定'), ('eye_state_ms', '停留 ms'),
        ])

        tk.Label(lf, text=f'本动作关键参数（只读，写入请到“全部参数”）', bg=BG, fg=ACCENT,
                 font=FONT_B, anchor='w').pack(fill='x', pady=(10, 2))
        gk = ttk.Frame(lf)
        gk.pack(fill='x')
        items = []
        for suffix, title in KEY_SUFFIX:
            name = f'{prefix}_{suffix}'
            if name in BYNAME:
                items.append((name, title))
                read_ids.append(BYNAME[name]['id'])
        self._live_grid(gk, 5, items)

    def _jump_filter(self, key):
        self.filter.set(key)
        self.nb.select(self.tab_all)

    # ---- ⑥ 全部参数 --------------------------------------------------------
    def _build_params(self, frame):
        top = ttk.Frame(frame)
        top.pack(fill='x', padx=10, pady=(10, 4))
        ttk.Label(top, text='筛选参数/说明：').pack(side='left')
        ttk.Entry(top, textvariable=self.filter, width=40).pack(side='left', padx=(0, 8))
        for text, key in [('原料', 'eye_grab'), ('放置', 'eye_place'), ('抓回', 'eye_back'),
                          ('码垛', 'eye_stack'), ('暂存', 'eye_temp'), ('云台PID', 'gimbal'),
                          ('全部', '')]:
            ttk.Button(top, text=text, command=lambda k=key: self.filter.set(k)).pack(side='left', padx=1)
        self._note(frame, '参数写入仅在 RAM；回读当前页只读可见行，其余由轮询补充。')

        table = ttk.Frame(frame)
        table.pack(fill='both', expand=True, padx=10, pady=(6, 4))
        self.tree = ttk.Treeview(table, columns=('name', 'value', 'rw', 'desc'),
                                 show='headings', height=15)
        for key, text, width in [('name', '参数名', 300), ('value', '板端实值', 130),
                                 ('rw', '权限', 60), ('desc', '说明', 620)]:
            self.tree.heading(key, text=text)
            self.tree.column(key, width=width)
        scroll = ttk.Scrollbar(table, orient='vertical', command=self.tree.yview)
        scroll.pack(side='right', fill='y')
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(side='left', fill='both', expand=True)
        self.tree.bind('<<TreeviewSelect>>', self.select)

        edit = ttk.Frame(frame)
        edit.pack(fill='x', padx=10, pady=(0, 10))
        self.selected = ttk.Label(edit, text='选中参数后修改', width=40)
        self.selected.pack(side='left')
        self.input = ttk.Entry(edit, font=('Consolas', 16), width=18)
        self.input.pack(side='left', padx=(0, 8))
        ttk.Button(edit, text='写入选中参数', style='Accent.TButton', command=self.apply).pack(side='left')
        ttk.Button(edit, text='回读当前页', command=self.read_page).pack(side='left', padx=(8, 0))
        ttk.Button(edit, text='保存现场参数 JSON', command=self.save).pack(side='left', padx=(16, 0))
        ttk.Button(edit, text='导入参数到 RAM', command=self.load).pack(side='left', padx=(8, 0))

        self.filter.trace_add('write', lambda *_: self.refresh())

    # ---- ⑧ 标定清单 --------------------------------------------------------
    def _build_calib(self, frame):
        top = ttk.Frame(frame)
        top.pack(fill='x', padx=10, pady=(10, 4))
        ttk.Label(top, text='实车标定清单', font=(FAMILY, 15, 'bold')).pack(side='left')
        ttk.Button(top, text='导出 C 片段', command=self.calib_export_c).pack(side='left', padx=(18, 0))
        ttk.Button(top, text='加载清单 JSON', command=self.calib_load).pack(side='left', padx=(8, 0))
        ttk.Button(top, text='保存清单 JSON', style='Accent.TButton',
                   command=self.calib_save).pack(side='left', padx=(8, 0))
        self.calib_count = ttk.Label(top, text='', style='Muted.TLabel')
        self.calib_count.pack(side='right')
        self._note(frame, '勾选表示该项已实测确认；实测值可填数字或文字。保存 JSON 保留勾选与值，'
                          '导出 C 片段只生成文本，不改板端。')

        scroll = ScrollFrame(frame)
        scroll.pack(fill='both', expand=True, padx=10, pady=(0, 10))
        inner = scroll.inner
        self.calib_check = {}
        self.calib_value = {}
        self.calib_items = []
        for group in CALIB_GROUPS:
            lf = ttk.LabelFrame(inner, text=group['title'], padding=(12, 8))
            lf.pack(fill='x', padx=6, pady=(10, 4))
            ttk.Label(lf, text=group['desc'], style='Muted.TLabel',
                      wraplength=1040, justify='left').pack(fill='x')
            body = ttk.Frame(lf)
            body.pack(fill='x', pady=(8, 0))
            body.columnconfigure(1, weight=3)
            body.columnconfigure(2, weight=4)
            for col, text in ((0, '完成'), (1, '项目'), (2, '测法 · 写回位置'), (3, '实测值')):
                ttk.Label(body, text=text, style='CalibHead.TLabel').grid(
                    row=0, column=col, sticky='w', padx=(4, 6), pady=(0, 4))
            for row, item in enumerate(group['items'], start=1):
                key = item['key']
                self.calib_items.append(item)
                check = tk.IntVar(value=0)
                value = tk.StringVar(value='')
                self.calib_check[key] = check
                self.calib_value[key] = value
                ttk.Checkbutton(body, variable=check,
                                command=self._calib_count).grid(
                    row=row, column=0, sticky='w', padx=(4, 8), pady=1)
                ttk.Label(body, text=item['name'], style='Name.TLabel').grid(
                    row=row, column=1, sticky='w', padx=(0, 10), pady=1)
                ttk.Label(body, text=f"{item['method']} · 写回 {item['target']}",
                          style='Muted.TLabel', wraplength=560, justify='left').grid(
                    row=row, column=2, sticky='w', padx=(0, 10), pady=1)
                ttk.Entry(body, textvariable=value, width=24).grid(
                    row=row, column=3, sticky='e', padx=(0, 4), pady=1)
        self._calib_count()

    def _calib_count(self):
        total = len(self.calib_check)
        done = sum(1 for v in self.calib_check.values() if v.get())
        try:
            self.calib_count.configure(text=f'已勾选 {done} / {total}')
        except Exception:
            pass

    def _calib_log(self, text):
        try:
            self.log.insert('end', str(text) + '\n')
            self.log.see('end')
        except Exception:
            pass

    def calib_save(self):
        path = filedialog.asksaveasfilename(
            defaultextension='.json', initialfile='calib_checklist.json',
            filetypes=[('JSON', '*.json')])
        if not path:
            return
        data = {}
        for item in self.calib_items:
            key = item['key']
            data[key] = {
                'checked': bool(self.calib_check[key].get()),
                'value': self.calib_value[key].get(),
                'note': f"{item['method']}；写回 {item['target']}",
            }
        try:
            Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=2), 'utf-8')
        except Exception as e:
            self._calib_log(f'标定清单保存失败: {e}')
            return
        self._calib_log(f'标定清单已保存（{len(data)} 项）: {path}')

    def calib_load(self):
        path = filedialog.askopenfilename(filetypes=[('JSON', '*.json')])
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text('utf-8'))
        except Exception as e:
            self._calib_log(f'标定清单加载失败: {e}')
            return
        got = 0
        if isinstance(data, dict):
            for key, rec in data.items():
                if key in self.calib_check and isinstance(rec, dict):
                    self.calib_check[key].set(1 if rec.get('checked') else 0)
                    self.calib_value[key].set(str(rec.get('value', '')))
                    got += 1
        self._calib_count()
        self._calib_log(f'标定清单已加载 {got} 项: {path}')

    def calib_export_c(self):
        path = filedialog.asksaveasfilename(
            defaultextension='.c', initialfile='calib_checklist.c',
            filetypes=[('C 源文件', '*.c'), ('文本', '*.txt')])
        if not path:
            return
        lines = [
            f'// 标定清单导出 {time.strftime("%Y-%m-%d %H:%M:%S")}',
            '// 只生成文本，不修改板端固件；未勾选或非数字的项保留为注释。',
            '',
        ]
        assigned = 0
        for group in CALIB_GROUPS:
            lines.append(f'// ---- {group["title"]} ----')
            for item in group['items']:
                key = item['key']
                value = self.calib_value[key].get().strip()
                checked = bool(self.calib_check[key].get())
                if not value:
                    continue
                if item['var']:
                    if _is_number(value):
                        mark = '' if checked else '// [未勾选] '
                        lines.append(f"{mark}{item['var']} = {value};"
                                     f"  // {item['name']} ({item['target']})")
                        if checked:
                            assigned += 1
                    else:
                        lines.append(f"// {item['name']} = {value}"
                                     f"  // 非数字，未生成赋值；写回 {item['target']}")
                else:
                    lines.append(f"// {item['name']}: {value}"
                                 f"  // {item['method']}；写回 {item['target']}")
            lines.append('')
        try:
            Path(path).write_text('\n'.join(lines) + '\n', 'utf-8')
        except Exception as e:
            self._calib_log(f'C 片段导出失败: {e}')
            return
        self._calib_log(f'C 片段已导出（{assigned} 条赋值）: {path}')

    # ---- ⑦ 日志 ------------------------------------------------------------
    def _build_log(self, frame):
        top = ttk.Frame(frame)
        top.pack(fill='x', padx=10, pady=(10, 4))
        ttk.Label(top, text='串口收发 / BLE / 错误日志', font=FONT_B).pack(side='left')
        ttk.Button(top, text='清空日志', command=lambda: self.log.delete('1.0', 'end')).pack(side='right')
        wrap = ttk.Frame(frame)
        wrap.pack(fill='both', expand=True, padx=10, pady=(0, 10))
        self.log = tk.Text(wrap, height=20, font=('Consolas', 10), bg='#111820',
                           fg='#d6e0ea', insertbackground='#d6e0ea', relief='flat',
                           padx=10, pady=8, wrap='none')
        lscroll = ttk.Scrollbar(wrap, orient='vertical', command=self.log.yview)
        self.log.configure(yscrollcommand=lscroll.set)
        lscroll.pack(side='right', fill='y')
        self.log.pack(side='left', fill='both', expand=True)

    # ---- 串口 / 协议（行为与原版保持一致） --------------------------------
    def send(self, line, urgent=False):
        if not self.port:
            return
        if urgent:
            while True:
                try:
                    self.tx.get_nowait()
                except queue.Empty:
                    break
        self.tx.put(line)

    def write(self, name, value):
        self.send(f"W {BYNAME[name]['id']} {float(value):.6f}")

    def write_fixed(self):
        try:
            mode = int(self.fixed_mode.get().split()[0])
            ext = float(self.fixed_ext.get())
        except ValueError:
            return
        self.write('eye_grab_fixed_mode', mode)
        self.write('eye_grab_extend_mm', ext)
        self.send('Q 8269')
        self.send('Q 8270')

    def write_tray(self):
        for i, name in enumerate(('tray_id1_deg', 'tray_id2_deg', 'tray_id3_deg')):
            try:
                v = float(self.tray_vars[i].get())
            except ValueError:
                continue
            self.write(name, v)
            self.send(f'Q {8266 + i}')

    def _jog_axis_no(self):
        return int(self.jog_axis.get().split()[0])

    def jog(self, relative):
        try:
            v = float(self.jog_value.get())
        except ValueError:
            return
        self.send(f'MC {self._jog_axis_no()} {1 if relative else 0} {v:.6f}')

    def jog_zero(self):
        axis = self._jog_axis_no()
        if axis <= 3:
            self.send(f'CZ {axis}')

    def jog_speed(self):
        axis = self._jog_axis_no()
        if axis > 3:
            return
        try:
            rpm = float(self.jog_rpm.get())
            ms = int(float(self.jog_ms.get()))
        except ValueError:
            return
        self.send(f'MS {axis} {rpm:.0f} {ms}')

    def start(self, station):
        if self.values.get('eye_active', 0):
            messagebox.showinfo('本站运行中', '先停止并复位本站，再切换动作。')
            return
        self.write('eye_station', station)
        self.write('eye_batch', int(self.batch_var.get()))
        self.write('eye_cmd', 1)

    def scan_ble(self):
        if not BLE_OK:
            messagebox.showerror('BLE', '缺少 ble_transport/bleak')
            return
        if self.scanning:
            return
        self.scanning = True
        self.status.configure(text='扫描BLE中...')
        def run():
            try:
                res = scan_devices()
            except Exception as e:
                res = e
            self.events.put(('ble_scan', res))
        threading.Thread(target=run, daemon=True).start()

    def connect(self, repair=False):
        self.disconnect()
        if self.transport.get().startswith('BLE'):
            if not BLE_OK:
                messagebox.showerror('连接失败', '缺少 ble_transport/bleak')
                return
            try:
                addr = device_address(self.com.get())
            except Exception as e:
                messagebox.showerror('连接失败', str(e))
                return
            device = self.ble_devices.get(addr)
            self.ble_connecting = True
            self.status.configure(text='修复重连中...' if repair else 'BLE连接中...')
            def open_ble():
                try:
                    port = BleSerial(addr, device=device, timeout=25, repair_pairing=repair)
                    self.port = port
                    threading.Thread(target=self.worker, args=(port,), daemon=True).start()
                    self.events.put(('status', 'BLE已连接'))
                    self.events.put(('log', 'BLE已连接'))
                    self.send('P')
                except Exception as e:
                    self.events.put(('status', 'BLE连接失败'))
                    self.events.put(('log', 'BLE连接失败: ' + str(e)))
                finally:
                    self.ble_connecting = False
            threading.Thread(target=open_ble, daemon=True).start()
            return
        try:
            self.port = serial.Serial(self.com.get(), 115200, timeout=.02, write_timeout=.3)
        except Exception as e:
            messagebox.showerror('连接失败', str(e))
            return
        port = self.port
        threading.Thread(target=self.worker, args=(port,), daemon=True).start()
        self.send('P')
        self.read_page()

    def disconnect(self):
        old = self.port
        self.port = None
        if old:
            try:
                old.close()
            except Exception:
                pass
        while not self.tx.empty():
            self.tx.get_nowait()

    def worker(self, port):
        buf = bytearray()
        next_send = 0
        while self.port is port:
            try:
                line = None
                if time.monotonic() >= next_send:
                    try:
                        line = self.tx.get_nowait()
                    except queue.Empty:
                        pass
                if line:
                    port.write((line + '\n').encode('ascii'))
                    next_send = time.monotonic() + .012
                data = port.read(2048)
                # Binary legacy telemetry ends at its sentinel; never decode it as text.
                buf.extend(data)
                while b'\n' in buf:
                    line, _, buf = buf.partition(b'\n')
                    text = line.decode('utf-8', errors='ignore').strip()
                    m = re.search(r'V (\d+) ([-+0-9.eE]+)$', text)
                    if m:
                        self.events.put(('value', (int(m[1]), float(m[2]))))
                    elif text in ('ACK', 'OK H') or text.startswith('ERR'):
                        self.events.put(('log', text))
                if len(buf) > 8192:
                    buf.clear()
                time.sleep(0.005)
            except Exception as e:
                if self.port is port:
                    self.events.put(('log', f'串口错误: {e}'))
                    self.port = None
                break

    def refresh(self):
        query = self.filter.get().lower()
        self.tree.delete(*self.tree.get_children())
        for a in ITEMS:
            if query in (a['name'] + ' ' + a['desc']).lower():
                self.tree.insert('', 'end', iid=str(a['id']),
                                 values=(a['name'], self.values.get(a['name'], '—'),
                                         '可写' if a['rw'] else '只读', a['desc']))

    def select(self, _=None):
        selection = self.tree.selection()
        if not selection:
            return
        a = BYID[int(selection[0])]
        self.selected.configure(text=a['name'])
        self.input.delete(0, 'end')
        self.input.insert(0, str(self.values.get(a['name'], '')))

    def apply(self):
        sel = self.tree.selection()
        if not sel:
            return
        a = BYID[int(sel[0])]
        if not a['rw']:
            return
        try:
            v = float(self.input.get())
        except ValueError:
            return
        self.write(a['name'], v)
        self.send(f"Q {a['id']}")

    def read_page(self):
        # Visible rows only, keeping the control link responsive.
        for iid in self.tree.get_children():
            box = self.tree.bbox(iid)
            if box:
                self.send('Q ' + iid)

    def poll(self):
        if self.port and self.tx.qsize() < 30:
            for name in MONITOR:
                self.send(f"Q {BYNAME[name]['id']}")
            self.read_page()
            # 当前站点页把本动作的关键参数也拉回来，其它页不多发。
            for i in self.tab_read_ids.get(self.nb.select(), [])[:30]:
                self.send('Q ' + str(i))
        if not self.closing:
            self.after(500, self.poll)

    # ---- 事件轮询与刷新 -----------------------------------------------------
    def _state_color(self, name, v):
        try:
            num = float(v) if v is not None else None
        except Exception:
            num = None
        if name == 'eye_active':
            return SUCCESS if num else MUTED
        if name in ('eye_error', 'eye_missing'):
            return DANGER if num else INK
        if name == 'eye_wait':
            return WARN if num else INK
        if name in ('loc_valid', 'arm_feedback_ok'):
            return SUCCESS if num else WARN
        if name == 'eye_done':
            return SUCCESS if num else INK
        return None

    def _update_live(self):
        for name, labels in self.live_labels.items():
            value = self.values.get(name)
            text = _display(value)
            color = self._state_color(name, value)
            for lb in labels:
                if lb.cget('text') != text:
                    lb.configure(text=text)
                if color and lb.cget('fg') != color:
                    lb.configure(fg=color)

    def _update_footer(self):
        if self.port:
            conn, ccol = '已连接', SUCCESS
        elif self.scanning or self.ble_connecting:
            conn, ccol = '扫描/连接中…', WARN
        else:
            conn, ccol = '未连接', MUTED
        self.foot_conn.configure(text='● ' + conn, fg=ccol)
        station = self.values.get('eye_station')
        try:
            stext = STATIONS[int(station) - 1] if station else '未选站'
        except Exception:
            stext = '—'
        self.foot_state.configure(text=(
            f'{stext}   主步 {_display(self.values.get("eye_step"))}'
            f'   子步 {_display(self.values.get("eye_substep"))}'
            f'   错误 {_display(self.values.get("eye_error"))}'
            f'   定位 {"有效" if self.values.get("loc_valid") else "无效/未知"}'))

    def tick(self):
        for _ in range(min(self.events.qsize(), 150)):
            typ, data = self.events.get_nowait()
            if typ == 'value':
                i, value = data
                if i in BYID:
                    a = BYID[i]
                    self.values[a['name']] = value
                    if self.tree.exists(str(i)):
                        self.tree.set(str(i), 'value', f'{value:g}')
            elif typ == 'ble_scan':
                self.scanning = False
                if isinstance(data, Exception):
                    self.log.insert('end', f'BLE扫描失败: {data}\n')
                else:
                    self.ble_devices = {a: d for n, a, r, d in data}
                    self.com['values'] = [f'{n} [{a}]' for n, a, r, d in data]
                    if self.com['values']:
                        self.com.current(0)
                    self.log.insert('end', f'找到 {len(data)} 个BLE设备\n')
                self.log.see('end')
            elif typ == 'status':
                self.status.configure(text=data)
            else:
                self.log.insert('end', str(data) + '\n')
                self.log.see('end')
        if int(self.log.index('end-1c').split('.')[0]) > 300:
            self.log.delete('1.0', '100.0')
        if self.port:
            self.status.configure(text='已连接')
        elif not self.ble_connecting and not self.scanning:
            self.status.configure(text='未连接')
        self.summary.configure(text='   '.join(
            f'{k}={_display(self.values.get(k))}' for k in
            ['eye_active', 'eye_station', 'eye_step', 'eye_substep',
             'eye_done', 'eye_error', 'loc_valid', 'arm_feedback_ok']))
        self._update_live()
        self._update_footer()
        if 'eye_grab_fixed_mode' in self.values:
            self.fixed_mode.set('1 静止后固定伸出' if int(self.values['eye_grab_fixed_mode']) else '0 动态跟随')
        if 'eye_grab_extend_mm' in self.values:
            self.fixed_ext.set(f"{float(self.values['eye_grab_extend_mm']):g}")
        for i, name in enumerate(('tray_id1_deg', 'tray_id2_deg', 'tray_id3_deg')):
            if name in self.values:
                self.tray_vars[i].set(f"{float(self.values[name]):g}")
        rx = self.values.get('eye_rx_count')
        if rx is not None:
            now = time.monotonic()
            if rx != getattr(self, 'last_rx', None):
                self.last_rx = rx
                self.last_rx_time = now
            age = now - getattr(self, 'last_rx_time', 0)
            ok = age < 2.0
            self.vision_state.configure(
                text=f'0x35 收帧 {rx}  {"在收" if ok else "停/无新帧"}  {age:.1f}s',
                foreground=SUCCESS if ok else DANGER)
        if not self.closing:
            self.after(100, self.tick)

    # ---- 参数存档 / 副面板 --------------------------------------------------
    def save(self):
        path = filedialog.asksaveasfilename(defaultextension='.json')
        if path:
            Path(path).write_text(json.dumps(self.values, ensure_ascii=False, indent=2), 'utf-8')

    def load(self):
        path = filedialog.askopenfilename(filetypes=[('JSON', '*.json')])
        if not path:
            return
        if self.values.get('eye_active', 0):
            messagebox.showinfo('运行中', '停车并复位后导入参数。')
            return
        try:
            data = json.loads(Path(path).read_text('utf-8'))
        except Exception as e:
            messagebox.showerror('文件错误', str(e))
            return
        for name, v in data.items():
            if name in BYNAME and BYNAME[name]['rw'] and name not in [
                    'eye_cmd', 'loc_request', 'loc_zero_cmd', 'eye_setup_ready']:
                self.write(name, v)

    def reset_station(self):
        self.write('eye_cmd', 3)
        self.write('route_cmd', 5)

    def route_window(self):
        from route_panel import open_route
        open_route(self)

    def close(self):
        self.closing = True
        self.disconnect()
        self.destroy()


if __name__ == '__main__':
    Panel().mainloop()
