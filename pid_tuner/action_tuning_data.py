"""四状态机调参（眼在手上版）。

Case对应关系与 USER/eye_station.c 的 EyeStation_Grab/Place/Back/Stack 一致：
  Grab=G0~G9, Place=P0~P4, Back=B0~B6, Stack=S0~S5。
参数名/ID 全部取自 USER/eye_debug_table.inc（eye_*、tray_id*、field_*、zone2_*、loc_*）。

面板 kind 编号沿用 action_tuner：1=抓取, 2=放置, 3=码垛, 4=抓回（对应 eye_station 1/2/5/3）。
eye_temp（平放，eye_station=4）与 Place 同算法，参数单列在放置页。
"""

HELP = {
    # 入口
    'eye_station': ('站选择', '1抓取 2放置 3抓回 4平放 5码垛；运行中板端锁定为启动值。'),
    'eye_batch': ('任务轮次', '1或2；决定 eye_colors/eye_rings 哪一组；运行中锁定。'),
    'eye_cmd': ('动作命令', '1启动本站三件，2停止，3复位，4暂停（保留当前Case），5继续。'),
    'eye_setup_ready': ('已核对机械零位/方向/姿态', '现场确认后写1；否则启动返回 eye_error=31。'),
    'eye_task_valid': ('任务码有效', '手填颜色/环或扫码成功后写1；否则启动返回 eye_error=31。'),
    'eye_min_frames': ('到位连续新帧数', '到位/对齐需要的连续新观测帧数，默认见固件。'),
    'eye_auto_back': ('放完自动抓回', '粗加工放三件完成后自动切到抓回（eye_station=3）。'),
    'eye_second_align': ('放置二次低位精定位', '放置首次对齐后再做一次低位对齐。'),
    # 夹爪/料盘
    'eye_open_deg': ('准备张爪角', '每个站启动先张爪到位。'),
    'eye_close_deg': ('取物闭爪角', '抓取/抓回/码垛/放置取物时闭爪角度。'),
    'eye_release_deg': ('放料张爪角', '回盘/放料时张爪角度。'),
    'eye_claw_close_ms': ('闭爪保持时间', '闭爪后保持该毫秒再抬起/收机构。'),
    'eye_claw_open_ms': ('张爪保持时间', '张爪到位后再等该毫秒才继续。'),
    'eye_tray_ms': ('料盘等待时间', '料盘转到槽位后等待毫秒。'),
    'eye_tray_pick1_deg': ('1槽下降后取料角', '放置/码垛：先按30°下降到车盘取料高度，再转到此角（默认0°）；软件角到位后闭爪，不加固定延时。'),
    'eye_tray_pick2_deg': ('2槽下降前取料角', '放置/码垛：开始回盘时提前从147°转到此角（默认117°），软件角到位才下降；3槽保持268°。'),
    # 料盘
    'tray_id1_deg': ('料盘1号槽角', '回盘存料及选槽预转角，默认30°；放置/码垛取料另按本槽特殊时序。'),
    'tray_id2_deg': ('料盘2号槽角', '回盘存料及选槽预转角，默认147°；放置/码垛取料另按本槽特殊时序。'),
    'tray_id3_deg': ('料盘3号槽角', '回盘存料及选槽预转角，默认268°；放置/码垛取料另按本槽特殊时序。'),
    # 抓取固定伸出
    'eye_grab_fixed_mode': ('抓取模式', '0动态（默认）；1静态：只在抓取高度用 eye_grab_extend_mm。'),
    'eye_grab_extend_mm': ('抓取高度固定伸出', '仅静态模式在抓取高度使用；观察位固定伸出用 eye_grab_observe_ext。'),
    'eye_grab_observe_lift': ('观察高度', '观察位升降高度，先在这里看物块和圆心。'),
    'eye_grab_approach_lift': ('跟随高度', '伸缩和底盘都到限位后，抬到这里进入跟随观察。'),
    'eye_grab_contact_lift': ('抓取高度', '抓取时下降到的高度；动态跟随时继续修正。'),
    'eye_grab_safe_lift': ('抓后最高位', '抓完先抬到这里，再缩回原位、转云台放料。'),
    'eye_grab_observe_ext': ('观察位固定伸出', 'G0/G1 观察时的伸缩长度，不跟视觉变。'),
    'eye_grab_target_u': ('观察目标 y/向下', '相机 y 正方向是向下；这个值不是像素 u。'),
    'eye_grab_target_v': ('观察目标 x/向右', '相机 x 正方向是向右；这个值不是像素 v。'),
    'eye_grab_contact_u': ('抓取目标 y/向下', '抓取高度目标 y；动态跟随时用。'),
    'eye_grab_contact_v': ('抓取目标 x/向右', '抓取高度目标 x；动态跟随时用。'),
    'eye_grab_window_u': ('y 到位窗口', '相机 y/向下方向的允许误差，mm。'),
    'eye_grab_window_v': ('x 到位窗口', '相机 x/向右方向的允许误差，mm。'),
    'eye_grab_gain_u': ('底盘 y 修正增益', '底盘横向跟 y；单位 mm/mm。'),
    'eye_grab_gain_v': ('伸缩 x 修正增益', '伸缩跟 x；单位 mm/mm。'),
    'eye_grab_max_step_mm': ('单帧位移上限', '每来一帧最多允许底盘/伸缩修正多少 mm。'),
    'eye_ext_max': ('伸缩最大限位', '到最大限位不再伸，和底盘中前限一起满足才进跟随。'),
    'eye_ext_min': ('伸缩最小限位', '到最短才允许底盘往后退。'),
    'eye_ext_margin': ('伸缩限位余量', '判断“到最大/最小”的余量，mm。'),
    'eye_front_x': ('圆心前限全场X', 'G1 圆心标定完成时记录；只读，作为底盘前进前限。'),
    'eye_front_y': ('圆心前限全场Y', 'G1 圆心标定完成时记录；只读，底盘不能超过这个 y+ 位置。'),
    'eye_front_yaw': ('圆心前限 yaw', 'G1 圆心标定完成时记录；只读。'),
    'eye_front_valid': ('圆心前限已记录', '0未记录，1已记录。'),
    # 视觉
    'eye_rx_count': ('视觉收帧计数', '0x35收帧累计；2秒不涨表示视觉停。'),
    'eye_obs_u': ('本件观测u', '最近本件视觉像点 u（像素）。'),
    'eye_obs_v': ('本件观测v', '最近本件视觉像点 v（像素）。'),
    'eye_obs_flags': ('可见/边界标志', '最近本件观测的可见与画面边界标志。'),
    'eye_disk_v': ('转盘中心v', '最近转盘中心 v（像素）。'),
    # 全场定位
    'field_reverse_x': ('全场X翻转', '0/1；BaseGoal 按此翻转车体X。'),
    'field_reverse_y': ('全场Y翻转', '0/1；BaseGoal 按此翻转车体Y。'),
    'field_axes_confirmed': ('轴向方向确认', '方向核对后写1。'),
    'loc_request': ('定位源切换', '1切Action，2切G431（两者同USART2）。'),
    'loc_zero_cmd': ('停区清零/对齐', '1启停区1清零，2启停区2坐标对齐。'),
    'zone2_x': ('停区2 X', '停区2坐标对齐用。'),
    'zone2_y': ('停区2 Y', '停区2坐标对齐用。'),
    'zone2_yaw': ('停区2 yaw', '停区2坐标对齐用。'),
}

# ---- 组内参数（全部来自 eye_debug_table.inc，写错会显示“板端缺少本参数”） ----
CLAW = ['eye_open_deg', 'eye_close_deg', 'eye_release_deg', 'eye_tray_open_deg',
        'eye_claw_close_ms', 'eye_claw_open_ms']
TRAY = ['tray_id1_deg', 'tray_id2_deg', 'tray_id3_deg']
TRAY_POSE = ['eye_tray_yaw', 'eye_tray_ext', 'eye_tray_lift']
TRAY_PICK_POSE = ['eye_tray_pick_yaw', 'eye_tray_pick_ext', 'eye_tray_pick_lift']
TRAY_PICK_CLAW = ['eye_tray_pick_open_deg', 'eye_tray_pick_close_deg']

GRAB_POSE = ['eye_grab_observe_lift', 'eye_grab_contact_lift',
             'eye_grab_safe_lift', 'eye_grab_observe_ext']
GRAB_FEED = ['eye_grab_min_ext', 'eye_grab_forward_max', 'eye_grab_back_max', 'eye_grab_feed_enable',
             'eye_grab_ext_share', 'eye_base_feed_speed', 'eye_grab_lateral_max']
GRAB_TRACK = ['eye_grab_max_step_mm',
              'eye_grab_window_u', 'eye_grab_window_v', 'eye_grab_pair_mm', 'eye_grab_still_frames',
              'eye_grab_kp_u', 'eye_grab_kp_v', 'eye_grab_kd_u', 'eye_grab_kd_v',
              'eye_grab_speed_u', 'eye_grab_speed_v', 'eye_grab_accel_u', 'eye_grab_accel_v']
GRAB_FIXED = ['eye_grab_fixed_mode', 'eye_grab_extend_mm']
GRAB_LIMIT = ['eye_grab_lateral_max', 'eye_grab_back_max',
              'eye_circle_stop_v', 'eye_circle_stop_u', 'eye_circle_dead', 'eye_circle_gain',
              'eye_front_x', 'eye_front_y', 'eye_front_yaw', 'eye_front_valid']
GRAB_CALIB = ['eye_grab_observe_lift', 'eye_grab_observe_ext', 'eye_grab_contact_lift',
              'eye_grab_target_v', 'eye_grab_target_u', 'eye_ext_min', 'eye_ext_max',
              'eye_ext_margin']

PLACE_POSE = ['eye_place_observe_lift', 'eye_place_contact_lift',
              'eye_place_safe_lift', 'eye_place_observe_ext']
PLACE_TRACK = ['eye_place_window_u', 'eye_place_window_v', 'eye_place_gain_u', 'eye_place_gain_v',
               'eye_place_max_step_mm', 'eye_place_max_step_deg']
PLACE_TARGET = ['eye_place_target_u', 'eye_place_target_v', 'eye_place_contact_u', 'eye_place_contact_v']
PLACE_RING = ['eye_place_ring_yaw_1', 'eye_place_ring_ext_1', 'eye_place_ring_yaw_2',
              'eye_place_ring_ext_2', 'eye_place_ring_yaw_3', 'eye_place_ring_ext_3']

TEMP_POSE = ['eye_temp_observe_lift', 'eye_temp_contact_lift',
             'eye_temp_safe_lift', 'eye_temp_observe_ext']
TEMP_TRACK = ['eye_temp_window_u', 'eye_temp_window_v', 'eye_temp_gain_u', 'eye_temp_gain_v',
              'eye_temp_max_step_mm', 'eye_temp_max_step_deg']
TEMP_TARGET = ['eye_temp_target_u', 'eye_temp_target_v', 'eye_temp_contact_u', 'eye_temp_contact_v']
TEMP_RING = ['eye_temp_ring_yaw_1', 'eye_temp_ring_ext_1', 'eye_temp_ring_yaw_2',
             'eye_temp_ring_ext_2', 'eye_temp_ring_yaw_3', 'eye_temp_ring_ext_3']

BACK_POSE = ['eye_back_observe_lift', 'eye_back_approach_lift', 'eye_back_contact_lift',
             'eye_back_safe_lift', 'eye_back_observe_ext']
BACK_TRACK = ['eye_back_window_u', 'eye_back_window_v', 
              'eye_back_max_step_mm', 'eye_back_max_step_deg',
              'eye_back_yaw_speed', 'eye_back_ext_speed', 'eye_back_smooth_ms',
              'eye_back_kp_u', 'eye_back_kp_v', 'eye_back_kd_u', 'eye_back_kd_v',
              'eye_back_accel_yaw', 'eye_back_accel_ext']
BACK_TARGET = ['eye_back_target_v', 'eye_back_target_u']
BACK_RING = ['eye_back_ring_yaw_1', 'eye_back_ring_ext_1', 'eye_back_ring_yaw_2',
             'eye_back_ring_ext_2', 'eye_back_ring_yaw_3', 'eye_back_ring_ext_3']

STACK_POSE = ['eye_stack_observe_lift', 'eye_stack_approach_lift', 'eye_stack_contact_lift',
              'eye_stack_safe_lift', 'eye_stack_observe_ext']
# P3 / S2 带料视觉。站2、4独立标定，放置PD共用一组。
def carry_fields(area):
    return ['eye_' + area + '_' + key for key in (
        'view_ext', 'approach_lift', 'target_v', 'target_u', 'extra_mm',
        'contact_lift', 'calibrated')]

def carry_track(area):
    tuning = 'place' if area == 'temp' else area
    return (['eye_' + area + '_' + key for key in ('window_v', 'window_u', 'max_step_deg', 'max_step_mm')] +
            ['eye_' + tuning + '_' + key for key in ('kp_u', 'kd_u', 'kp_v', 'kd_v', 'yaw_speed',
                                                      'ext_speed', 'accel_yaw', 'accel_ext', 'smooth_ms')])

STACK_TRACK = carry_track('stack')
STACK_TARGET = ['eye_stack_target_v', 'eye_stack_target_u']
STACK_RING = ['eye_stack_ring_yaw_1', 'eye_stack_ring_ext_1', 'eye_stack_ring_yaw_2',
              'eye_stack_ring_ext_2', 'eye_stack_ring_yaw_3', 'eye_stack_ring_ext_3']
STACK_TAUGHT = ['eye_taught_1_yaw', 'eye_taught_1_ext', 'eye_taught_1_lift',
                'eye_taught_2_yaw', 'eye_taught_2_ext', 'eye_taught_2_lift',
                'eye_taught_3_yaw', 'eye_taught_3_ext', 'eye_taught_3_lift']

ALIGN = ['eye_align_x', 'eye_align_y', 'eye_align_x_dir', 'eye_align_y_dir',
         'eye_align_dead', 'eye_align_yaw_dead',
          'eye_align_yaw_gain', 'eye_base_hold_speed',
          'eye_align_kp', 'eye_align_kd', 'eye_align_accel',
          'eye_align_speed', 'eye_align_yaw_max', 'eye_align_d_filter_ms',
          'eye_align_min_speed', 'eye_align_yaw_kd']
STACK_ALIGN = ['eye_stack_align_x', 'eye_stack_align_y', 'eye_stack_align_x_dir',
               'eye_stack_align_y_dir', 'eye_stack_align_dead',
                'eye_stack_base_gain', 'eye_stack_base_speed',
                'eye_stack_align_kp', 'eye_stack_align_kd', 'eye_stack_align_accel']
COLORS = ['eye_colors_1_1', 'eye_rings_1_1', 'eye_colors_1_2', 'eye_rings_1_2',
          'eye_colors_1_3', 'eye_rings_1_3', 'eye_colors_2_1', 'eye_rings_2_1',
          'eye_colors_2_2', 'eye_rings_2_2', 'eye_colors_2_3', 'eye_rings_2_3']

MECHANICS = {
    1: [('夹爪角 / 计时', CLAW),
        ('标定：观察/跟随/抓取/限位', GRAB_CALIB),
        ('抓取高度 / 观察位 G0~G6', GRAB_POSE),
        ('跟随窗口 / PD G1~G3', GRAB_TRACK),
        ('横向范围 / 进站点前后余量', GRAB_FEED),
        ('料盘槽位（四动作共用）', TRAY),
        ('料盘姿态（示教点）', TRAY_POSE)],
    2: [('P0 空爪对中', ALIGN + ['eye_place_observe_ext', 'eye_place_observe_lift',
                               'eye_temp_observe_ext', 'eye_temp_observe_lift']),
        ('P2 反夹取料', TRAY_PICK_POSE + TRAY_PICK_CLAW + TRAY + ['eye_claw_close_ms']),
        ('P3 粗加工带料标定', carry_fields('place')),
        ('P3 暂存带料标定', carry_fields('temp')),
        ('P4 放料', ['eye_release_deg', 'eye_claw_open_ms', 'eye_place_safe_lift', 'eye_temp_safe_lift'])],
    3: [('S0 空爪对中', STACK_ALIGN + ['eye_stack_observe_ext', 'eye_stack_observe_lift']),
        ('S1 反夹取料', TRAY_PICK_POSE + TRAY_PICK_CLAW + TRAY + ['eye_claw_close_ms']),
        ('S2 带料对底块', carry_fields('stack')),
        ('S3 / S4 放料', ['eye_release_deg', 'eye_claw_open_ms', 'eye_stack_safe_lift'])],
    4: [('夹爪角 / 计时', CLAW),
        ('抓回高度 B0~B6', [n for n in BACK_POSE if 'observe' not in n]),
        ('视觉窗口 / 增益', BACK_TRACK),
        ('B1 抓回精对齐 XY', BACK_TARGET),
        ('B0：去看地面各环物块时先伸出多少', [n for n in BACK_RING if 'ring_ext' in n]),
        ('料盘槽位（四动作共用）', TRAY),
        ('料盘姿态（示教点）', TRAY_POSE),
        ('放置/码垛空爪回车盘取料（姿态/张闭爪）', TRAY_PICK_POSE + TRAY_PICK_CLAW)],
}

APPROACH = {
    1: [('① 进站前后实测行程和补偿开关', GRAB_FEED),
        ('② G0/G3 观察位、抓取位和相机目标', GRAB_CALIB + ['arm_work_yaw']),
        ('③ G1~G3 稳定窗口、丢帧和PD', ['eye_min_frames', 'eye_frame_ms'] + GRAB_TRACK)],
    2: [('① P0 对准2号环 · 粗加工和暂存共用相机XY', ['eye_align_x', 'eye_align_y',
         'eye_place_observe_ext','eye_place_observe_lift','eye_temp_observe_ext','eye_temp_observe_lift','arm_work_yaw']),
        ('② P0 底盘PD与航向 · 到位记录全场定位', ALIGN[2:] + ['eye_min_frames','eye_frame_ms']),
        ('③ 粗加工 P3 带料XY与补伸', carry_fields('place')),
        ('④ 暂存 P3 带料XY与补伸', carry_fields('temp')),
        ('⑤ 放置PD、速度和粗加工窗口', carry_track('place')),
        ('⑥ 暂存窗口和单帧步长（PD沿用放置）', carry_track('temp')[:4])],
    3: [('S0 底盘对中间底块', STACK_ALIGN),
        ('S2 带料XY与补伸', carry_fields('stack')),
        ('S2 机构独立PD与速度', STACK_TRACK)],
    4: [('① B1 抓回目标XY和高度 · B2直接下降', BACK_TARGET + ['eye_back_approach_lift', 'eye_back_contact_lift',
         'eye_back_window_v', 'eye_back_window_u', 'eye_min_frames','eye_frame_ms']),
        ('② B0 各环起始伸出 · 云台固定作业角', ['arm_work_yaw'] + BACK_RING[1::2]),
        ('③ B1 跟随速度和PD · PD和加速度与码垛共用', BACK_TRACK[2:])],
}

COMMON = [
    ('入口 / 启动确认（填好板端才允许启动）',
     ['eye_setup_ready', 'eye_task_valid', 'eye_min_frames', 'eye_auto_back']),
    ('颜色 / 环（扫码自动填，也可手填）', COLORS),
    ('全场定位 XY 标定',
     ['field_reverse_x', 'field_reverse_y', 'field_axes_confirmed', 'field_rot_deg',
      'zone2_x', 'zone2_y', 'zone2_yaw', 'loc_request', 'loc_zero_cmd']),
    ('定位实时（只读）', ['loc_x', 'loc_y', 'loc_yaw', 'loc_valid', 'loc_zeroed', 'loc_age_ms']),
    ('底盘对齐 / 限速 / 伸缩范围（共用）',
     ['eye_align_x', 'eye_align_y', 'eye_align_dead', 'eye_align_yaw_dead',
      'eye_align_yaw_gain', 'eye_base_dead',
      'eye_base_feed_speed', 'eye_base_hold_speed',
      'eye_ext_min', 'eye_ext_max', 'eye_ext_margin']),
    ('伸缩 / 升降毫米比例与方向', ['ext_k', 'ext_dir', 'lift_k', 'lift_dir']),
    ('机构 / 云台标定与超时',
     ['arm_yaw_ratio', 'arm_yaw_dir',
      'eye_timeout_ms', 'eye_lost_ms', 'eye_frame_ms', 'eye_teach_drift']),
]

MOTOR_GROUPS = []
for prefix, title in [('ext', '伸缩'), ('lift', '升降'), ('gimbal', '云台')]:
    MOTOR_GROUPS.extend([
        (title + '速度环（输出电流指令）', [prefix + '_spd_' + x for x in ('P', 'I', 'D', 'Limit_Output')]),
        (title + '位置环（输出转速）', [prefix + '_ang_' + x for x in ('P', 'I', 'D', 'Limit_Output')]),
    ])
MOTOR_GROUPS.append(('机构误差 / 伸缩范围', ['eye_ext_error', 'eye_lift_error', 'eye_yaw_error',
                                             'eye_ext_min', 'eye_ext_max', 'eye_ext_margin']))

TARGETS = {1: ('eye_grab_target_u', 'eye_grab_target_v'),
            2: ('eye_place_target_u', 'eye_place_target_v'),
           3: ('eye_stack_target_u', 'eye_stack_target_v'),
           4: ('eye_back_target_u', 'eye_back_target_v')}

# 记录一段点动后，用哪个差值填回哪个状态机参数；不会自动写到板子。
MEASURE_FIELDS = {
    1: [('eye_grab_observe_ext', 'ext', 'absolute'),
        ('eye_grab_observe_lift', 'lift', 'absolute'),
        ('eye_grab_contact_lift', 'lift', 'absolute'), ('eye_grab_safe_lift', 'lift', 'absolute')],
    2: [('eye_place_observe_ext', 'ext', 'absolute'), ('eye_place_observe_lift', 'lift', 'absolute'),
        ('eye_place_contact_lift', 'lift', 'absolute'),
        ('eye_place_safe_lift', 'lift', 'absolute'),
        ('eye_temp_observe_ext', 'ext', 'absolute'), ('eye_temp_observe_lift', 'lift', 'absolute'),
        ('eye_temp_contact_lift', 'lift', 'absolute')] +
        [('eye_'+area+'_'+key,'ext',mode) for area in ('place','temp') for key,mode in [('view_ext','absolute'),('extra_mm','delta')]] +
        [('eye_tray_pick_yaw','yaw','absolute'),('eye_tray_pick_ext','ext','absolute'),('eye_tray_pick_lift','lift','absolute')],
    3: [('eye_stack_extra_mm','ext','delta'), ('eye_stack_view_ext','ext','absolute'), ('eye_stack_observe_ext', 'ext', 'absolute'), ('eye_stack_observe_lift', 'lift', 'absolute'),
        ('eye_stack_approach_lift', 'lift', 'absolute'), ('eye_stack_contact_lift', 'lift', 'absolute'),
        ('eye_stack_safe_lift', 'lift', 'absolute'),
        ('eye_tray_pick_yaw', 'yaw', 'absolute'), ('eye_tray_pick_ext', 'ext', 'absolute'),
        ('eye_tray_pick_lift', 'lift', 'absolute')],
    4: [('eye_back_ring_ext_1', 'ext', 'absolute'), ('eye_back_ring_ext_2', 'ext', 'absolute'),
        ('eye_back_ring_ext_3', 'ext', 'absolute'),
        ('eye_back_approach_lift', 'lift', 'absolute'), ('eye_back_contact_lift', 'lift', 'absolute'),
        ('eye_back_safe_lift', 'lift', 'absolute')],
}

_FAMILY = {'grab': '抓取', 'place': '放置', 'back': '抓回', 'stack': '码垛', 'temp': '平放'}

# 同一个参数在卡片、Case说明和离线标定手册中共用这份中文解释。
for family, title in _FAMILY.items():
    stage = {'grab': 'G', 'place': 'P', 'temp': 'P', 'back': 'B', 'stack': 'S'}[family]
    fields = {
        'observe_lift': ('先看目标时的高度', f'{stage}0使用。上电最高位是0，填实测升降相对零位的mm；不是下移多少的增量。抓回不用此项。'),
        'observe_ext': ('先看目标时伸出多少', f'{stage}0使用。填相对上电完全收回位置的实测mm；观察位保持这个伸出。抓回不用此项。'),
        'approach_lift': ('开始下降对准的高度', f'{stage}1附近使用。放置是第二次看2号环的高度；抓回/示教从这里开始下探。填相对上电零位mm。'),
        'contact_lift': ('真正抓/放物块的高度', f'{stage}动作到这个实际高度才允许闭爪/放料；不是从观察位再下降的距离。填相对上电最高位mm。'),
        'safe_lift': ('拿到料后先抬到最高处', '通常填0mm。抓好或放完先到这里，再收伸缩、转云台；不改变机构上电零位。'),
        'target_u': ('开始对准：相机目标Y（向下）', '保留旧变量名u，实际是Y毫米。把目标放在你希望夹爪对准的位置，读取35的Y填这里；控制目标减当前观测。'),
        'target_v': ('开始对准：相机目标X（向右）', '保留旧变量名v，实际是X毫米。读取35的X填这里；原料区Y误差修伸缩，X误差修底盘横向。'),
        'contact_u': ('抓/示教高度：相机目标Y（向下）', '到实际抓取/示教高度时，物块应在相机里的Y坐标，mm。下降中从开始目标线性过渡到此值。'),
        'contact_v': ('抓/示教高度：相机目标X（向右）', '到实际抓取/示教高度时，物块应在相机里的X坐标，mm；不是像素。'),
        'window_u': ('Y上下允许差多少', '当前目标Y与视觉Y的允许误差，mm；太小会一直等，太大会偏着抓。必须连续新帧满足。'),
        'window_v': ('X左右允许差多少', '当前目标X与视觉X的允许误差，mm；下降到抓取高度后仍要满足，不能只用高处对准结果。'),
        'gain_u': ('X误差修正力度', '抓取：底盘横向mm/mm；抓回/示教：云台输出轴deg/mm。先确认方向再提高，负号用于改变修正方向。'),
        'gain_v': ('Y误差修伸缩的力度', '每新视觉帧用Y误差乘此增益修伸缩，mm/mm。先小范围测试方向；它不是电机速度环PID。'),
        'max_step_mm': ('每张新图最多改多少mm', '限制伸缩/原料底盘单帧修正量，避免目标坐标跳变带着机构猛冲；不是总伸出长度。'),
        'max_step_deg': ('每张新图最多转云台几度', '抓回/示教每帧云台修正上限，输出轴度；原料抓取固定作业角，不用此项。'),
    }
    for suffix, (name, detail) in fields.items():
        HELP[f'eye_{family}_{suffix}'] = (title + '：' + name, detail)
    for ring in range(1, 4):
        HELP[f'eye_{family}_ring_yaw_{ring}'] = (
            f'地面{ring}号环：相对作业角再转几度',
            '实际目标=arm_work_yaw＋此值。它是角度偏移，不要直接填Watch绝对角；角度采集按钮会减去作业角后填入。抓回已不用此粗转角。')
        HELP[f'eye_{family}_ring_ext_{ring}'] = (
            f'地面{ring}号环：伸缩位置mm',
            '填相对上电收回零位的实测伸缩位置。放置用它去地面环；抓回/示教用它先去看物块，不是车盘槽位姿态。')

HELP.update({
    'eye_grab_approach_lift': ('双限位后稍微抬高跟随的高度', 'G3使用；只有伸缩到最长且实车底盘到前限才抬到这里。正常先从观察高度直接去抓取高度。'),
    'eye_align_x': ('2号参考目标：相机X向右', 'P0/P1共用；空爪把2号环放在希望的画面位置，读取35的X毫米填这里。码垛S0单独标定。'),
    'eye_align_y': ('2号参考目标：相机Y向下', '与上项是一组相机坐标，不是全场定位XY；P0/P1用同一组，不区分粗精两套。'),
    'eye_align_x_dir': ('快捷X方向', '+1保持；-1翻转相机X误差，测试方向用，立即写RAM。'),
    'eye_align_y_dir': ('快捷Y方向', '+1保持；-1翻转相机Y误差，测试方向用，立即写RAM。'),
    'eye_align_dead': ('参考目标离这个XY多近算到位', '相机平面距离容差mm；P0/P1/S0连续新帧满足才通过。'),
    'eye_align_yaw_dead': ('参考目标相对yaw允许差几度', '视觉相对偏角容差，度；不是全场绝对航向180/90。没有yaw测量而填0时，不能证明测准了航向。'),
    'eye_align_gain': ('空爪对参考目标时底盘修正力度', 'P0/P1/S0相机位置误差乘这个值控制底盘，受eye_base_hold_speed限速。不是机构PID。'),
    'eye_align_yaw_gain': ('空爪视觉纠航向力度', '放置/暂存用-yaw×此增益；正增益默认2。只改视觉逼近方向，全场定位锁航向/跑点不变；码垛S0同样使用负yaw反馈。'),
    'eye_base_dead': ('底盘回到记录位置允许差几mm', '放置、暂存、码垛和抓回回位用。默认距离≤3mm，航向用对中角度允许差（默认1°），两项独立停修。'),
    'eye_base_hold_speed': ('站内底盘微调最大速度', 'mm/s。对环、对中间底块、回记录位置共用；不是全场跑点速度。'),
    'eye_circle_stop_v': ('圆心目标X：相机向右', 'G1底盘同时按圆心X/Y逼近；当前默认39mm。对准后记录实际全场位姿为最前限位。'),
    'eye_circle_stop_u': ('圆心目标Y：相机向下', 'G1的Y目标，默认-1mm；与目标X一起参与底盘闭环。'),
    'eye_circle_dead': ('圆心XY到位允许误差', '圆心当前XY到目标XY的距离，默认3mm；连续eye_min_frames个新圆心帧达标才记录前限。'),
    'eye_circle_gain': ('圆心XY逼近力度', '相机毫米误差经当前相机到车体变换后乘此增益，速度受eye_base_hold_speed控制。'),
    'eye_circle_margin': ('旧推算余量（不再使用）', 'G1已改成真正按圆心XY到位后记录实际前限，不再用距离推算余量。'),
    'eye_front_x': ('实际前限：全场X（只读）', 'G1圆心XY真实对准后记录的定位X；后续沿记录航向判断是否越过前限。'),
    'eye_front_y': ('实际前限：全场Y（只读）', 'G1圆心XY真实对准后记录的定位Y；前限是对应航向的边界，不是固定限制地图Y。'),
    'eye_front_yaw': ('建立前限时底盘航向（只读）', '用于把相对前后位移换到同一张场地地图；不改变全场定位原始角度。'),
    'eye_obs_u': ('已采用的相机X向右', 'mm，旧成员名u；只有站号、件号、type、label符合当前任务才更新。'),
    'eye_obs_v': ('已采用的相机Y向下', 'mm，旧成员名v；没启动时看eye_wire_x/y或视觉HEX页。'),
    'eye_disk_count': ('圆心原始接收计数', '未启动也记录有效0x35 type6；0表示尚未收到圆心帧。'),
    'eye_disk_u': ('圆心X：相机向右', '当前圆心X，mm；直接来自0x35 type6的X字段。'),
    'eye_disk_v': ('圆心Y：相机向下', '当前圆心Y，mm；直接来自0x35 type6的Y字段。'),
    'arm_work_yaw': ('云台正对作业区的绝对角', '相对人工摆好的上电0位，当前默认-155°；有效反馈建立0位后自动转到此角。原料固定此角；抓回从此角开始视觉微调。'),
    'eye_tray_yaw': ('固定车盘口：云台绝对角', '相对上电0位，当前实测-14.43°；车盘转槽，夹爪每次去同一个口。'),
    'eye_tray_ext': ('固定车盘口：伸缩位置', '相对上电收回零位mm，当前实测26；不是地面环的伸出。'),
    'eye_tray_lift': ('固定车盘口：升降位置', '相对上电最高位mm，当前实测32；到此位置才抓/放车盘物料。'),
    'eye_open_deg': ('作业准备张开角（直接输出）', '当前140°。机构到观察/作业准备位置后张开，不再计算180减角度。'),
    'eye_tray_open_deg': ('空爪回车盘角（直接输出）', '放置/码垛：开始空爪回车盘时改为30°，转云台期间保持；到实际取料位置才闭爪10°。'),
    'eye_close_deg': ('取物闭爪角（直接输出）', '当前10°。四个状态机实际到抓取位置才闭爪，不再反向换算。'),
    'eye_release_deg': ('作业放料张开角（直接输出）', '当前140°。到实际放料姿态后才张开；随后空爪回车盘使用单独的30°。'),
    'eye_claw_close_ms': ('闭爪后等多久再抬起', '当前150ms，从闭爪命令发出计时；夹爪无物理反馈，软件角到位不代表已经夹牢。'),
    'eye_claw_open_ms': ('张爪后等多久再撤机构', '当前250ms，从张爪命令发出计时，并检查软件角；云台RM2006走真实角度反馈。'),
    'eye_tray_ms': ('旧料盘延时（停用）', '只读兼容项；料盘提前转，不再计时等待。仍检查软件角到位。'),
    'eye_rx_reason': ('35为什么没有被本动作采用', '0采用；1未启动仅记录；2字段错；3缺任务；4件号不符；5站号不符；6类型不符；7槽/环不符；8重复旧帧；9任务映射失败。'),
    'eye_timeout_ms': ('其他状态机单Case超时（抓取停用）', '原料抓取G0～G9不使用此超时，有效视觉可持续跟随；丢帧原位保持，等有效新帧恢复，不再抬高或回观察。其他状态机仍默认12000ms；抓回缺件停在原job报错。'),
    'eye_lost_ms': ('旧丢帧抬高时间（抓取停用）', '保留兼容字段。抓取丢帧只保持当前位置，不再等500ms后抬升；有效新帧恢复后从当前位置继续跟随。'),
    'eye_frame_ms': ('一张视觉坐标最多用多久', '默认150ms；超过即不参与跟随，必须继续收到新的35。心跳或旧33不能代替新观测。'),
    'eye_teach_drift': ('码垛示教后底盘允许偏多少', 'mm，默认3；超过要重新空爪示教，不能拿车已偏移后的机构姿态去放料。'),
    'eye_grab_lateral_max': ('原料区底盘左右最多挪多少', '以本次观察基准为中心，横向累计目标限幅，mm；受车道和机构范围限制。'),
    'eye_grab_back_max': ('原料区底盘最多后退多少', '伸缩到最短还够不到目标时允许后退的范围，mm；不是每帧退这么多。'),
    'eye_grab_forward_max': ('原料区底盘前移上限', '圆心算出的前移量还要受此总范围限制；未收到圆心时前移不放开。'),
    'eye_base_feed_speed': ('伸缩到边界后底盘前后挪多快', 'mm/s。最长还需伸时向前，最短还需收时向后；前进不能超过圆心前限。'),
    'eye_grab_fixed_mode': ('抓取动态/固定伸出模式', '0默认动态边下边跟；1在抓取高度固定到eye_grab_extend_mm，再用当前新帧XY窗口复核才闭爪。'),
    'eye_second_align': ('放置要不要下降再对一次2号环', '默认1：P0观察对准后，P1下降再按同一组XY对准。0只做P0，用于对比调试。'),
    'eye_rx_count': ('当前任务真正采用的35帧数', '未启动或件号/站号/标签不符时不增长；串口有没有收到先看eye_wire_count和视觉HEX记录。'),
    'eye_label': ('当前动作要拿/放的颜色', '由完整任务码查出；它不是35线上label。35物料label是车盘槽号。'),
    'eye_slot': ('当前动作的车盘槽', '1~3，对应料盘舵机槽角；由任务码顺序或码垛颜色映射决定。'),
    'eye_ring': ('当前动作的地面环', '1~3，决定放置/示教回放姿态，和车盘槽分开。'),
    'eye_ext_min': ('伸缩最里面的允许位置', '相对上电完全收回零位mm，当前0。动态跟随到这里还需收时，才允许底盘后退。'),
    'eye_ext_max': ('伸缩最外面的允许位置', '相对上电零位mm，当前139.98；实际标定机械可用行程，不要把转子角度填成毫米。'),
    'eye_ext_margin': ('伸缩最长/最短判断留多少余量', 'mm，当前1；闭爪还要求伸缩小于max-margin，避免刚好够到却马上超出行程。'),
    'arm_yaw_ratio': ('云台转子角换成输出角的减速比', '当前36×69÷41≈60.585；已按新齿轮比标定，不因抓取/放置切换而重置。'),
    'arm_yaw_dir': ('云台输出角的正负方向', '只用+1或-1，不填0；修改前先停动作并核对正反转。'),
    'field_rot_deg': ('定位XY安装旋转角（不改航向）', '当前45°只转换定位XY，不加到yaw。模块初始航向0°仍显示0°；启停区航向通过清零/对齐建立。'),
    'field_axes_confirmed': ('已实测确认全场跑点方向', '确认定位轴和底盘命令方向后写1，不等于定位已经清零；清零另外用loc_zero_cmd。'),
    'eye_setup_ready': ('机械零位/方向/姿态已核对', '实车完成采集后才勾选；不是收到35就自动开车。上电默认0，启动时检查。'),
    'eye_task_valid': ('已填好两轮完整任务', '81扫码成功自动置1；手填任务后也要置1，启动还会校验颜色集合和环号排列。'),
})

for batch in (1, 2):
    for slot in (1, 2, 3):
        HELP[f'eye_colors_{batch}_{slot}'] = (f'第{batch}轮车盘{slot}槽：颜色', '来自任务码该轮颜色组的相应位置，1~6；35物料label发槽号，下位机用此表查颜色。')
        HELP[f'eye_rings_{batch}_{slot}'] = (f'第{batch}轮车盘{slot}槽：放到哪个地面环', '来自任务码该轮环号组的相应位置，1~3；它是地面环，不是转料盘的槽号。')

for ring in range(1, 4):
    HELP[f'tray_id{ring}_deg'] = (f'车盘{ring}号槽：舵机角', '35的物料label是车盘槽号，颜色由本轮任务码对应；先把该槽转到固定取放口，记录0~270°舵机命令角。')
    for axis, word, unit in [('yaw', '云台绝对角', '度'), ('ext', '伸缩位置', 'mm'), ('lift', '升降位置', 'mm')]:
        HELP[f'eye_taught_{ring}_{axis}'] = (f'地面{ring}环示教结果：{word}', f'S1实际对准并下到示教高度后记录，单位{unit}；只读，S3回放使用，不手工当作固定姿态填写。')

for axis, title in [('ext', '伸缩'), ('lift', '升降'), ('gimbal', '云台')]:
    for loop, word in [('spd', '速度环'), ('ang', '位置环')]:
        for key, text in [('P', '误差出现时立即修正的力度'), ('I', '消除持续小误差的累积力度'),
                          ('D', '对误差变化的抑制力度'), ('Limit_Output', '这个环允许的最大输出')]:
            unit = '速度环输出电流指令值，不是直接填安培；位置环输出转子rpm上限。'
            HELP[f'{axis}_{loop}_{key}'] = (f'{title}{word} {key}', f'{text}。先小范围单测正反转，再调速度环，最后调位置环。{unit}保留你已调好的PID，不因切状态机而重置。')

CASE_HELP = {
    1: {
        0: 'G0 到观察伸出和观察高度，张开空爪。不等圆心。',
        1: 'G1 高位看本件物块。相机X修底盘左右，Y优先修伸缩。默认不前后移。',
        2: 'G2 高位确认。只看物块相对夹爪是否稳定，物块在转也能抓。够不到就等它转回。',
        3: 'G3 下降继续跟同一XY。偏离过大先停降纠偏，单帧漏检暂停但保留进度。到抓取高度后重新数有效稳定帧再闭爪。',
        4: 'G4 兼容旧步号，回G1重新跟随。',
        5: 'G5 保持已锁定伸缩，等闭爪软件角及夹持时间；不再视觉跟随。',
        6: 'G6 抓好后抬到safe_lift，再准备回车盘。',
        7: 'G7 底盘原位停车，机构回车盘放料并抬高。',
        8: 'G8 发43完成本件，按任务码进下一件；共三件。',
        9: 'G9 兼容等待：等有效物块后回G1，不抬高重搜。'},
    2: {
        0: 'P0 空爪在观察高度对2号环；目标用eye_align_x/y，不用eye_place_target_u/v。',
        1: 'P1 兼容旧步号，正常P0直接进P2。',
        2: 'P2 后爪取车盘物料：云台-15.84°、伸出132.25同时下降46.84；空爪先开到165°，到位后反向闭合到175°；后爪取料料盘角0/117/236。料盘软件角到位后再闭爪（抓取/抓回回盘放料仍用旧姿态和160°）。',
        3: 'P3 按任务地面环选ring_yaw/ext，到contact_lift才放料；底盘未回记录位就不推进。ring_yaw是相对作业角偏移。',
        4: 'P4 完成本件发43；下一件直接回P2，仍检查底盘位置。粗加工三件结束可自动抓回。'},
    4: {
        0: 'B0 每件先作业角、伸缩0、最高位，再伸到本环ring_ext和approach_lift；粗起点云台固定arm_work_yaw。',
        1: 'B1 在逼近高度对齐物块，记录实际云台和伸缩。',
        2: 'B2 锁定两轴下降至取物高度。',
        3: 'B3 确认机构到位，无低位视觉修正。',
        4: 'B4 实际姿态到位才闭爪，等待eye_claw_close_ms后抬最高；闭爪后不强求仍能看见物块。',
        5: 'B5料盘提前转抓取存料角，回原车盘姿态，实际到位放料；前两件160度，第三件20度。不在下降前转避碰角。',
        6: 'B6先抬最高，第三件此时开140度，料盘转本槽避碰角，再回工作角和伸缩0；全部回位后才发一次43，第三件也收尾。'},
    3: {
        0: 'S0 空爪先对2号底块；颜色查首批任务码，线上label发当前批对应取料槽。调observe_lift/ext、eye_align_x/y。',
        1: 'S1 依次示教地面1/2/3：开始位→边下降边视觉修正→实际到contact_lift、窗口稳定后记录三轴反馈。此步不发43。',
        2: 'S2 本环示教完成后取车盘物料；同放置P2：云台-15.84°、伸出132.25同时下降46.84；空爪先开到165°，到位后反向闭合到175°；1槽下降后30→0，2槽下降前147→117，3槽保持268。',
        3: 'S3 回放对应环eye_taught的真实云台/伸缩/升降姿态，到位才放爪，等待后抬最高。',
        4: 'S4 本次回放已经完成，转入完成步骤，不额外开合夹爪。',
        5: 'S5 成功发43换下一环；三件完成停止。底盘偏移超过eye_teach_drift要重示教。'}
}


def _legacy_case_groups(kind, step, station=2):
    """只列所选Case及其公共取放会用到的项；全参数页独立保留。"""
    family = {1: 'grab', 2: 'temp' if station == 4 else 'place', 3: 'stack', 4: 'back'}[kind]
    def fields(*names):
        return ['eye_%s_%s' % (family, name) for name in names]
    heights = fields('safe_lift')
    tracking = fields('target_v', 'target_u')
    if kind == 1:
        tracking += GRAB_TRACK
    elif kind == 3:
        tracking += STACK_TRACK
    elif kind == 4:
        tracking += BACK_TRACK
    relay = GRAB_FEED + ['eye_base_dead']
    limits = ['eye_ext_min', 'eye_ext_max', 'eye_ext_margin', 'eye_lift_min', 'eye_lift_max']
    frames = ['eye_min_frames', 'eye_frame_ms']
    base = ['eye_base_dead', 'eye_base_hold_speed']
    pick_tray = [('放置/码垛空爪回车盘取料：先到这个实际位置', TRAY_PICK_POSE + heights),
                 ('空爪先开到165、到位后闭合到175', TRAY_PICK_CLAW + ['eye_claw_close_ms']),
                 ('取料修正：1槽下降后转、2槽下降前转、3槽不转', ['eye_tray_pick1_deg', 'eye_tray_pick2_deg']),
                 ('车盘槽角（进入本件时已提前转盘）', TRAY)]
    release_tray = [('固定车盘口：收回0、转过去、伸出下降', TRAY_POSE + heights),
                    ('回盘放料：到位张开160，再等放料时间', ['eye_tray_open_deg', 'eye_claw_open_ms']),
                    ('车盘槽角（进入本件时已提前转盘）', TRAY)]
    if kind == 1:
        groups = {
            0: [('G0：把相机放到观察位置', fields('observe_lift', 'observe_ext', 'safe_lift') + ['arm_work_yaw']),
                ('机构到位后，准备张爪', ['eye_open_deg'])],
            1: [('G1 前后补偿，先确认两侧行程和板上开关，修改后重启本站', relay + limits),
                ('高位跟随与抓取XY', tracking + frames)],
            2: [('G2 高位确认相对稳定', fields('observe_lift') + tracking + frames),
                ('伸缩和底盘行程', relay + limits)],
            3: [('G3 下降继续跟随，到位闭爪', fields('contact_lift') + ['eye_close_deg']),
                ('下发闭爪角后等待', ['eye_claw_close_ms']),
                ('伸缩和底盘行程', relay + limits)],
            4: [],
            5: [('G5：闭爪后保持多久，再抬高', ['eye_claw_close_ms', 'eye_close_deg'])],
            6: [('G6：拿到料，先抬到最高处', heights)],
            7: [('G7：底盘原位停车，机构回车盘放料', [])] + release_tray,
            8: [('G8：本件完成，进下一件时预转槽位', TRAY)],
            9: [('G9兼容：原位等待有效物块帧', ['eye_frame_ms'])],
        }.get(step, [])
    elif kind == 2:
        groups = {
            0: [('P0：先看2号环的机构位置', fields('observe_lift', 'observe_ext', 'safe_lift') + ['arm_work_yaw']),
                ('空爪准备角', ['eye_open_deg']),
                ('2号环在相机里的目标XY（只对一次）', ALIGN),
                ('一次精对齐所需新帧', frames)],
            1: [('P1：兼容旧步号，按P0观察高度一次精定位', fields('observe_lift', 'observe_ext') + ALIGN + frames)],
            2: [('P2：回到记录位，确认本区标定', base + fields('calibrated'))] + pick_tray,
            3: [('P3 带料对任务环，补伸量填相对值', carry_fields(family) + ['arm_work_yaw']),
                ('相机X调云台、Y调伸缩', carry_track(family)), ('连续有效新帧', frames)],
            4: [('P4 对准后同时补伸和下降', fields('extra_mm','contact_lift') + limits),
                ('到位张爪，延时后抬高再发43', ['eye_release_deg','eye_claw_open_ms'] + heights + ['eye_auto_back'])],
        }.get(step, [])
    elif kind == 4:
        groups = {
            0: [('B0：先作业角、收回0、最高位', ['arm_work_yaw'] + heights),
                ('去看各环物块的伸出和开始高度', fields('ring_ext_1', 'ring_ext_2', 'ring_ext_3', 'approach_lift')),
                ('实际准备位置到位后张爪', ['eye_open_deg'])],
            1: [('B1：在逼近高度完成一次精对齐', fields('approach_lift')),
                ('对齐时：Y修伸缩，X修云台', tracking + limits), ('有效帧龄和连续到位帧数', frames)],
            2: [('B2：锁定云台和伸缩下降，不再看低位视觉', fields('contact_lift') + limits)],
            3: [('B3：只检查三轴实际到位，不重查视觉', fields('contact_lift')),
                ('当前机构实际位置（只读）', ['arm_yaw_now', 'arm_ext_now', 'arm_lift_now'])],
            4: [('B4：实际到位才闭爪，等够再抬高', ['eye_close_deg', 'eye_claw_close_ms'] + heights),
                ('实际反馈到位才闭爪', ['arm_yaw_now', 'arm_ext_now', 'arm_lift_now'])],
            5: release_tray,
            6: [('B6：本件完成，下一槽先转过去', TRAY)],
        }.get(step, [])
    else:
        groups = {
            0: [('S0：先在这里看2号底块', fields('observe_lift', 'observe_ext', 'safe_lift') + ['arm_work_yaw']),
                ('空爪准备角', ['eye_open_deg']),
                ('把中间底块对到相机这个XY，入窗先停车', STACK_ALIGN), ('确认新图像', frames)],
            1: [('S1：回到记录位，确认码垛标定', base + fields('calibrated'))] + pick_tray,
            2: [('S2 带料对同色底块', carry_fields(family) + ['arm_work_yaw']),
                ('相机X调云台、Y调伸缩', STACK_TRACK), ('连续有效新帧', frames)],
            3: [('S3 对准后同时补伸和下降', fields('extra_mm','contact_lift') + limits)],
            4: [('S4 到位松爪，延时后抬高', ['eye_release_deg','eye_claw_open_ms'] + heights)],
            5: [('S5 抬高后发43，预转下一槽', TRAY)],
        }.get(step, [])
    # 同一Case涉及多个公共步骤时，同一个参数只显示一次。
    result, seen = [], set()
    for title, names in groups:
        unique = [name for name in dict.fromkeys(names) if name not in seen and
                  not (kind == 2 and station == 4 and name == 'eye_auto_back')]
        seen.update(unique)
        if unique:
            result.append((title, unique))
    return result


def description(name, fallback=''):
    """给出人类可读标题与说明；说明缺省时用固件/源码的原始描述。"""
    if name in HELP:
        return HELP[name]
    if name.startswith('eye_'):
        rest = name[4:]
        for key, word in _FAMILY.items():
            if rest.startswith(key + '_'):
                pretty = word + ' · ' + rest[len(key) + 1:]
                break
        else:
            pretty = '眼 · ' + rest
    elif name.startswith('tray_id'):
        pretty = '料盘槽位 ' + name[-4:]
    elif name.startswith('field_'):
        pretty = '全场 ' + name[6:]
    elif name.startswith('zone2_'):
        pretty = '停区2 ' + name[6:]
    elif name.startswith('loc_'):
        pretty = '定位 ' + name[4:]
    elif name.startswith('arm_'):
        pretty = '机构 ' + name[4:]
    else:
        pretty = name
    return pretty, (fallback or ('eye_debug_table.inc 参数：' + name))

COMMON += [("电机实际总线与七电机反馈计数", ["motor_can_bus"] + ["base_rx_%d" % i for i in range(1,5)] + ["arm_rx_5", "arm_rx_6", "arm_rx_7"])]

# 2026-12-12 实测标定：此处覆盖上方历史说明，角度均为面板绝对角。
HELP.update({
    'eye_second_align': ('已取消低位二次精定位（兼容只读）', '放置仅在观察高度对齐2号环；写此旧字段不会恢复二次精定位。'),
    'eye_open_deg': ('空爪作业准备张开角', '140°，空爪准备只下发角度，不等待软件角或软延时。'),
    'eye_close_deg': ('夹物闭爪角', '10°，三轴实际到取料位置才闭爪；夹物等待用eye_claw_close_ms。'),
    'eye_release_deg': ('作业区放料张开角', '140°，实际放料位置到位才开，放物等待用eye_claw_open_ms。'),
    'eye_tray_open_deg': ('车盘张开角（存料/空爪取料）', '160°。抓取/抓回放到车盘时，到位张开并等放物延时；放置/码垛空爪回盘时提前张开，不等开爪延时。'),
    'eye_claw_open_ms': ('放开物块后等待', '仅真正放物后使用，默认250ms；空爪准备不使用。仍检查舵机软件角，但软件角不是物理反馈。'),
    'eye_claw_close_ms': ('夹住物块后等待', '实际机构到取料位置后才闭爪，默认150ms；等待完才抬高。'),
    'eye_tray_yaw': ('固定车盘口云台角', '实测-14.43°，相对电机上电零位。'),
    'eye_tray_ext': ('固定车盘口伸缩', '实测0mm。'),
    'eye_tray_lift': ('固定车盘口升降', '实测43.66mm，下降为正。'),
    'eye_grab_lateral_max': ('原料底盘左右单侧范围', '中心左右各120.25mm，总宽240.5mm；此参数填单侧值，不填总宽。中心是G1圆心逼近完成的基准。'),
    'eye_ext_max': ('伸缩最外允许位置', '实测139.98mm；状态机和机构采集共用，固定放置目标不能超过此值；码垛不需要填三环固定伸出。'),
    'eye_lift_min': ('升降最高允许位置', '0mm，以上电最高位为零。'),
    'eye_lift_max': ('升降最大下降位置', '实测168.45mm；状态机姿态检查和机构采集共用。'),
    'eye_error': ('状态机错误码', '35=本站参数超出实测行程。粗加工与第一轮暂存三环已同步实测值，不再存在旧150mm默认冲突。'),
})
for _family in ('grab', 'place', 'temp', 'back', 'stack'):
    if _family in ('place', 'temp'):
        HELP['eye_' + _family + '_approach_lift'] = ('预留旧低位精定位高度', '本版取消下降后二次精定位，此参数不再参与放置流程。')
    elif _family in ('back', 'stack'):
        HELP['eye_' + _family + '_approach_lift'] = ('一次视觉精对齐高度', '先在此高度完成XY精对齐，再锁定云台/伸缩下降到contact_lift。')
        for _axis in ('u', 'v'):
            HELP['eye_' + _family + '_contact_' + _axis] = ('预留旧低位视觉目标', '本版下降后不再精定位，不读取此低位目标；用target_u/v标定上方对齐目标。')
    else:
        HELP['eye_grab_contact_u'] = ('抓取全程目标Y向下', '与开始目标一致为4mm；目标X=8、Y=4，保持运动抓取跟随。')
        HELP['eye_grab_contact_v'] = ('抓取全程目标X向右', '与开始目标一致为8mm，下降时不再换成旧目标。')
COMMON.append(('实测伸缩/升降行程（状态机与采集共用）', ['eye_ext_min', 'eye_ext_max', 'eye_lift_min', 'eye_lift_max']))
MOTOR_GROUPS.append(('实测升降行程', ['eye_lift_min', 'eye_lift_max']))
CASE_HELP[2][1] = 'P1兼容旧步号，按P0观察高度对齐；不会再下降做第二次精定位。P0对齐后直接进P2。'
CASE_HELP[4][1] = 'B1在approach_lift用新35完成一次XY精对齐，连续新帧稳定且机构到位后锁定实际云台/伸缩。'
CASE_HELP[4][2] = 'B2保持锁定的云台/伸缩，下降到contact_lift，只等实际三轴到位，不再等低位视觉。'
CASE_HELP[4][3] = 'B3只确认实际三轴到位，直接进闭爪步，不再复核低位视觉窗口。'
CASE_HELP[3][1] = 'S1每环先在approach_lift精对齐，再锁定云台/伸缩下降至contact_lift；实际到位记录三轴反馈，低位不再精定位。'

HELP['eye_place_contact_lift'] = ('三环共同放料高度', '实测166.33mm；三轴实际到位才张开140°放料。不是二次精定位高度。')
for _i, _ext, _abs, _offset in ((1, 102.31, -112.94, 42.06), (2, 40.35, -155.04, -0.04), (3, 104.72, -196.57, -41.57)):
    HELP['eye_place_ring_ext_' + str(_i)] = (str(_i) + '号环实测伸出', '实测' + str(_ext) + 'mm，相对上电收回零位。')
    HELP['eye_place_ring_yaw_' + str(_i)] = (str(_i) + '号环云台偏移（不是绝对角）', '面板填' + str(_offset) + '°；加上arm_work_yaw=-155°，实际云台到' + str(_abs) + '°。改变作业角后要重新核对。')

for _family in ('back', 'stack'):
    for _axis, _direction in (('u', 'Y左右'), ('v', 'X前后')):
        HELP['eye_' + _family + '_window_' + _axis] = (_direction + '一次精对齐允许误差', '只在approach_lift精对齐时按连续新帧判断；随后锁住云台/伸缩下降，不再检查低位视觉窗口。')

# 码垛三环固定表停用：起点继承当前实际姿态，以视觉相对偏差示教。
for _name in STACK_RING:
    HELP[_name] = ('码垛旧固定表（兼容只读）', '码垛不读取本参数；不要标定三环固定伸出或固定云台角。示教通过视觉相对XY修正，最终实际姿态见eye_taught。')
CASE_HELP[3][1] = 'S1沿当前实际云台/伸缩，只抬回approach_lift；用视觉相对XY修正两轴完成精对齐，锁定两轴下降至contact_lift，实际到位记录eye_taught。下一环沿当前姿态开始，不走固定三环表。'

# 码垛逐件与视觉43同步：当前环示教 -> 取料 -> 放料 -> 真实43 -> 下一环。
CASE_HELP[3][0] = 'S0进站只做一次2号底块基准定位，随后进入当前件S1。'
CASE_HELP[3][1] = 'S1按当前件(1/2/3环)用视觉相对XY精对齐，锁住两轴下降并记录本环实际姿态；马上进S2取料，不等三环全示教。此时不发43。'
CASE_HELP[3][2] = 'S2当前环已记录，从对应车盘槽取本件物料，到实际姿态闭爪并等待后抬高。'
CASE_HELP[3][3] = 'S3回放本件环的实际示教姿态，到位放料、等待并抬高。'
CASE_HELP[3][5] = 'S5物料已放好且机构抬高，发一次43；视觉切下一底块，MCU回S1示教下一环。三件完成停止。'
HELP['eye_back_target_v'] = ('已标定抓回目标X向右', '用户已从面板写回源码：-0.8mm，保留，不要求重复标定。')
HELP['eye_back_target_u'] = ('已标定抓回目标Y向下', '用户已从面板写回源码：6.6mm，保留。')
HELP['eye_stack_target_v'] = ('已标定码垛目标X向右', '用户已从面板写回源码：-2.7mm，保留。')
HELP['eye_stack_target_u'] = ('已标定码垛目标Y向下', '用户已从面板写回源码：8.2mm，保留。')

# 第一轮暂存与粗加工使用同一组已测放置机械姿态。
for _suffix in ('contact_lift', 'ring_yaw_1', 'ring_ext_1', 'ring_yaw_2', 'ring_ext_2', 'ring_yaw_3', 'ring_ext_3'):
    _title, _text = HELP['eye_place_' + _suffix]
    HELP['eye_temp_' + _suffix] = ('暂存：' + _title, '与已标定放置三环一致。' + _text)

# 最终相机约定：X向右/Y向下。旧成员名保留；只交换用户指定的原料两个目标。
for _family in ('grab', 'place', 'temp', 'back', 'stack'):
    HELP['eye_' + _family + '_target_v'] = ('目标X向右（旧名target_v）', '0x35第一个坐标X，画面右为正；不与Y互换。')
    HELP['eye_' + _family + '_target_u'] = ('目标Y向下（旧名target_u）', '0x35第二个坐标Y，画面下为正；不与X互换。')
    HELP['eye_' + _family + '_window_v'] = ('X向右允许误差', '相机X误差窗口，mm；旧名window_v。')
    HELP['eye_' + _family + '_window_u'] = ('Y向下允许误差', '相机Y误差窗口，mm；旧名window_u。')
    HELP['eye_' + _family + '_gain_u'] = ('X横向修正增益', '相机X误差；原料修底盘横移，抓回/码垛修云台。正负号沿用现场值。')
    HELP['eye_' + _family + '_gain_v'] = ('Y伸缩修正增益', '相机Y误差修伸缩，保留原增益和正负号。')
HELP['eye_grab_contact_v'] = ('抓取全程目标X向右', '按用户要求从旧(4,8)交换为新(8,4)，X=8mm。')
HELP['eye_grab_contact_u'] = ('抓取全程目标Y向下', '按用户要求交换，Y=4mm；观察/跟随/抓取全程相同。')
HELP['eye_circle_stop_v'] = ('圆心目标X向右', '用户要求交换原(-1,39)，现在X=39mm；G1双轴逼近。')
HELP['eye_circle_stop_u'] = ('圆心目标Y向下', '用户要求交换后Y=-1mm；G1双轴逼近。')

# 伸缩正方向最终确认：伸出为正，不是电机正转。
HELP['ext_dir'] = ('伸缩方向：伸出为正', '当前-1：电机正转实际回收，伸出100mm目标应为零位转子角减100/ext_k。目标和反馈共用此方向。')
HELP['ext_k'] = ('伸缩每转子度对应毫米', '当前0.008241833mm/转子度，比例填正值；伸出/收回方向由ext_dir=-1决定。')
HELP['eye_grab_observe_ext'] = ('观察位绝对伸出量', '100表示相对收回零位伸出100mm，不是从当前位置再走100mm，也不是收回100mm。启动流程会先到收回0，再到此观察伸出量。')
HELP['eye_grab_extend_mm'] = ('固定模式绝对伸出量', '仅eye_grab_fixed_mode=1时使用；相对收回零位的伸出mm，不是相对位移。动态模式先看观察位伸出。')
HELP['lift_dir'] = ('升降方向：下降为正', '当前-1，下降正毫米对应负转子角。0必须建立在最高位；本轮保留已标定方向。')
HELP['lift_k'] = ('升降每转子度对应毫米', '当前0.008241833mm/转子度；比例为正，下降方向由lift_dir=-1决定。')
HELP['gimbal_servo_scale'] = ('旧PWM云台倍率（当前不用）', '云台现为RM2006；此旧倍率不改变云台电机速度，请调云台位置环/速度环。')
HELP['claw_servo_scale'] = ('旧夹爪倍率（当前不用）', '当前夹爪Servo_Ctrl直接下发绝对角，倍率不参与；夹物/放物时序由实际机构到位及150/250ms等待决定。')

HELP['eye_ext_min'] = ('伸缩内侧限位mm', '相对完全收回零位；不得小于0。底层还会限制在物理行程0～139.98mm内。')
HELP['eye_ext_max'] = ('伸缩外侧限位mm', '当前139.98；可缩小调试范围，填大也不能突破底层139.98mm行程。')
HELP['eye_lift_min'] = ('升降最高限位mm', '相对最高零位向下为正；不得小于0，底层不允许越过最高位。')
HELP['eye_lift_max'] = ('升降最下限位mm', '当前168.45；可缩小调试范围，填大也不能突破底层168.45mm行程。')

HELP['eye_disk_flags'] = ('圆心原始可见标志', '0=不可见；1=标记可见；2=触边；4=歧义。收圆心帧不代表识别成功，G1还要求新鲜/匹配且连续对准。')
HELP['eye_wait'] = ('当前抓取正在等什么', '新版入口状态栏将100～112翻译为初始回位、观察、圆心、物块、XY新帧、实际高度/伸缩到位、夹物、回盘或恢复。')

HELP.update({
 'eye_back_yaw_speed': ('抓回B1云台微调速度', '输出轴deg/s，默认20；来回超调先调小。不影响回盘动作。'),
 'eye_back_ext_speed': ('抓回B1伸缩微调速度', 'mm/s，默认70；只影响B1视觉微调。'),
  'eye_back_smooth_ms': ('抓回B1目标平滑时间', 'ms，默认80；大一些更柔和，0仍然限速。'),
  'eye_back_kp_u': ('抓回云台P项', 'X向右误差转云台目标的比例。'),
  'eye_back_kp_v': ('抓回伸缩P项', 'Y向下误差转伸缩目标的比例。'),
  'eye_back_kd_u': ('抓回云台D项', '误差变化抑制云台过冲。'),
  'eye_back_kd_v': ('抓回伸缩D项', '误差变化抑制伸缩过冲。'),
  'eye_back_accel_yaw': ('抓回云台目标加速度', '限制视觉目标变化速度，越小越柔和。'),
  'eye_back_accel_ext': ('抓回伸缩目标加速度', '限制视觉目标变化速度，越小越柔和。'),
})

HELP.update({
 'eye_grab_still_mm': ('已停用：组内偏移上限', '抓取稳定只看X/Y是否都在±窗口内，连续帧数满足即算稳定。'),
 'eye_grab_still_frames': ('稳定帧数', '和eye_min_frames取较大值；只看连续在窗口内的新帧，不再看相对速度或组内偏移。'),
 'eye_grab_observe_ext': ('G0观察位伸出', 'G1到G3都按相机Y调节。'),
 'eye_grab_approach_lift': ('旧跟随高度（不用）', '从观察位直接跟随到抓取高度。'),
 'eye_grab_contact_u': ('旧低位目标Y（不用）', '高低共用抓取XY。'),
 'eye_grab_contact_v': ('旧低位目标X（不用）', '高低共用抓取XY。'),
 'eye_grab_fixed_mode': ('旧固定开关（不用）', '始终跟随到闭爪。'),
 'eye_grab_extend_mm': ('旧固定伸出（不用）', 'G3仍用相机Y修伸缩。'),
 'eye_circle_stop_u': ('旧圆心Y（不参与原料抓取）', '视觉圆心仍接收和记录，不再作为G1推进或前限的前提。'),
 'eye_circle_stop_v': ('旧圆心X（不参与原料抓取）', '视觉圆心仍接收和记录，不再作为G1推进或前限的前提。'),
 'eye_front_x': ('旧圆心前限X（不再建立）', '本版从进站点按eye_grab_forward_max限制向前余量。'),
 'eye_front_y': ('旧圆心前限Y（不再建立）', '仅兼容读数；不参与新转盘流程。'),
 'eye_front_yaw': ('旧圆心前限航向（不再建立）', '新流程使用进站航向，不等圆心建立。'),
 'eye_disk_flags': ('圆心原始可见标志（只记录）', '0不可见、1可见、2触边、4歧义；新抓取只看type1物块帧。'),
})

HELP.update({
 'eye_align_yaw_gain': ('放置视觉纠航向力度', 'P0使用相机相对yaw；码垛S0改为锁进站定位yaw，不使用此视觉增益。'),
 'eye_stack_base_gain': ('S0底盘XY修正力度', '码垛底盘对中间底块专用，默认0.6；误差mm乘此值得到mm/s。XY入窗立即停止平移，再确认三张新图，不影响S1云台/伸缩。'),
  'eye_stack_base_speed': ('S0底盘XY合速度上限', '码垛S0专用，当前上限100mm/s；限制平移合速度。原eye_base_hold_speed仍管其他动作和底盘回位。'),
  'eye_align_kp': ('放置底盘P项', '放置观察位相机误差转车体速度的P项。'),
  'eye_align_kd': ('放置底盘D项', '放置观察位误差变化抑制底盘漂移。'),
  'eye_align_accel': ('放置底盘加速度上限', '限制放置精定位车体速度变化。'),
  'eye_stack_align_kp': ('码垛S0底盘P项', '中间底块误差转车体速度的P项。'),
  'eye_stack_align_kd': ('码垛S0底盘D项', '中间底块误差变化抑制漂移。'),
  'eye_stack_align_accel': ('码垛S0底盘加速度上限', '限制S0车体速度变化。'),
 'eye_align_yaw_dead': ('S0/P0航向到位容差', '放置看视觉相对角；码垛看进站航向与定位航向的差，度。'),
 'eye_stack_gain_u': ('码垛旧X增益入口（共用抓回）', 'S1实际每周期使用eye_back_gain_u，请在抓回/码垛XY页修改共用值。'),
 'eye_stack_gain_v': ('码垛旧Y增益入口（共用抓回）', 'S1实际每周期使用eye_back_gain_v。码垛自己的目标XY和高度不变。'),
})

HELP.update({
    'eye_grab_feed_enable': ('底盘前后补偿 0关 1开', '前后行程都填正数再开；启动本站时锁存，运行中修改需重新启动本站。关时横移仍可用。'),
    'eye_grab_forward_max': ('前限：朝转盘 +X（mm）', '地图X目标最多到进站X加前限距离，超出按前限走。'),
    'eye_grab_back_max': ('后限：远离转盘 −X（mm）', '地图X目标最小到进站X减后限距离。'),
    'eye_front_x': ('前限地图 X', '进站X加前限距离。'),
    'eye_grab_still_frames': ('旧稳定帧数（停用）','抓取到高度后等一张有效图。'),
    'eye_grab_ext_share': ('伸缩承担比例', '开补偿后0.8表示伸缩先承担80%，到端点时底盘再补。'),
    'eye_grab_rel_speed': ('已停用：相对速度门槛', '抓取不再因相对速度丢帧或停降，只保留参数编号。'),
    'eye_grab_drop_window': ('已停用：下降暂停窗口', '抓取不再因偏差超过此值暂停下降，只保留参数编号。'),
    'eye_grab_max_step_mm': ('伸缩目标最多领先多少', 'mm。限制伸缩指令与实测值之间的距离。'),
    'eye_grab_target_v': ('抓取X 向右', '高位和下降共用，X调底盘横移。'),
    'eye_grab_target_u': ('抓取Y 向下', '高位和下降共用，Y优先调伸缩。'),
    'eye_ext_margin': ('伸缩端点余量 mm', '实测距端点小于此值，开启补偿后可由底盘接力。'),
    'eye_base_feed_speed': ('前后补偿限速 mm/s', '零航向向前对应场地X负。'),
    'eye_stack_teach_drift': ('示教后允许的底盘偏移', '超出后回到底盘基准重做本件示教，mm。'),
    'eye_align_yaw_dead': ('S0/P0航向容差', 'P0看视觉相对角，S0看全场定位距0°还差多少。'),
    'eye_align_yaw_gain': ('放置视觉纠偏力度', '只用于P0相对角纠偏。'),
    'eye_stack_base_gain': ('S0位置误差倍率', '和S0的P、D相乘，合速度再受上限约束。'),
})

for suffix, axis in [('v', 'X 底盘左右'), ('u', 'Y 伸缩前后')]:
    for key, title, hint in [
        ('kp', 'P', '每差1mm给多少mm/s，默认3。'),
        ('kd', 'D', '用新图的误差变化减小超调，默认0.15。'),
        ('speed', '限速', 'mm/s，速度上限。'),
        ('accel', '加速度', 'mm/s²，越大响应越快。'),
        ('window', '抓取窗口', '绝对误差mm，高位确认和闭爪都要满足。')]:
        HELP['eye_grab_%s_%s' % (key, suffix)] = (axis + ' ' + title, hint)
for name in ('far_enable','far_x','far_y','ext_ratio'):
    HELP['eye_grab_' + name] = ('旧远位参数（不用）', 'G1至G3共用同一抓取XY。')

# 现场标定按实际执行顺序显示。P0和暂存共用视觉基准，P3分开记姿态。
HELP.update({
    'eye_align_x': ('P0 2号环目标 X 向右', '空爪在观察位，车停在三环放置基准。填相机X毫米。粗加工和暂存共用。'),
    'eye_align_y': ('P0 2号环目标 Y 向下', '与X取自同一张2号环有效图。这里填图像Y，不填全场定位Y。'),
    'eye_align_dead': ('P0 允许偏差半径', '单位mm。XY合成距离、视觉相对航向都要进窗。'),
    'eye_back_target_v': ('B1 抓回目标 X 向右', '逼近高度下夹爪对好物块时的X，控制云台。'),
    'eye_back_target_u': ('B1 抓回目标 Y 向下', '同一姿态的Y，控制伸缩。到位后只下降。'),
    'eye_back_approach_lift': ('B1 看物块的升降高度', 'B0先到这个高度。B1完成唯一一次精对齐。'),
    'eye_back_contact_lift': ('B2 抓回闭爪高度', '锁定云台、伸缩后下到这里，实际到位再闭爪。'),
    'eye_frame_ms': ('视觉有效帧龄（共用）', '从上一张有效图计时。抓取允许单张不可见，但不能靠重复漏检刷新有效期。'),
    'eye_min_frames': ('到位新帧数（共用）', '原料高位和低位分别计数，取该值与抓取稳定帧数的较大值。'),
})
for _ring in (1, 2, 3):
    HELP['eye_back_ring_ext_%d' % _ring] = ('抓回%d号环起始伸出' % _ring, 'B0先到此处看物块。B1还会继续修伸缩，填绝对伸出量mm。')
    for _prefix, _area in [('eye_place_', '粗加工'), ('eye_temp_', '暂存')]:
        HELP[_prefix+'ring_yaw_%d' % _ring] = ('%s%d号环云台偏移' % (_area,_ring), '填实测云台角减去arm_work_yaw。③点动页可换算。')
        HELP[_prefix+'ring_ext_%d' % _ring] = ('%s%d号环放料伸出' % (_area,_ring), '填相对上电零点的实际伸出量mm。与抓回起始伸出分开。')
HELP.update({
    'eye_tray_pick_yaw': ('放置/码垛空爪回车盘取料：云台角', '实测绝对角，当前-15.84°；不是相对作业角偏移。'),
    'eye_tray_pick_ext': ('放置/码垛空爪回车盘取料：伸出', '实测伸出量，当前132.25mm。云台到位后与升降同时伸出/下降。'),
    'eye_tray_pick_lift': ('放置/码垛空爪回车盘取料：下降', '实测下降高度，当前46.84mm（下降为正）。'),
    'eye_tray_pick_open_deg': ('放置/码垛取料张爪角', '当前165°；空爪回车盘时先张开到此角。'),
    'eye_tray_pick_close_deg': ('放置/码垛取料闭合角', '当前175°；伸出下降到位后反向闭合到此角。'),
    'eye_tray_yaw': ('抓取/抓回回盘放料：云台角', '实测-14.43°；放置/码垛空爪取料改用eye_tray_pick_*。'),
    'eye_tray_ext': ('抓取/抓回回盘放料：伸缩', '实测0mm；放置/码垛空爪取料改用eye_tray_pick_*。'),
    'eye_tray_lift': ('抓取/抓回回盘放料：升降', '实测43.66mm；放置/码垛空爪取料改用eye_tray_pick_*。'),
    'eye_tray_open_deg': ('抓取/抓回回盘放料张开角', '160°；放置/码垛空爪取料张爪角改用eye_tray_pick_open_deg=165°。'),
})

# 带料视觉版 Case 和实际面板字段。旧三环姿态及示教值保留在全参数页。
CASE_HELP[2] = {
    0: 'P0 空爪对准2号环，记录底盘位置和航向，只做一次。',
    2: 'P2 反夹取料。按任务码取本件，取料到位后闭爪175°。',
    3: 'P3 抬高收回，转作业角，伸到带料观察位。新图X修云台、Y修伸缩。',
    4: 'P4 锁实际云台角，实际伸出加补伸，同时下降。到位放料，抬起后发43。'}
CASE_HELP[3] = {
    0: 'S0 空爪对中间底块，全场定位航向目标0°。仅定位，不发43。',
    1: 'S1 按地面1→2→3，从第二轮车盘取同色料，闭爪175°。',
    2: 'S2 转作业角到带料观察位。只用当前底块新图，X修云台、Y修伸缩。',
    3: 'S3 当前伸出加补伸，同时下降到码垛高度。锁定后不再看低位图。',
    4: 'S4 三轴实际到位才松爪，等软件角和放料延时，再抬升。',
    5: 'S5 抬升完成发一次43，下一件回S1。'}
HELP['eye_release_deg'] = ('反夹放料松爪角', '放置和码垛共用，默认165°。回车盘存料另用160°。')
HELP['eye_align_yaw_dead'] = ('底盘航向容差°', '放置用视觉相对角，码垛用全场定位0°。')
HELP['eye_align_yaw_gain'] = ('放置视觉纠航向力度', '只影响放置P0。码垛S0用全场定位0°。')
for _area, _title in [('place','粗加工'), ('temp','暂存'), ('stack','码垛')]:
    _p = 'eye_' + _area + '_'
    for _key, _caption, _tip in [
        ('view_ext','带料起始伸出 mm','从车盘拿料转回作业角后，先伸到这里看目标。填绝对伸出量。'),
        ('approach_lift','带料逼近高度 mm','从最高位向下的距离。在这个高度量相机XY。'),
        ('target_v','带料目标 X 向右','夹着物料，补伸前的相机X，单位mm。修云台。'),
        ('target_u','带料目标 Y 向下','和X同一帧的相机Y，单位mm。修伸缩。'),
        ('extra_mm','对准后再伸多少 mm','填相对增量。最终伸出=对准时实际伸出+此值。和下降同时执行，0表示只下降。'),
        ('contact_lift','最后放料高度 mm','对齐后下降到这里，三轴到位才松爪。'),
        ('calibrated','确认带料标定 0关 1开','确认本区带料XY、补伸和高度后填1。0时对中后停在取料前。'),
        ('window_v','X允许误差 mm','入窗后停止修云台。'), ('window_u','Y允许误差 mm','入窗后停止修伸缩。'),
        ('max_step_deg','每帧修云台上限 °','相对实际角度。'), ('max_step_mm','每帧修伸缩上限 mm','相对实际伸出。')]:
        HELP[_p+_key] = (_title+' '+_caption, _tip)
    if _area != 'temp':
        for _key in ('kp_u','kd_u','kp_v','kd_v','accel_yaw','accel_ext','yaw_speed','ext_speed','smooth_ms'):
            _caption = {'kp_u':'X修云台P','kd_u':'X修云台D','kp_v':'Y修伸缩P','kd_v':'Y修伸缩D',
                        'accel_yaw':'云台加速度 °/s²','accel_ext':'伸缩加速度 mm/s²',
                        'yaw_speed':'云台速度 °/s','ext_speed':'伸缩速度 mm/s','smooth_ms':'平滑时间 ms'}[_key]
            HELP[_p+_key] = (('放置' if _area == 'place' else _title)+' '+_caption,
                             '只影响带料逼近。粗加工和暂存共用放置PD，码垛、抓回各自独立。')

HELP['eye_grab_min_ext'] = ('抓取最小伸出 mm（0关）', '从收回零位量，填绝对伸出量。高位不足时边退边伸，须在启动前启用前后补偿并填好前后行程。后限不够就保持高位。')
CASE_HELP[1].update({1:'伸出不足时高位边退边伸，达标后重新等两张入窗且帧差合格的新图。',2:'兼容旧步号，同G1。',3:'下降同步跟随低位XY，实际高度和XY到位直接闭爪；缺图暂停，不抬回高位。',5:'闭爪后等设定保持时间和软件角到位再抬升。'})
CASE_HELP[2].update({2:'前爪取料，闭合后计时。',3:'先抬净，再纠偏、收缩、转云台、伸出、下降。',4:'松爪抬高，纠偏再发43。'})
CASE_HELP[3].update({1:'前爪取料。',2:'先抬净，再纠偏、收缩、转云台、伸出、下降。',3:'检查固定落点。',4:'松爪抬升。',5:'纠偏后发43。'})

# 正式流程：按面板动作编号分组，放置与暂存共用对中参数，固定落点各自独立。
PD_GROUP = {}
for k, title, axes in [
    (1,'G1 高位跟随',[('grab','v','相机X → 底盘左右'),('grab','u','相机Y → 伸缩')]),
    (2,'P0 放置 / 暂存共用',[('align','','空爪对环 → 底盘XY')]),
    (3,'S0 码垛',[('stack_align','','中间底块 → 底盘XY')]),
    (4,'B1 抓回',[('back','u','相机X → 云台'),('back','v','相机Y → 伸缩')])]:
    names = []
    for family, suffix, axis in axes:
        for term, tip in [('p','按当前误差修正'),('d','按连续新帧的误差变化率修正')]:
            name = f'eye_{family}_k{term}' + ('_'+suffix if suffix else '')
            HELP[name] = (axis+' '+term.upper(),title+'。'+tip+'。'+('还要乘S0位置倍率。' if k==3 else ''))
            names.append(name)
    PD_GROUP[k] = (title+' · 视觉PD', names)

def fixed_group(family):
    title = {'place':'粗加工','temp':'暂存','stack':'码垛'}[family]
    prefix = 'eye_'+family+'_'
    keys = []
    for i in range(1,4):
        for axis,label,tip in [('yaw','云台偏移 °','实际角=作业角+偏移，不能填绝对角。'),('ext','伸出 mm','从零位算起的绝对伸出长度。')]:
            key = f'{prefix}ring_{axis}_{i}'
            HELP[key] = (f'{title}{i}环{label}',tip)
            keys.append(key)
    HELP[prefix+'contact_lift'] = (title+'放料高度 mm','从最高位向下量，固定姿态到位才松爪。')
    return title+' · 固定三环',keys+[prefix+'contact_lift',prefix+'safe_lift']

FIXED = {f:fixed_group(f) for f in ('place','temp','stack')}
PICK = ('前爪车盘取料',TRAY_PICK_POSE + TRAY_PICK_CLAW + TRAY + ['eye_tray_pick1_deg','eye_tray_pick2_deg','eye_claw_close_ms'])
RELEASE = ('放料后抬升',['eye_release_deg','eye_claw_open_ms','eye_base_hold_speed'])
HELP.update({'eye_tray_pick_open_deg':('前爪取料张开角','默认160°。'), 'eye_tray_pick_close_deg':('前爪取料闭合角','默认10°，下发后开始计时。'), 'eye_release_deg':('前爪放料松爪角','默认140°。'), 'eye_grab_observe_ext':('观察伸出 mm','高位跟随，G3下降中继续视觉修正。')})
APPROACH[1] = [PD_GROUP[1]] + APPROACH[1][:2] + [('G1 窗口与速度',[n for n in GRAB_TRACK if n not in PD_GROUP[1][1]+['eye_grab_still_frames']]+['eye_frame_ms'])]
APPROACH[4] = [PD_GROUP[4]] + APPROACH[4][:2] + [('B1 速度与步长',[n for n in BACK_TRACK if n not in PD_GROUP[4][1]])]
MECHANICS[1] = [(t.replace('G1~G3','G1'),[n for n in ns if n!='eye_grab_still_frames']) for t,ns in MECHANICS[1]]
for k, families, params in [(2,('place','temp'),ALIGN),(3,('stack',),STACK_ALIGN)]:
    observe = [f'eye_{f}_observe_{a}' for f in families for a in ('ext','lift')]
    center = ('空爪对中与限速',list(dict.fromkeys(params+observe+['arm_work_yaw','eye_min_frames','eye_frame_ms','eye_align_yaw_dead'])))
    rings = [FIXED[f] for f in families]
    APPROACH[k] = [PD_GROUP[k],center]+rings
    MECHANICS[k] = [center,PICK]+rings+[RELEASE]
    MEASURE_FIELDS[k] = [(n,a,m) for n,a,m in MEASURE_FIELDS[k] if not n.endswith(('view_ext','extra_mm','approach_lift'))]+[(n,'ext','absolute') for _,ns in rings for n in ns if '_ring_ext_' in n]

def case_parameter_groups(kind, step, station=2):
    if kind == 1 and step == 10:
        return [('第三件放下后，抬最高再张爪', ['eye_open_deg', 'eye_lift_min'])]
    if kind in (2,3):
        stack = kind==3
        f = 'stack' if stack else 'temp' if station==4 else 'place'
        if step==0:
            skip = 'eye_place_' if f=='temp' else 'eye_temp_'
            return [PD_GROUP[kind],('空爪对中',[n for n in APPROACH[kind][1][1] if not n.startswith(skip) and n not in PD_GROUP[kind][1]]+['eye_open_deg'])]
        if step==(1 if stack else 2): return [PICK]
        if step==(2 if stack else 3) or (stack and step==3): return [FIXED[f],('作业基准',['arm_work_yaw','eye_base_hold_speed'])]
        return [RELEASE] if step==4 else []
    groups = _legacy_case_groups(kind,step,station)
    if step==1 or (kind==1 and step==2):
        ignore = PD_GROUP[kind][1]+(['eye_grab_still_frames','eye_min_frames'] if kind==1 else [])
        return [PD_GROUP[kind]]+[(t,[n for n in ns if n not in ignore]) for t,ns in groups]
    return groups
HELP['eye_grab_pair_mm'] = ('G1 两帧允许差 mm', '已停用帧间变化限制；只要求两张有效新图各自进窗。')
HELP.update({'eye_grab_window_v':('高位X允许误差','高位每张图进窗条件；低位按独立低位目标和同一窗口闭爪。'), 'eye_grab_window_u':('高位Y允许误差','高位每张图进窗条件；低位按独立低位目标和同一窗口闭爪。'), 'eye_grab_target_v':('高位X目标','向右为正，控制横移。'), 'eye_grab_target_u':('高位Y目标','向下为正，优先控制伸缩。'), 'eye_grab_still_frames':('已停用','高位固定两张有效新图入窗，低位用当前新图判断闭爪。'), 'eye_grab_contact_lift':('低位抓取高度','边下降边跟随，实际高度到位且有效新图在低位窗口内才闭爪。')})

HELP['eye_grab_open_deg'] = ('原料预张角 °', '只影响抓取。0或不大于闭合角则沿用公共开角。下一次准备张爪生效，先核对物块间隙。')
APPROACH[1][2][1].append('eye_grab_open_deg')
MECHANICS[1][0] = (MECHANICS[1][0][0], ['eye_grab_open_deg'] + MECHANICS[1][0][1])
HELP['eye_grab_side_boost'] = ('G1 横移窗口边缘倍率', '默认1.8，1恢复线性PD。只加强横移靠近窗口的响应，窗口中心减弱，仍受速度和加速度限制。')
PD_GROUP[1][1].append('eye_grab_side_boost')

# G3下降闭环跟随，低位目标独立标定。
GRAB_DROP_FIELDS = ['eye_grab_low_x','eye_grab_low_y','eye_grab_drop_speed','eye_grab_lift_dead',
                    'eye_grab_drop_p','eye_grab_drop_i','eye_grab_drop_d']
GRAB_BASE_FIELDS = ['eye_grab_yaw_p','eye_grab_yaw_d','eye_grab_yaw_p_high','eye_grab_yaw_d_high',
                    'eye_grab_yaw_share','eye_grab_slew_mix'] + ['eye_grab_kv%d'%i for i in range(1,5)] + ['eye_grab_ka%d'%i for i in range(1,5)]
PD_GROUP[1][1].extend(GRAB_BASE_FIELDS + GRAB_DROP_FIELDS)
CASE_HELP[1].update({1:'两张有效新图各自进窗就下降，无帧间变化限制。最小伸出仍需满足。',
 2:'兼容G1。',
 3:'边下降边跟随底盘横移和伸缩。低位XY独立标定。高度入容差且有效新图在低位窗内即闭爪；短漏检停XY继续下降，超帧龄保持高度，恢复后继续。'})
for name, desc in {'eye_grab_low_x': '低位相机X向右mm，需标定', 'eye_grab_low_y': '低位相机Y向下mm，需标定', 'eye_grab_drop_speed': 'G3升降目标下降速度mm/s', 'eye_grab_lift_dead': '抓取升降到位容差mm', 'eye_grab_drop_p': 'G3升降速度环P', 'eye_grab_drop_i': 'G3升降速度环I', 'eye_grab_drop_d': 'G3升降速度环D', 'eye_grab_yaw_p': '抓取底盘纠航P', 'eye_grab_yaw_d': '抓取底盘纠航D', 'eye_grab_yaw_share': '抓取纠航占比'}.items():
    HELP[name] = (desc, '仅原料抓取生效；低位目标初值复制高位，需要现场填写。')
for i in range(1,5):
    HELP['eye_grab_ka%d'%i] = ('抓取轮%d前馈Ka'%i, '轮顺序左前、右前、右后、左后，仅抓取跟随时生效。')
for i in range(1,5):
    HELP['eye_grab_kv%d'%i] = ('抓取轮%d速度前馈Kv'%i, '轮顺序左前、右前、右后、左后；与横移模式3的四轮Kv前馈同一算法，仅抓取跟随时生效。')
HELP['eye_grab_yaw_p'] = ('抓取低速纠航P', '默认3.5，取专项CSV中记录的参数；低高速默认一致，不套未经验证的4.0。')
HELP['eye_grab_yaw_d'] = ('抓取低速纠航D', '默认0.18，取专项CSV中记录的参数；与高速默认一致。')
HELP['eye_grab_yaw_p_high'] = ('抓取高速纠航P', '设定横移限速≥200mm/s使用，默认3.5；100～200按比例过渡。')
HELP['eye_grab_yaw_d_high'] = ('抓取高速纠航D', '默认0.18；100～200按比例过渡。')
HELP['eye_grab_yaw_share'] = ('抓取纠航占比', '默认0.8，按横移速度限制纠航角速度；与横移模式3一致。')
HELP['eye_grab_slew_mix'] = ('抓取高速纠航优先权重', '默认0.75；横移>100mm/s时按速度增加纠航优先，0关闭；与横移模式3一致。')
APPROACH[1].append(('G3 下降跟随和闭爪', GRAB_DROP_FIELDS))

GRAB_DROP_FIELDS.extend(['eye_grab_close_x', 'eye_grab_close_y'])
PD_GROUP[1][1].extend(['eye_grab_close_x', 'eye_grab_close_y'])
HELP['eye_grab_close_x'] = ('低位闭爪X容差 mm', '默认8，高位两帧窗口仍单独设置。无需新帧到达与高度到位恰好同周期。')
HELP['eye_grab_close_y'] = ('低位闭爪Y容差 mm', '默认8，只要求当前帧可见、属于本任务且在有效帧龄内；不可见帧不能闭爪。')
CASE_HELP[1][3] = '下降中跟随。高度进容差且当前可见有效帧在低位闭爪窗口内就闭爪，不等底盘位置/航向、电机低速或额外新帧。'

GRAB_DROP_FIELDS.extend(['eye_grab_ext_ang_p','eye_grab_lift_ang_p'])
PD_GROUP[1][1].extend(['eye_grab_ext_ang_p','eye_grab_lift_ang_p'])
HELP['eye_grab_ext_ang_p'] = ('抓取伸缩角度环P', '默认24，仅抓取时使用，其余动作保留原值；近目标分段减力仍保留。')
HELP['eye_grab_lift_ang_p'] = ('抓取升降角度环P', '默认24，抓取的升降和回盘阶段使用。')
CASE_HELP[1][7] = '前两件车盘160度放下；第三件直接20度放料并等100ms，进入G10抬升，最高位再开140度。'
CASE_HELP[1][10] = 'G7已在车盘直接开20度放下第三件并等待，G10保持20度抬最高，再开140度，随后复核。'

PLACE_RING_LIFT = ['eye_place_ring_lift_1','eye_place_ring_lift_2','eye_place_ring_lift_3']
FIXED['place'][1].extend(PLACE_RING_LIFT)
FIXED['place'][1].remove('eye_place_contact_lift')
FIXED['place'][1].append('eye_place_contact_lift')
for i, angle in enumerate([-115.09,-152.79,-191.38],1):
    HELP['eye_place_ring_lift_'+str(i)] = (f'放置{i}号环下降高度 mm', '本环独立高度，从最高位向下为正。')
    HELP['eye_place_ring_yaw_'+str(i)] = (f'放置{i}号环云台偏移 °', f'实际角=arm_work_yaw+此偏移；作业角-155度时，本次标定绝对角{angle}度。')
HELP['eye_place_contact_lift'] = ('后爪放置放料高度 mm', '当前168.45（升降最底）；P4下降到该高度后松爪。')

VERIFY_FIELDS = ['eye_verify_enable','eye_verify_yaw','eye_verify_ext','eye_verify_lift','eye_verify_cmd',
                 'eye_verify_state','eye_verify_seq','eye_verify_result','eye_verify_seen','eye_verify_retries']
MECHANICS[1].append(('车盘入槽复核 0x2C/0x37',VERIFY_FIELDS))
CASE_HELP[1][11] = '放下后空爪移到复核观察位，发0x2C；没有通过不得发本件0x43。'
CASE_HELP[1][12] = '等匹配0x37；通过才发43。明确失败自动回G0工作观察位，按相同件号/颜色/槽位继续抓，不发43。3秒无应答保持，写eye_verify_cmd=1重新复核。'
for name in VERIFY_FIELDS:
    HELP[name] = (name, '默认开启；收到匹配0x37失败回工作观察位重抓本件，超时仍保持。检测位置须能看见车盘。')

FIXED['place'][1].extend(['eye_place_pose_mm','eye_place_pose_deg'])
HELP['eye_place_pose_mm'] = ('放置机构位置容差 mm', '默认0.5，伸缩和升降实际位置满足才松爪，不额外等电机低速。')
HELP['eye_place_pose_deg'] = ('放置云台容差 °', '默认0.2，实际角到位才松爪。')

GRAB_DROP_FIELDS.append('eye_grab_lift_rpm')
PD_GROUP[1][1].append('eye_grab_lift_rpm')
HELP['eye_grab_lift_rpm'] = ('抓取升降速度上限 rpm', '默认7500，原值6000；与下降目标速度共同限制速度。')
HELP['eye_verify_enable'] = ('入槽复核开关', '本版默认1。匹配0x37失败回工作观察位重抓本件，不发43；无应答超时仍保持。0兼容旧视觉。')
HELP['eye_verify_yaw'] = ('复核云台方向', '放下后抬升时自动锁存当前角，不额外旋转。')
HELP['eye_verify_ext'] = ('复核伸缩位置 mm', '默认收回0；须使空爪移出车盘检测视野。')
HELP['eye_verify_lift'] = ('复核升降位置 mm', '默认最高位0；实际升降和伸缩到位后发送0x2C。')

TRAY_NEW = ['eye_pick_tray_1','eye_pick_tray_2','eye_pick_tray_3','eye_tray_after_1','eye_tray_after_2','eye_tray_after_3',
            'eye_place_prepare_first','eye_place_prepare_next','eye_pick_prepare_ms']
PICK[1].extend(TRAY_NEW)
MECHANICS[4].append(('抓回存料与抬高后避碰',['eye_back_open_deg','eye_back_open_ms']+TRAY+TRAY_NEW[3:6]+['eye_grab_last_clear_deg','eye_grab_last_clear_ms']))
for name in TRAY_NEW+['eye_back_open_deg','eye_back_open_ms']:
    HELP[name] = (name, '取车盘角与夹起抬高后的避碰角分开；不在取料下降前转到避碰角。')
CASE_HELP[3] = {0:'旧版主体：每件空爪100度，由底盘视觉对准当前底块，不记录机构姿态做回放。',
 1:'回车盘按放置准备角预合，前两件回盘实际到位后再等准备时间；取料位置到位才闭爪，夹稳抬高后转避碰角。',
 2:'沿用现有取盘避碰，回固定工作角；伸缩到独立绝对放料位置，同时下降。底盘停车，不回全场记录车位。',
 3:'实际固定姿态到位后开爪放料。',4:'等放料完成，伸缩收0并抬最高。',5:'收回抬升实际到位后发一次43，下一件回S0底盘重新对准。'}
HELP['eye_stack_extra_mm'] = ('旧相对补伸（已停用）','不再做观察伸出加补伸，现用eye_stack_view_ext固定绝对伸出。')
HELP['eye_stack_view_ext'] = ('码垛固定放料伸出（绝对）mm','旧版逻辑使用此参数，直接从伸缩0点算总伸出；当前值保留给你标定，不是再加这么多。')
APPROACH[3].append(('码垛空爪底盘定位与固定绝对伸出',['eye_stack_align_x','eye_stack_align_y','eye_stack_align_dead','eye_stack_base_gain','eye_stack_base_speed','eye_stack_view_ext','eye_stack_contact_lift']))

# Keep only the parameters used by the current stack workflow in its Case pages.
for name in ('eye_tray_pick1_deg','eye_tray_pick2_deg','eye_tray_pick_open_deg','tray_id1_deg','tray_id2_deg','tray_id3_deg'):
    if name in PICK[1]: PICK[1].remove(name)
HELP['eye_pick_prepare_ms'] = ('取盘下降前/夹紧等待 ms','默认100。放置/码垛前两件：回盘机构、料盘和当前准备角到位后重计100ms才下降；取料位置到位才闭10度，再单独等100ms。原料抓取不共用。')
HELP['eye_align_speed'] = ('放置S0平移限速 mm/s','默认20，仅限空爪对2号环，不改变带料回位速度。')
HELP['eye_align_yaw_max'] = ('放置S0纠航限速 rad/s','默认0.10，约5.7度/s，叠加实测角速度阻尼，减轻左右摆头。')
HELP['eye_align_d_filter_ms'] = ('放置S0 D项平滑 ms','默认80，平滑图像变化项；0关闭，当前XY误差不做延迟滤波。')
HELP['eye_tray_pick1_deg'] = ('旧槽1修正角（已停用）','改用eye_tray_after_1，夹住并抬高后才旋转。')
HELP['eye_tray_pick2_deg'] = ('旧槽2修正角（已停用）','改用eye_tray_after_2，不在取料下降前旋转。')
_case_groups_before_stack = case_parameter_groups
def case_parameter_groups(kind, step, station=2):
    if kind == 2:
        return rear_groups(station).get(step, [])
    if kind == 4 and step == 5:
        return [('回盘存料姿态及提前转盘',TRAY_POSE+TRAY+['eye_back_safe_lift','eye_tray_open_deg','eye_claw_open_ms','eye_grab_last_clear_deg','eye_grab_last_clear_ms'])]
    if kind == 4 and step == 6:
        return [('先抬高再避碰，回位后发43',['eye_back_safe_lift','eye_release_deg','arm_work_yaw']+TRAY_NEW[3:6])]
    if kind == 1 and step in (7,10):
        groups = _case_groups_before_stack(kind,step,station) if step == 7 else []
        return [('第三件20度放料与抬升',['eye_grab_last_clear_deg','eye_grab_last_clear_ms','eye_lift_min','eye_release_deg'])]+groups
    if kind == 1 and step in (11,12):
        return [('入槽复核，不通过不发43',VERIFY_FIELDS)]
    if kind == 1 and step == 3:
        return [('G3低位继续跟随，高度与XY到位立即闭爪',['eye_grab_low_x','eye_grab_low_y','eye_grab_close_x','eye_grab_close_y','eye_frame_ms'] + PD_GROUP[1][1] + ['eye_grab_contact_lift','eye_grab_lift_dead','eye_grab_drop_speed','eye_grab_lift_rpm','eye_grab_lift_ang_p','eye_grab_drop_p','eye_grab_drop_i','eye_grab_drop_d','eye_close_deg','eye_claw_close_ms','eye_ext_min','eye_ext_max','eye_lift_min','eye_lift_max'])]
    if kind != 3:
        return _case_groups_before_stack(kind,step,station)
    if step == 0:
        return [PD_GROUP[3],('空爪逐件底盘对准',['eye_stack_align_x','eye_stack_align_y','eye_stack_align_dead',
          'eye_stack_base_gain','eye_stack_base_speed','eye_stack_observe_ext','eye_stack_observe_lift','arm_work_yaw'] + STACK_ZERO_FIELDS + STACK_MOVE_FIELDS)]
    if step == 1: return [PICK]
    if step == 2:
        return [('固定工作角与绝对放料伸出',['arm_work_yaw','eye_stack_view_ext','eye_stack_contact_lift','eye_stack_safe_lift']+TRAY_NEW[3:6])]
    return [('码垛放料与收回',['eye_release_deg','eye_claw_open_ms','eye_stack_safe_lift'])] if step in (3,4,5) else []
APPROACH[3] = [PD_GROUP[3],('底盘对准目标与固定绝对放料',['eye_stack_align_x','eye_stack_align_y','eye_stack_align_dead',
 'eye_stack_base_gain','eye_stack_base_speed','eye_stack_observe_ext','eye_stack_observe_lift','eye_stack_view_ext','eye_stack_contact_lift'])]
MECHANICS[3] = [PICK,('码垛固定绝对伸出与高度',['arm_work_yaw','eye_stack_observe_ext','eye_stack_observe_lift',
 'eye_stack_view_ext','eye_stack_contact_lift','eye_stack_safe_lift']),RELEASE]

HELP['eye_verify_state'] = ('入槽复核状态', '0空闲，1等待0x37，2通过，3明确失败，4超时。')
HELP['eye_verify_seq'] = ('本次复核序号', '重发原序号，人工重检才换新序号；与观测帧序号独立。')
HELP['eye_verify_result'] = ('视觉复核结果', '0通过，1未命中，4相机/无新图/检测点异常，5任务不符或忙；255尚无结果。')
HELP['eye_verify_seen'] = ('复核看见的颜色', '必须与任务码目标颜色相同才通过；0表示未命中。')
HELP['eye_verify_retries'] = ('本次请求重发次数', '每1000ms重发原帧，最多2次。')

PD_GROUP[1][1].extend(['eye_grab_yaw_enable','eye_grab_yaw_max'])
HELP['eye_grab_yaw_enable'] = ('抓取纠航开关（不挡抓取）', '1轻纠向全场0度，0关闭抓取转向输出；两种都不等车体yaw到位。')
HELP['eye_grab_yaw_max'] = ('抓取纠航限速 rad/s', '默认0.4，与横移模式3一致，仍受横移占比限幅。')
HELP['eye_grab_side_boost'] = ('窗口附近增强倍率', '本版默认1不额外增强；进入本步窗口后横移目标为0。')
CASE_HELP[1][1] = '两张有效新图各自入窗即可下降，不看底盘yaw；横移进窗先制动，不继续追中心。'
CASE_HELP[1][3] = '下降中继续跟随。高度与低位XY满足立即闭爪，不看底盘yaw。低位横移死区使用独立闭爪X窗口。'

CASE_HELP[2][2] = '回盘准备首件20度、后续40度。前两件等云台/伸缩/料盘和准备角到位后，再等100ms才下降；下降到取料高度才闭10度，夹紧另等100ms。'

MECHANICS[1].append(('第三件放料避碰',['eye_grab_last_clear_deg','eye_grab_last_clear_ms']))
HELP['eye_grab_last_clear_deg'] = ('第三件放料角 °','默认20，在车盘高度直接松至20度，抬到最高再开140度。')
HELP['eye_grab_last_clear_ms'] = ('第三件20度放料后等待 ms','默认100，G7等待后抬升，G10不重复等。其他等待沿用上一版。')

HELP['eye_align_min_speed'] = ('放置S0窗外微移 mm/s','默认3，XY还没入2mm窗但P输出太小挪不动时保留微移；入窗立即停，0关闭。')
HELP['eye_align_yaw_kd'] = ('放置S0纠航D阻尼','默认0.25，按全场yaw的新定位帧求角速度，抑制来回摆头；只影响放置/暂存S0。')

HELP['eye_place_prepare_first'] = ('放置/码垛首件回盘准备角 °','使用当前写回源码的值。带料时保持闭爪，不用这个空爪准备角。')
HELP['eye_place_prepare_next'] = ('放置/码垛后续回盘准备角 °','与首件独立，使用当前写回值；取料实际到位后才给最终闭合角。')
HELP['eye_stack_prepare_deg'] = ('旧码垛独立准备角（已停用）','原值保留，不再参与码垛取料；当前统一用放置首件/后续准备角。')

CASE_HELP[1][1] = '高位双轴入窗立即停修；三张有效图内两张入窗才下降，允许中间一张出窗，当前出窗绝不下降。单帧漏检沿用原容忍。'
CASE_HELP[1][3] = '下降继续跟随，X/Y各用低位窗口，入窗立即停修；高度及当前有效XY满足立即闭爪，不增加帧数、速度或航向门槛。'
CASE_HELP[2][2] = '沿用当前回盘准备角和取盘等待；P2全程保持底盘基准，机构并行执行，到位才闭爪，不新增底盘到位门槛。'

# 放置逐件视觉回准：自动记图像坐标，固定三环机构参数保持。
PLACE_REFERENCE_FIELDS = ['eye_place_ref_mask', 'eye_place_ref_x1', 'eye_place_ref_y1', 'eye_place_ref_x2', 'eye_place_ref_y2', 'eye_place_ref_x3', 'eye_place_ref_y3', 'eye_place_align_ring', 'eye_place_align_x', 'eye_place_align_y']
CASE_HELP[2].update({
    0:'P0空爪对2号环后停车，收齐三环参考XY。此处不发43，不回盘取料。',
    1:'P1每件空爪回同一观察位，底盘把任务环移回该环自己的参考XY，更新本件守点后进P2。',
    3:'P3沿用固定三环云台/伸缩/高度；先抬高和盘避碰，取料后不再用视觉追环。',
    4:'P4三轴及本件守点合格才开爪；抬高收尾后发43，下一件回P1。'})
CASE_HELP[3][0] = 'S0直接对本件1→2→3底块，不先对2号。35的label是对应第二批车盘槽，可能不按123排列。'
HELP['eye_place_ref_mask'] = ('本次三环参考齐全位图（只读）','环1=1、环2=2、环3=4；齐全显示7。P0停车后自动采集，不是手填示教。')
for _ring in (1,2,3):
    for _axis in ('x','y'):
        HELP[f'eye_place_ref_{_axis}{_ring}'] = (f'环{_ring}参考相机{_axis.upper()}（只读）','P0对2号环后记录的本环画面位置。每次启动重采；不是全场坐标，不写回源码。')
HELP['eye_place_align_ring'] = ('本件校正哪个环（只读）','按任务码选择地面环；与车盘取料槽区分。')
for _axis in ('x','y'):
    HELP[f'eye_place_align_{_axis}'] = (f'当前实际视觉{_axis.upper()}目标（只读）','P0使用手填2号环目标；P1使用本件圆环自动记录的参考，不把三环都对到同一XY。')
HELP['eye_second_align'] = ('旧低位二次对环（已停用）','当前P1为取料前观察位逐件视觉回准，与下降二次精定位无关。')
HELP['eye_align_x'] = ('P0初次对2号环X目标','相机X向右。P1不直接用本值，而用各环在此基准下记录的参考XY。')
HELP['eye_align_y'] = ('P0初次对2号环Y目标','相机Y向下。每件在同一观察姿态回准，不生成机构示教姿态。')
APPROACH[2].append(('P0三环参考 / P1本件视觉目标（只读）',PLACE_REFERENCE_FIELDS))
MECHANICS[2].append(('自动三环图像参考（非示教）',PLACE_REFERENCE_FIELDS))

# 码垛保持本站路线航向，不使用视觉yaw；S0检查航向到位，不追回底盘XY。
STACK_ZERO_FIELDS = ['eye_stack_min_frames', 'eye_stack_align_min_speed', 'eye_stack_align_filter_ms', 'eye_stack_yaw_p', 'eye_stack_yaw_d', 'eye_stack_yaw_max', 'eye_stack_yaw_dead']
CASE_HELP[3][0] = 'S0按1→2→3对本件底块；XY入3mm窗且路线yaw误差≤0.5°后按新帧确认再取料。全程仅用定位保持本站路线航向，视觉yaw忽略。'
for _name,_title,_tip in [
 ('eye_stack_min_frames','码垛XY/yaw到位新帧数','当前2帧；XY入3mm窗且车身与路线目标的yaw误差≤eye_stack_yaw_dead才计数。'),
 ('eye_stack_align_min_speed','码垛窗外最低微移 mm/s','恢复原码垛XY，默认0关闭额外最低微移。'),
 ('eye_stack_align_filter_ms','码垛D项平滑 ms','恢复原码垛XY，默认0使用原单帧PD。'),
 ('eye_stack_yaw_p','码垛路线航向P','只用全场定位yaw，不用视觉yaw；只转向，不追回原XY。'),
 ('eye_stack_yaw_d','码垛路线航向角速度阻尼D','由定位新帧计算yaw角速度，抑制回正反摆。'),
 ('eye_stack_yaw_max','码垛路线纠航限速 rad/s','默认0.15，作用S0至S5；S0按eye_stack_yaw_dead检查到位。'),
 ('eye_stack_yaw_dead','码垛路线航向停修/到位死区 °','默认0.5，既决定是否继续转向，也决定S0能否完成取料确认。')]:
 HELP[_name]=(_title,_tip)
APPROACH[3].append(('码垛独立确认与路线航向保持',STACK_ZERO_FIELDS))
MECHANICS[3].append(('保持路线航向，不追回XY',STACK_ZERO_FIELDS[3:]))

HELP['eye_grab_yaw_floor'] = ('抓取低速纠航可用额度 rad/s','默认0.04，仅有效跟随且底盘平移时提高转向限幅，允许输出仍可为0；不挡下降/闭爪，0恢复纯速度比例限幅。')
PD_GROUP[1][1].append('eye_grab_yaw_floor')
HELP['eye_grab_close_x'] = ('低位闭爪X容差 mm','当前5，沿用现场面板已设值。高度到位、当前有效图在X/Y窗口才闭爪，不看yaw。')
HELP['eye_grab_close_y'] = ('低位闭爪Y容差 mm','当前5；与高位目标及窗口独立。不是无效图也能闭爪。')

# 当前抓取：高位确认后下降继续跟随，低位坐标独立标定。
CASE_HELP[1][1] = '高位三张有效图内两次入窗，当前图入窗即可下降；中间一次漏检保留确认，最多300ms。没图停修，不看yaw或物块速度。'
CASE_HELP[1][3] = '下降同时跟随，目标按实际高度切到低位XY。实际高度到位且当前有效图进入低位窗口即闭爪，不加确认帧数、yaw、低转速门槛。漏图暂停，不抬回高位。'
HELP['eye_grab_fixed_mode'] = ('旧模式编号（已停用）','当前统一下降继续低位跟随，不由此编号切换。')
HELP['eye_grab_drop_speed'] = ('G3跟随下降目标速度 mm/s','当前720；保留已翻倍速度，实际速度受电机上限和机械响应限制。')
HELP['eye_grab_lift_rpm'] = ('抓取升降转速上限 rpm','当前15000；只影响抓取，PID不翻倍。')
HELP['eye_grab_low_x'] = ('低位抓取目标X 向右 mm','实际抓取高度处的物块相机X；与高位目标独立，下降按实际高度过渡，到位容差内直接用低位目标。')
HELP['eye_grab_low_y'] = ('低位抓取目标Y 向下 mm','实际抓取高度处的物块相机Y；伸缩持续跟随该目标，不锁高位伸出。')
HELP['eye_grab_close_x'] = ('低位闭爪X容差 mm','当前5；低位横移停修和闭爪使用同一窗口，进入即停，不要求额外新帧。')
HELP['eye_grab_close_y'] = ('低位闭爪Y容差 mm','当前5；高度到位且当前有效图XY均入窗即可闭爪，不用旧图或不可见帧闭爪。')
HELP['eye_grab_confirm_ms'] = ('高位一次漏检保留确认 ms','默认300。只保留高位进窗计数，不延长150ms控制图龄；连续两帧漏检清确认。')
APPROACH[1].append(('低位目标与高位漏帧记忆',['eye_grab_low_x','eye_grab_low_y','eye_grab_close_x','eye_grab_close_y','eye_grab_confirm_ms']))
MECHANICS[1].append(('低位跟随目标与闭爪窗口',['eye_grab_low_x','eye_grab_low_y','eye_grab_close_x','eye_grab_close_y']))
PD_GROUP[1][1].append('eye_grab_confirm_ms')

# 码垛S0真正使用的轮组内环、横移纠航和四轮前馈。
STACK_MOVE_FIELDS = ['eye_stack_move_yaw_p', 'eye_stack_move_yaw_d', 'eye_stack_yaw_share', 'eye_stack_move_yaw_max', 'eye_stack_slew_mix', 'eye_stack_kv1', 'eye_stack_kv2', 'eye_stack_kv3', 'eye_stack_kv4', 'eye_stack_ka1', 'eye_stack_ka2', 'eye_stack_ka3', 'eye_stack_ka4', 'stack_sp_P', 'stack_sp_I', 'stack_sp_D', 'eye_stack_yaw_cap','eye_work_yaw']
APPROACH[3].append(('S0横移纠航与四轮实际速度PID',STACK_MOVE_FIELDS))
HELP['stack_sp_P']=('码垛S0四轮速度环P','当前默认6，S0平移期间直接作用四轮速度环；其他动作恢复原轮环。')
HELP['stack_sp_I']=('码垛S0四轮速度环I','默认0.15，只作用码垛S0有效目标平移。')
HELP['stack_sp_D']=('码垛S0四轮速度环D','默认0.20；不要和相机XY外环D混用。')
HELP['eye_stack_min_frames']=('码垛XY/yaw到位新帧数','当前2帧；XY入3mm窗且路线yaw误差≤eye_stack_yaw_dead才计数。')
HELP['eye_stack_align_min_speed']=('码垛窗外最低微移 mm/s','当前12，解决近点输出太小；入3mm窗口立即停平移。0关闭。')
HELP['eye_stack_align_filter_ms']=('码垛XY D项平滑 ms','当前60，仅滤误差变化率；不平滑当前位置误差。')
for _n,_title,_tip in [
 ('eye_stack_move_yaw_p','S0平移纠航P（复用抓取同款）','P=3.5；S0平移时只用定位yaw纠向本站路线角。'),
 ('eye_stack_move_yaw_d','S0平移纠航D（复用抓取同款）','D=0.18；按定位角速度阻尼。'),
 ('eye_stack_yaw_share','S0转向占轮速余量（0.8）','按平移合速度hypot(back,right)分配；最低0.04沿用eye_grab_yaw_floor。'),
 ('eye_stack_move_yaw_max','S0平移纠航最大（0.4 rad/s）','与抓取同款；实际还受平移速度额度和最低额度限制。'),
 ('eye_stack_slew_mix','S0高速轮组纠航优先','默认0.75，横移命令超过100才开始；当前限速100不触发。'),
 ('eye_stack_yaw_cap','S0当前转向余量（只读）','本周期实际平移纠航限幅，不代表实际转速。')]:HELP[_n]=(_title,_tip)
for _i,_wheel in enumerate(('左前','右前','右后','左后'),1):
 HELP[f'eye_stack_kv{_i}']=(f'{_wheel}码垛速度前馈Kv','默认0，不猜未测的持续补偿。')
 HELP[f'eye_stack_ka{_i}']=(f'{_wheel}码垛起步Ka','默认左前4、其他0；右前已独转，不再增加右前启动补偿。')
CASE_HELP[3][0]='S0对当前1→2→3底块；最高100、窗外最低12；平移纠航复用抓取同款，XY 3mm且路线yaw误差≤0.5°后按新帧确认再取料。'

# 后爪放置只走P2~P4，站2和站4各自标定相机目标、高度。
CASE_HELP[2] = {
    2: 'P2 后爪回车盘取料，闭爪后保持，再进P3。',
    3: 'P3 抬高、料盘避碰、伸缩收到54，再转正到观察位。伸出52.15、升降0观察，底盘对环，贴边图可纠偏和确认，XY与路线表作业yaw均到位才推进。',
    4: 'P4 持续保持底盘位置和路线航向PD，边伸至139.71边纠航；航向到位再下降至167.04，松爪前再检查路线航向。松爪后先抬高、收到54、转回车盘，每件发一次43。'}
HELP.update({
    'eye_align_x': ('旧P0空爪目标 X（已停用）', '后爪放置观察目标改用eye_place_target_v/u；此参数仅保留旧调试。'),
    'eye_align_y': ('旧P0空爪目标 Y（已停用）', '后爪放置观察目标改用eye_place_target_v/u；此参数仅保留旧调试。'),
    'eye_align_dead': ('旧放置XY门（已停用）', '后爪放置改用码垛S0当前eye_stack_align_dead，当前3mm。'),
    'eye_align_yaw_dead': ('旧放置航向窗（停用）', '后爪P3使用eye_stack_yaw_dead检查路线yaw误差。'),
    'eye_align_kp': ('旧放置横移P（已停用）', '后爪放置改用码垛S0当前eye_stack_align_kp/eye_stack_base_gain。'),
    'eye_align_kd': ('旧放置横移D（已停用）', '后爪放置改用码垛S0当前eye_stack_align_kd/eye_stack_base_gain。'),
    'eye_align_accel': ('旧放置横移加速度（已停用）', '后爪放置改用码垛S0当前eye_stack_align_accel。'),
    'eye_align_speed': ('旧放置横移速度上限（已停用）', '后爪放置改用码垛S0当前eye_stack_base_speed。'),
    'eye_align_yaw_gain': ('旧放置视觉纠航力度（已停用）', '后爪流程改用全场定位yaw；此视觉增益不再参与。'),
    'eye_align_x_dir': ('旧P0 X反向（已停用）', '后爪放置相机XY目标由eye_place参数直接确定。'),
    'eye_align_y_dir': ('旧P0 Y反向（已停用）', '后爪放置相机XY目标由eye_place参数直接确定。'),
    'eye_place_extra_mm': ('旧补伸量（停用）', 'P4使用固定绝对放料伸出，旧相对补伸停用。'),
    'eye_place_kp_v': ('底盘前后P', '相机Y误差控制底盘前后，伸缩保持。'),
    'eye_place_kd_v': ('底盘前后D', '按新图计算相机Y误差变化率。'),
    'eye_place_accel_ext': ('底盘前后加速度 mm/s²', '默认500。'),
    'eye_place_ext_speed': ('底盘前后限速 mm/s', '旧字段名保留，调底盘前后，默认140。'),
    'eye_place_pick_yaw': ('后爪放置取料云台角', '后爪版实测-20.54°；码垛仍用前爪取料参数。'),
    'eye_place_pick_ext': ('后爪放置取料伸出', '后爪版实测119.87mm。'),
    'eye_place_pick_lift': ('后爪放置取料下降高度', '后爪版实测44.54mm。'),
    'eye_place_pick_open_deg': ('后爪放置取料张爪', '后爪准备角按现场值。'),
    'eye_place_pick_close_deg': ('后爪放置取料闭爪', '后爪版170°，按最新实测。'),
    'eye_place_release_deg': ('后爪放置松爪', '后爪放置/暂存松爪150°。'),
    'eye_place_pick_tray1': ('后爪放置取1槽料盘角', '后爪版0°。'),
    'eye_place_pick_tray2': ('后爪放置取2槽料盘角', '后爪版117°。'),
    'eye_place_pick_tray3': ('后爪放置取3槽料盘角', '后爪版236°。'),
    'eye_place_ext_share': ('旧伸缩份额（停用）', 'P3由底盘完成XY对齐。'),
    'eye_place_fixed_ext': ('P4放料固定伸出 mm', '站2和站4共用139.71。观察位对准后，先伸到此处再下降。'),
    'eye_place_min_ext': ('取料抬高后避碰伸出 mm', '带料先收到54再转正。此值不能大于观察伸出。'),
    'eye_place_retract_ext': ('后爪松爪后绝对收回伸出 mm', '当前54；松爪先抬升后缩到这个固定绝对伸出。'),
    'eye_place_pick_hold_ms': ('后爪取料闭爪后保持 ms', '闭爪到位后等待再上升；当前500ms，码垛不共用。'),
    'eye_place_observe_lift': ('放置 观察高度 mm', '升降0，保持到对环完成。'),
    'eye_place_contact_lift': ('放置 放料高度 mm', '默认167.04。'),
    'eye_place_observe_ext': ('放置 找环观察伸出 mm', 'P3观察伸出52.15，对准时固定。'),
    'eye_place_target_u': ('放置 目标 Y 向下 mm', '本次标定31。'),
    'eye_place_target_v': ('放置 目标 X 向右 mm', '本次标定15。'),
    'eye_stack_align_dead': ('码垛S0/后爪放置XY窗口 mm', '当前3mm；后爪放置的XY到位门直接沿用码垛当前值。'),
    'eye_stack_yaw_dead': ('放置/码垛路线航向到位容差 °', 'P3与S0均纠到本站路线角，默认0.5°容差。P4下降、松爪前复查。'),
    'eye_stack_min_frames': ('码垛S0/后爪放置确认新帧数', '当前2帧；后爪放置直接沿用码垛当前值。'),
    'eye_tray_pick_yaw': ('码垛前爪取料云台角', '后爪放置改用eye_place_pick_yaw；码垛仍用本前夹爪姿态。'),
    'eye_tray_pick_ext': ('码垛前爪取料伸出', '后爪放置改用eye_place_pick_ext；码垛仍用本前夹爪姿态。'),
    'eye_tray_pick_lift': ('码垛前爪取料下降高度', '后爪放置改用eye_place_pick_lift；码垛仍用本前夹爪姿态。'),
    'eye_tray_pick_open_deg': ('码垛前爪取料张爪角', '后爪放置改用eye_place_pick_open_deg；码垛仍用本前夹爪角。'),
    'eye_tray_pick_close_deg': ('码垛前爪取料闭合角', '后爪放置改用eye_place_pick_close_deg；码垛仍用本前夹爪角。'),
    'eye_release_deg': ('公共旧松爪角/码垛松爪角', '后爪放置改用eye_place_release_deg=150；码垛和其他旧动作仍用本值。'),
    'eye_place_ref_mask': ('旧P0三环参考位图（已停用）', '后爪流程不采三环参考，保留字段仅兼容旧面板。'),
    'eye_place_align_ring': ('旧P1当前回准环（已停用）', '后爪流程不再逐件空爪回准。'),
    'eye_second_align': ('旧二次回准（停用）', '后爪对准后先到固定放料伸出再下降。'),
    'eye_place_pose_mm': ('观察位伸出误差 mm', 'P3伸缩实测进入此范围才开始计图。默认0.5。'),
    'eye_stack_move_yaw_p': ('P3/S0平移纠航P', '放置与码垛均守本站路线航向。'),
    'eye_stack_move_yaw_d': ('P3/S0平移纠航D', '按全场定位航向变化率抑制摆动。'),
    'eye_stack_base_speed': ('P3/S0底盘合速度上限', '与码垛共用。当前300 mm/s。'),
    'eye_stack_base_gain': ('P3横移 / S0平移倍率', '同时乘横移P和D，默认0.6。'),
    'eye_place_safe_lift': ('放置 转云台前抬升高度 mm', '0为最高。'),
    'eye_temp_observe_lift': ('暂存 观察高度 mm', '升降0，保持到对环完成。'),
    'eye_temp_observe_ext': ('暂存 找环观察伸出 mm', 'P3观察伸出52.15，对准时固定。'),
    'eye_temp_target_v': ('暂存 目标 X 向右 mm', '本次标定15。'),
    'eye_temp_target_u': ('暂存 目标 Y 向下 mm', '本次标定31。'),
    'eye_temp_contact_lift': ('暂存 放料高度 mm', '默认167.04。'),
    'eye_temp_safe_lift': ('暂存 转云台前抬升高度 mm', '0为最高。'),
})

PD_GROUP[2] = ('P3 放置独立底盘PD与首件视觉纠航', [
    'eye_align_kp','eye_align_kd','eye_align_accel','eye_align_speed',
    'eye_align_min_speed','eye_align_d_filter_ms',
    'eye_place_kp_v','eye_place_kd_v','eye_place_ext_speed','eye_place_accel_ext',
    'eye_align_yaw_gain','eye_align_yaw_kd','eye_align_yaw_max','eye_align_yaw_dead',
    'eye_stack_yaw_p','eye_stack_yaw_d','eye_stack_yaw_max','eye_stack_yaw_dead',
    'eye_work_yaw','eye_place_yaw_mode','eye_place_yaw_error',
    'eye_align_dead','eye_stack_min_frames','eye_frame_ms'])

def rear_groups(station):
    area = 'eye_temp_' if station == 4 else 'eye_place_'
    title = '暂存' if station == 4 else '粗加工'
    return {
        2: [('P2 后爪取料', ['eye_place_pick_yaw','eye_place_pick_ext','eye_place_pick_lift',
            'eye_place_pick_open_deg','eye_place_pick_close_deg','eye_place_pick_hold_ms',
            'eye_pick_prepare_ms','eye_place_pick_tray1','eye_place_pick_tray2','eye_place_pick_tray3',
            'eye_place_retract_ext',area+'safe_lift'])],
        3: [(title+' P3 观察位与相机目标', [area+'target_v',area+'target_u',area+'observe_lift',area+'observe_ext',
             'eye_place_fixed_ext','eye_place_min_ext','eye_place_pose_mm','eye_place_lost_back_mm','eye_place_lost_back_speed','arm_work_yaw',
             area+'safe_lift','eye_ext_max']+TRAY_NEW[3:6]), PD_GROUP[2]],
        4: [(title+' P4 先伸出再下降', [area+'contact_lift','eye_place_fixed_ext',
             'eye_base_dead','eye_base_hold_speed','eye_work_yaw','eye_stack_yaw_dead','eye_place_release_deg','eye_place_release_ms',
             area+'safe_lift','eye_place_retract_ext','eye_place_pick_yaw'])]}

APPROACH[2] = [PD_GROUP[2], rear_groups(2)[3][0], rear_groups(4)[3][0]]
MECHANICS[2] = rear_groups(2)[2] + [rear_groups(st)[3][0] for st in (2,4)] + rear_groups(2)[4] + rear_groups(4)[4]

HELP['eye_place_lost_back_mm'] = ('P3丢图小退距离 mm', '连续丢图150ms后退一次，默认5；0关闭，看到目标即恢复对准。')
HELP['eye_place_lost_back_speed'] = ('P3丢图小退速度 mm/s', '默认10。到距离或超时就停，持续丢图不会反复退。')

HELP['eye_place_release_ms'] = ('放置松爪后等待 ms', '默认500，从150°松爪命令发出计时，同时检查软件角，到时后才抬升。')

HELP['eye_back_open_deg'] = ('抓回作业开爪角', '默认80°；B7/B1接近物块时张爪，软件角需到位。')
HELP['eye_back_open_ms'] = ('抓回开爪等待ms', '默认600ms，按抓回开爪角度到位后的等待。')

# 抓回中心确认独立于三件任务，视觉先发job0，中心43不计件。
CASE_HELP[4][7] = 'B7先对中物理2号环：type3、job0、label按任务码映射槽。先底盘左右粗对中，再用B1相同云台/伸缩PD逼近中间物块；两段都到位才发一次43，随后job1/2/3抓三件，每件各发43。'
_previous_case_groups_back_job0 = case_parameter_groups
def case_parameter_groups(kind, step, station=2):
    if kind == 4 and step == 7:
        return [('B7中心粗对中 + B1式精逼近',['eye_back_target_v','eye_back_target_u','eye_back_ring_ext_2','eye_back_approach_lift','eye_back_safe_lift','arm_work_yaw','eye_back_window_v','eye_back_window_u','eye_min_frames','eye_frame_ms','eye_grab_kp_v','eye_grab_kd_v','eye_grab_speed_v','eye_grab_accel_v','eye_back_kp_u','eye_back_kp_v','eye_back_kd_u','eye_back_kd_v','eye_back_max_step_deg','eye_back_max_step_mm','eye_back_yaw_speed','eye_back_ext_speed','eye_back_smooth_ms','eye_back_accel_yaw','eye_back_accel_ext','eye_back_assist_limit_mm'])]
    return _previous_case_groups_back_job0(kind,step,station)

HELP['eye_work_yaw'] = ('本站路线目标yaw（只读）', '自动到站用路线最终作业角；原地单测读点4/8粗加工、点5暂存、点9码垛。启动时锁定，改表后重启本站生效。')

# 当前放置：每站首件观察逼近校正航向，后两件只保持此定位角。
CASE_HELP[2][3] = 'P3观察位底盘对环：首件用视觉相对yaw归0并更新定位保持角；999无效时保持已记录角，无记录则用路线角。后两件忽略视觉yaw，只按记录角保持。XY仍需两张新图入窗。'
CASE_HELP[2][4] = 'P4边伸出边保持首件记录的定位航向；伸出到位且航向入窗才下降，机构到位并复查航向后松爪。此阶段不再用视觉更新角度。'
HELP.update({
 'eye_align_kp': ('放置横向P', 'P3相机X误差控制底盘横移，当前0.9；不再与码垛共用。'),
 'eye_align_kd': ('放置横向D', '当前0.04；新图误差变化率，经eye_align_d_filter_ms平滑。'),
 'eye_align_accel': ('放置横移加速度 mm/s²', '当前180；让旧80的反向斜坡更快跟上新目标。'),
 'eye_align_speed': ('放置平移合速度上限 mm/s', '当前80；不改变码垛限速。'),
 'eye_align_min_speed': ('放置窗外最低微移 mm/s', '当前3，代替共用码垛的12；进XY窗口立即停平移。'),
 'eye_align_d_filter_ms': ('放置横向D平滑 ms', '当前80，只滤误差变化率，位置误差不加平滑。'),
 'eye_align_dead': ('放置P3 XY半径窗口 mm', '当前3；两轴距离合成后判断，连续两张新图确认。'),
 'eye_align_yaw_dead': ('首件视觉yaw容差 °', '只在首件P3使用；后两件和P4用定位保持角容差。'),
 'eye_align_yaw_gain': ('首件视觉yaw P', '视觉正偏角按旧版负号转车，目标为相对0度；不与路线角争抢。'),
 'eye_align_yaw_kd': ('首件视觉yaw角速度阻尼D', '用定位新帧计算实际角速度，减少反摆。'),
 'eye_work_yaw': ('当前定位保持航向（只读）', '初值是路线yaw，首件观察逼近按视觉校正；后两件、伸出和下降沿用。不会改Action原始yaw或路线点表。'),
 'eye_place_yaw_mode': ('放置航向来源（只读）', '0路线兜底，1首件视觉，2视觉校正后的定位保持；999不是对正。'),
 'eye_place_yaw_error': ('当前采用的航向误差 °（只读）', '模式1为负的视觉相对角，模式0/2为保持目标减定位角。'),
 'eye_stack_yaw_dead': ('放置定位保持/码垛yaw容差 °', '放置首件视觉确认用eye_align_yaw_dead；伸出、下降和后两件用此值。'),
})
