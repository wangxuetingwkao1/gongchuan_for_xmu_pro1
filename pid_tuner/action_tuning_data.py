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
    'eye_cmd': ('动作命令', '1启动本站三件，2停止，3复位。'),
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
    'eye_grab_target_u': ('观察目标 y/向右', '相机 y 正方向是向右；这个值不是像素 u。'),
    'eye_grab_target_v': ('观察目标 x/向下', '相机 x 正方向是向下；这个值不是像素 v。'),
    'eye_grab_contact_u': ('抓取目标 y/向右', '抓取高度目标 y；动态跟随时用。'),
    'eye_grab_contact_v': ('抓取目标 x/向下', '抓取高度目标 x；动态跟随时用。'),
    'eye_grab_window_u': ('y 到位窗口', '相机 y/向右方向的允许误差，mm。'),
    'eye_grab_window_v': ('x 到位窗口', '相机 x/向下方向的允许误差，mm。'),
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

GRAB_POSE = ['eye_grab_observe_lift', 'eye_grab_approach_lift', 'eye_grab_contact_lift',
             'eye_grab_safe_lift', 'eye_grab_observe_ext']
GRAB_TRACK = ['eye_grab_window_u', 'eye_grab_window_v', 'eye_grab_gain_u', 'eye_grab_gain_v',
              'eye_grab_max_step_mm', 'eye_grab_max_step_deg']
GRAB_FIXED = ['eye_grab_fixed_mode', 'eye_grab_extend_mm']
GRAB_LIMIT = ['eye_grab_lateral_max', 'eye_grab_back_max',
              'eye_circle_stop_v', 'eye_circle_stop_u', 'eye_circle_dead', 'eye_circle_gain',
              'eye_front_x', 'eye_front_y', 'eye_front_yaw', 'eye_front_valid']
GRAB_CALIB = ['eye_grab_observe_lift', 'eye_grab_approach_lift', 'eye_grab_contact_lift',
              'eye_grab_safe_lift', 'eye_grab_observe_ext', 'eye_grab_target_u', 'eye_grab_target_v',
              'eye_grab_contact_u', 'eye_grab_contact_v', 'eye_grab_window_u', 'eye_grab_window_v',
              'eye_grab_gain_u', 'eye_grab_gain_v', 'eye_grab_max_step_mm',
              'eye_ext_min', 'eye_ext_max', 'eye_ext_margin',
              'eye_front_x', 'eye_front_y', 'eye_front_yaw',
              'eye_grab_fixed_mode', 'eye_grab_extend_mm']



PLACE_POSE = ['eye_place_observe_lift', 'eye_place_approach_lift', 'eye_place_contact_lift',
              'eye_place_safe_lift', 'eye_place_observe_ext']
PLACE_TRACK = ['eye_place_window_u', 'eye_place_window_v', 'eye_place_gain_u', 'eye_place_gain_v',
               'eye_place_max_step_mm', 'eye_place_max_step_deg']
PLACE_TARGET = ['eye_place_target_u', 'eye_place_target_v', 'eye_place_contact_u', 'eye_place_contact_v']
PLACE_RING = ['eye_place_ring_yaw_1', 'eye_place_ring_ext_1', 'eye_place_ring_yaw_2',
              'eye_place_ring_ext_2', 'eye_place_ring_yaw_3', 'eye_place_ring_ext_3']

TEMP_POSE = ['eye_temp_observe_lift', 'eye_temp_approach_lift', 'eye_temp_contact_lift',
             'eye_temp_safe_lift', 'eye_temp_observe_ext']
TEMP_TRACK = ['eye_temp_window_u', 'eye_temp_window_v', 'eye_temp_gain_u', 'eye_temp_gain_v',
              'eye_temp_max_step_mm', 'eye_temp_max_step_deg']
TEMP_TARGET = ['eye_temp_target_u', 'eye_temp_target_v', 'eye_temp_contact_u', 'eye_temp_contact_v']
TEMP_RING = ['eye_temp_ring_yaw_1', 'eye_temp_ring_ext_1', 'eye_temp_ring_yaw_2',
             'eye_temp_ring_ext_2', 'eye_temp_ring_yaw_3', 'eye_temp_ring_ext_3']

BACK_POSE = ['eye_back_observe_lift', 'eye_back_approach_lift', 'eye_back_contact_lift',
             'eye_back_safe_lift', 'eye_back_observe_ext']
BACK_TRACK = ['eye_back_window_u', 'eye_back_window_v', 'eye_back_gain_u', 'eye_back_gain_v',
              'eye_back_max_step_mm', 'eye_back_max_step_deg']
BACK_TARGET = ['eye_back_target_u', 'eye_back_target_v', 'eye_back_contact_u', 'eye_back_contact_v']
BACK_RING = ['eye_back_ring_yaw_1', 'eye_back_ring_ext_1', 'eye_back_ring_yaw_2',
             'eye_back_ring_ext_2', 'eye_back_ring_yaw_3', 'eye_back_ring_ext_3']

STACK_POSE = ['eye_stack_observe_lift', 'eye_stack_approach_lift', 'eye_stack_contact_lift',
              'eye_stack_safe_lift', 'eye_stack_observe_ext']
STACK_TRACK = ['eye_stack_window_u', 'eye_stack_window_v', 'eye_stack_gain_u', 'eye_stack_gain_v',
               'eye_stack_max_step_mm', 'eye_stack_max_step_deg']
STACK_TARGET = ['eye_stack_target_u', 'eye_stack_target_v', 'eye_stack_contact_u', 'eye_stack_contact_v']
STACK_RING = ['eye_stack_ring_yaw_1', 'eye_stack_ring_ext_1', 'eye_stack_ring_yaw_2',
              'eye_stack_ring_ext_2', 'eye_stack_ring_yaw_3', 'eye_stack_ring_ext_3']
STACK_TAUGHT = ['eye_taught_1_yaw', 'eye_taught_1_ext', 'eye_taught_1_lift',
                'eye_taught_2_yaw', 'eye_taught_2_ext', 'eye_taught_2_lift',
                'eye_taught_3_yaw', 'eye_taught_3_ext', 'eye_taught_3_lift']

ALIGN = ['eye_align_x', 'eye_align_y', 'eye_align_dead', 'eye_align_yaw_dead',
         'eye_align_gain', 'eye_align_yaw_gain', 'eye_base_hold_speed']
COLORS = ['eye_colors_1_1', 'eye_rings_1_1', 'eye_colors_1_2', 'eye_rings_1_2',
          'eye_colors_1_3', 'eye_rings_1_3', 'eye_colors_2_1', 'eye_rings_2_1',
          'eye_colors_2_2', 'eye_rings_2_2', 'eye_colors_2_3', 'eye_rings_2_3']

MECHANICS = {
    1: [('夹爪角 / 计时', CLAW),
        ('标定：观察/跟随/抓取/前限', GRAB_CALIB),
        ('抓取高度 / 观察位 G0~G6', GRAB_POSE),
        ('跟随窗口 / 增益 G1~G5', GRAB_TRACK),
        ('抓取高度固定伸出 G2（0动态 / 1固定）', GRAB_FIXED),
        ('圆心前限 / 前后限位', GRAB_LIMIT),
        ('料盘槽位（四动作共用）', TRAY),
        ('料盘姿态（示教点）', TRAY_POSE)],
    2: [('夹爪角 / 计时', CLAW),
        ('放置位姿 P0~P4', PLACE_POSE),
        ('P0/P1：把2号地面环对到相机这个XY（两次共用）', ALIGN),
        ('P3：放到地面1/2/3号环的不同姿态', PLACE_RING),
        ('平放(站4) 位姿', TEMP_POSE),
        ('暂存平放：地面1/2/3号环的不同姿态', TEMP_RING),
        ('料盘槽位（四动作共用）', TRAY),
        ('料盘姿态（示教点）', TRAY_POSE)],
    3: [('夹爪角 / 计时', CLAW),
        ('码垛示教位姿 S0~S5', STACK_POSE),
        ('视觉窗口 / 增益', STACK_TRACK),
        ('目标 / 接触像点', STACK_TARGET),
        ('背板环（环1~3）', STACK_RING),
        ('示教结果（只读）', STACK_TAUGHT),
        ('料盘槽位（四动作共用）', TRAY),
        ('料盘姿态（示教点）', TRAY_POSE)],
    4: [('夹爪角 / 计时', CLAW),
        ('抓回高度 B0~B6', [n for n in BACK_POSE if 'observe' not in n]),
        ('视觉窗口 / 增益', BACK_TRACK),
        ('目标 / 接触像点', BACK_TARGET),
        ('B0：去看地面各环物块时先伸出多少', [n for n in BACK_RING if 'ring_ext' in n]),
        ('料盘槽位（四动作共用）', TRAY),
        ('料盘姿态（示教点）', TRAY_POSE)],
}

APPROACH = {
    1: [('抓取跟随范围 / 限速', ['eye_ext_min', 'eye_ext_max', 'eye_ext_margin',
                                 'eye_grab_lateral_max', 'eye_grab_back_max', 'eye_grab_forward_max',
                                 'eye_base_feed_speed', 'eye_base_hold_speed']),
        ('抓取目标 / 接触像点', ['eye_grab_target_u', 'eye_grab_target_v',
                                 'eye_grab_contact_u', 'eye_grab_contact_v'])],
    2: [('P0/P1：2号环在相机里的目标XY与底盘修正', ALIGN)],
    3: [('码垛底盘对齐', ALIGN),
        ('码垛目标 / 接触像点', STACK_TARGET)],
    4: [('B1/B2：下降中跟物块的相机XY', BACK_TARGET)],
}

COMMON = [
    ('入口 / 启动确认（填好板端才允许启动）',
     ['eye_setup_ready', 'eye_task_valid', 'eye_min_frames', 'eye_auto_back', 'eye_second_align']),
    ('颜色 / 环（扫码自动填，也可手填）', COLORS),
    ('全场定位 XY 标定',
     ['field_reverse_x', 'field_reverse_y', 'field_axes_confirmed', 'field_rot_deg',
      'zone2_x', 'zone2_y', 'zone2_yaw', 'loc_request', 'loc_zero_cmd']),
    ('定位实时（只读）', ['loc_x', 'loc_y', 'loc_yaw', 'loc_valid', 'loc_zeroed', 'loc_age_ms']),
    ('底盘对齐 / 限速 / 伸缩范围（共用）',
     ['eye_align_x', 'eye_align_y', 'eye_align_dead', 'eye_align_yaw_dead',
      'eye_align_gain', 'eye_align_yaw_gain', 'eye_base_dead',
      'eye_base_feed_speed', 'eye_base_hold_speed',
      'eye_ext_min', 'eye_ext_max', 'eye_ext_margin']),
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
            2: ('eye_align_y', 'eye_align_x'),
           3: ('eye_stack_target_u', 'eye_stack_target_v'),
           4: ('eye_back_target_u', 'eye_back_target_v')}

# 记录一段点动后，用哪个差值填回哪个状态机参数；不会自动写到板子。
MEASURE_FIELDS = {
    1: [('eye_grab_extend_mm', 'ext', 'absolute'), ('eye_grab_observe_ext', 'ext', 'absolute'),
        ('eye_grab_observe_lift', 'lift', 'absolute'), ('eye_grab_approach_lift', 'lift', 'absolute'),
        ('eye_grab_contact_lift', 'lift', 'absolute'), ('eye_grab_safe_lift', 'lift', 'absolute')],
    2: [('eye_place_observe_ext', 'ext', 'absolute'), ('eye_place_observe_lift', 'lift', 'absolute'),
        ('eye_place_approach_lift', 'lift', 'absolute'), ('eye_place_contact_lift', 'lift', 'absolute'),
        ('eye_place_safe_lift', 'lift', 'absolute')],
    3: [('eye_stack_observe_ext', 'ext', 'absolute'), ('eye_stack_observe_lift', 'lift', 'absolute'),
        ('eye_stack_approach_lift', 'lift', 'absolute'), ('eye_stack_contact_lift', 'lift', 'absolute'),
        ('eye_stack_safe_lift', 'lift', 'absolute')],
    4: [('eye_back_observe_ext', 'ext', 'absolute'), ('eye_back_observe_lift', 'lift', 'absolute'),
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
        'target_u': ('开始对准：相机目标Y（向右）', '保留旧变量名u，实际是Y毫米。把目标放在你希望夹爪对准的位置，读取35的Y填这里；控制目标减当前观测。'),
        'target_v': ('开始对准：相机目标X（向下）', '保留旧变量名v，实际是X毫米。读取35的X填这里；原料区X误差修伸缩，Y误差修底盘横向。'),
        'contact_u': ('抓/示教高度：相机目标Y（向右）', '到实际抓取/示教高度时，物块应在相机里的Y坐标，mm。下降中从开始目标线性过渡到此值。'),
        'contact_v': ('抓/示教高度：相机目标X（向下）', '到实际抓取/示教高度时，物块应在相机里的X坐标，mm；不是像素。'),
        'window_u': ('Y左右允许差多少', '当前目标Y与视觉Y的允许误差，mm；太小会一直等，太大会偏着抓。必须连续新帧满足。'),
        'window_v': ('X前后允许差多少', '当前目标X与视觉X的允许误差，mm；下降到抓取高度后仍要满足，不能只用高处对准结果。'),
        'gain_u': ('Y误差修正力度', '抓取：底盘横向mm/mm；抓回/示教：云台输出轴deg/mm。先确认方向再提高，负号用于改变修正方向。'),
        'gain_v': ('X误差修伸缩的力度', '每新视觉帧用X误差乘此增益修伸缩，mm/mm。先小范围测试方向；它不是电机速度环PID。'),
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
    'eye_align_x': ('2号参考目标：相机X向下', 'P0/P1共用；空爪把2号环放在希望的画面位置，读取35的X毫米填这里。S0也用它对中间底块。'),
    'eye_align_y': ('2号参考目标：相机Y向右', '与上项是一组相机坐标，不是全场定位XY；P0/P1用同一组，不区分粗精两套。'),
    'eye_align_dead': ('参考目标离这个XY多近算到位', '相机平面距离容差mm；P0/P1/S0连续新帧满足才通过。'),
    'eye_align_yaw_dead': ('参考目标相对yaw允许差几度', '视觉相对偏角容差，度；不是全场绝对航向180/90。没有yaw测量而填0时，不能证明测准了航向。'),
    'eye_align_gain': ('空爪对参考目标时底盘修正力度', 'P0/P1/S0相机位置误差乘这个值控制底盘，受eye_base_hold_speed限速。不是机构PID。'),
    'eye_align_yaw_gain': ('空爪对参考目标时底盘转向力度', 'P0/P1/S0根据视觉相对yaw修底盘角速度。先核对正负方向再加大。'),
    'eye_base_dead': ('底盘回到记录位置允许差几mm', '放置后两件、抓回保持底盘基准用；XY小于此值且yaw差小于0.5°才允许继续。'),
    'eye_base_hold_speed': ('站内底盘微调最大速度', 'mm/s。对环、对中间底块、回记录位置共用；不是全场跑点速度。'),
    'eye_circle_stop_v': ('圆心目标X：相机向下', 'G1底盘同时按圆心X/Y逼近；当前默认120mm。对准后记录实际全场位姿为最前限位。'),
    'eye_circle_stop_u': ('圆心目标Y：相机向右', 'G1横向对准目标，默认0mm；与目标X一起参与底盘闭环。'),
    'eye_circle_dead': ('圆心XY到位允许误差', '圆心当前XY到目标XY的距离，默认3mm；连续eye_min_frames个新圆心帧达标才记录前限。'),
    'eye_circle_gain': ('圆心XY逼近力度', '相机毫米误差经当前相机到车体变换后乘此增益，速度受eye_base_hold_speed控制。'),
    'eye_circle_margin': ('旧推算余量（不再使用）', 'G1已改成真正按圆心XY到位后记录实际前限，不再用距离推算余量。'),
    'eye_front_x': ('实际前限：全场X（只读）', 'G1圆心XY真实对准后记录的定位X；后续沿记录航向判断是否越过前限。'),
    'eye_front_y': ('实际前限：全场Y（只读）', 'G1圆心XY真实对准后记录的定位Y；前限是对应航向的边界，不是固定限制地图Y。'),
    'eye_front_yaw': ('建立前限时底盘航向（只读）', '用于把相对前后位移换到同一张场地地图；不改变全场定位原始角度。'),
    'eye_obs_u': ('已采用的相机X向下', 'mm，旧成员名u；只有站号、件号、type、label符合当前任务才更新。'),
    'eye_obs_v': ('已采用的相机Y向右', 'mm，旧成员名v；没启动时看eye_wire_x/y或视觉HEX页。'),
    'eye_disk_count': ('圆心原始接收计数', '未启动也记录有效0x35 type6；0表示尚未收到圆心帧。'),
    'eye_disk_u': ('圆心X：相机向下', '当前圆心X，mm；直接来自0x35 type6的X字段。'),
    'eye_disk_v': ('圆心Y：相机向右', '当前圆心Y，mm；直接来自0x35 type6的Y字段。'),
    'arm_work_yaw': ('云台正对作业区的绝对角', '相对人工摆好的上电0位，当前默认-155°；有效反馈建立0位后自动转到此角。原料固定此角；抓回从此角开始视觉微调。'),
    'eye_tray_yaw': ('固定车盘口：云台绝对角', '相对上电0位，当前实测-30°；车盘转槽，夹爪每次去同一个口。'),
    'eye_tray_ext': ('固定车盘口：伸缩位置', '相对上电收回零位mm，当前实测26；不是地面环的伸出。'),
    'eye_tray_lift': ('固定车盘口：升降位置', '相对上电最高位mm，当前实测32；到此位置才抓/放车盘物料。'),
    'eye_open_deg': ('作业准备张开角（直接输出）', '当前100°。机构到观察/作业准备位置后张开，不再计算180减角度。'),
    'eye_tray_open_deg': ('空爪回车盘角（直接输出）', '放置/码垛：开始空爪回车盘时改为30°，转云台期间保持；到实际取料位置才闭爪175°。'),
    'eye_close_deg': ('取物闭爪角（直接输出）', '当前175°。四个状态机实际到抓取位置才闭爪，不再反向换算。'),
    'eye_release_deg': ('作业放料张开角（直接输出）', '当前100°。到实际放料姿态后才张开；随后空爪回车盘使用单独的30°。'),
    'eye_claw_close_ms': ('闭爪后等多久再抬起', '当前150ms，从闭爪命令发出计时；夹爪无物理反馈，软件角到位不代表已经夹牢。'),
    'eye_claw_open_ms': ('张爪后等多久再撤机构', '当前250ms，从张爪命令发出计时，并检查软件角；云台RM2006走真实角度反馈。'),
    'eye_tray_ms': ('旧料盘延时（停用）', '只读兼容项；料盘提前转，不再计时等待。仍检查软件角到位。'),
    'eye_rx_reason': ('35为什么没有被本动作采用', '0采用；1未启动仅记录；2字段错；3缺任务；4件号不符；5站号不符；6类型不符；7槽/环不符；8重复旧帧；9任务映射失败。'),
    'eye_timeout_ms': ('一个Case最多等多久', '默认12000ms，是单个Case的超时，不是整趟比赛时间。抓回找不到料也停在原job报错，不假报成功。'),
    'eye_lost_ms': ('抓取丢目标多久回最高处', '默认500ms；丢帧先停底盘和下探，持续丢失再进G9回最高。不是允许一直追旧坐标500ms。'),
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
    'eye_ext_max': ('伸缩最外面的允许位置', '相对上电零位mm，当前188；实际标定机械可用行程，不要把转子角度填成毫米。'),
    'eye_ext_margin': ('伸缩最长/最短判断留多少余量', 'mm，当前15；闭爪还要求伸缩小于max-margin，避免刚好够到却马上超出行程。'),
    'arm_yaw_ratio': ('云台转子角换成输出角的减速比', '当前36×69÷41≈60.585；已按新齿轮比标定，不因抓取/放置切换而重置。'),
    'arm_yaw_dir': ('云台输出角的正负方向', '只用+1或-1，不填0；修改前先停动作并核对正反转。'),
    'field_rot_deg': ('定位原始XY转到场地图的旋转角', '当前45°沿用实测安装；此轮不更改。相机XY、底盘XY、全场XY不是同一组坐标。'),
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
        0: 'G0 到观察高度和固定观察伸出，机构到位才准备张爪。调observe_lift、observe_ext、eye_open_deg。',
        1: 'G1 先按圆心目标X/Y双轴逼近；连续新帧到位后记录实际前限，再等本件物块新帧。调圆心X/Y、dead、gain和eye_min_frames。',
        2: 'G2 直接下降到抓取高度，边下边跟：X修伸缩、Y修底盘。实际高度和新帧窗口都到位才闭爪；双限位才进G3。',
        3: 'G3 双限位后抬到跟随高度；重新进入可伸缩范围并对准，回G2下降抓取。调approach_lift。',
        4: 'G4 兼容入口，直接回G2，不执行单独夹爪动作。',
        5: 'G5 已闭爪，动态抓取在闭爪等待期间继续跟。调eye_close_deg、eye_claw_close_ms；默认150ms。',
        6: 'G6 抓好先抬最高。调safe_lift，一般0mm；此步不放爪。',
        7: 'G7 底盘回记录位置后，收伸缩0→转固定车盘口→伸出→下降→放爪等待→抬高。调eye_tray_*、eye_release_deg、等待时间。',
        8: 'G8 本件成功，发43，按任务码换下一槽/颜色；三件完成停止。',
        9: 'G9 丢目标停止下探，抬最高再回观察位，不按陈旧坐标追物块。调eye_lost_ms。'},
    2: {
        0: 'P0 空爪在观察高度对2号环；目标用eye_align_x/y，不用eye_place_target_u/v。',
        1: 'P1 保持云台和伸缩，只下降到approach_lift，再按同一组eye_align_x/y对准；记住此时全场XY/yaw。',
        2: 'P2 先回记录XY/yaw，再取车盘物料：1槽下降到取料高度后30→0；2槽下降前147→117；3槽保持268。空爪回盘30°；机构和料盘软件角到位后闭爪175°，不加料盘延时。',
        3: 'P3 按任务地面环选ring_yaw/ext，到contact_lift才放料；底盘未回记录位就不推进。ring_yaw是相对作业角偏移。',
        4: 'P4 完成本件发43；下一件直接回P2，仍检查底盘位置。粗加工三件结束可自动抓回。'},
    4: {
        0: 'B0 每件先作业角、伸缩0、最高位，再伸到本环ring_ext和approach_lift；粗起点云台固定arm_work_yaw。',
        1: 'B1 边下降到contact_lift边用新35修云台和伸缩；丢目标就保持机构。调target/contact的XY、gain、max_step。',
        2: 'B2 在实际抓取高度继续对准，连续新帧进XY窗口且三轴稳定才记录真实抓取姿态。',
        3: 'B3 闭爪前再复核当前可见及XY窗口，失准回B1；不拿高处图像直接下抓。',
        4: 'B4 实际姿态到位才闭爪，等待eye_claw_close_ms后抬最高；闭爪后不强求仍能看见物块。',
        5: 'B5 收回0→转固定车盘口→伸出下降→放爪等待→抬高。调eye_tray_*、eye_release_deg。',
        6: 'B6 成功发43，下一件重回作业初始姿态；缺件超时停在原job报错，不单边跳件。'},
    3: {
        0: 'S0 空爪先对2号底块；颜色查首批任务码，线上label发当前批对应取料槽。调observe_lift/ext、eye_align_x/y。',
        1: 'S1 依次示教地面1/2/3：开始位→边下降边视觉修正→实际到contact_lift、窗口稳定后记录三轴反馈。此步不发43。',
        2: 'S2 三点示教完成后取车盘物料；同放置P2：1槽下降后30→0，2槽下降前147→117，3槽保持268；空爪回盘30°；机构和料盘软件角到位后闭爪175°，无料盘计时延时。',
        3: 'S3 回放对应环eye_taught的真实云台/伸缩/升降姿态，到位才放爪，等待后抬最高。',
        4: 'S4 本次回放已经完成，转入完成步骤，不额外开合夹爪。',
        5: 'S5 成功发43换下一环；三件完成停止。底盘偏移超过eye_teach_drift要重示教。'}
}


def case_parameter_groups(kind, step, station=2):
    """只列所选Case及其公共取放会用到的项；全参数页独立保留。"""
    family = {1: 'grab', 2: 'temp' if station == 4 else 'place', 3: 'stack', 4: 'back'}[kind]
    def fields(*names):
        return ['eye_%s_%s' % (family, name) for name in names]
    heights = fields('safe_lift')
    tracking = fields('target_v', 'target_u', 'contact_v', 'contact_u',
                      'window_v', 'window_u', 'gain_v', 'gain_u', 'max_step_mm')
    if kind in (3, 4):
        tracking += fields('max_step_deg')
    limits = ['eye_ext_min', 'eye_ext_max', 'eye_ext_margin']
    frames = ['eye_min_frames', 'eye_frame_ms', 'eye_timeout_ms']
    base = ['eye_base_dead', 'eye_base_hold_speed']
    ring_pose = fields(*['ring_%s_%d' % (axis, ring) for ring in (1, 2, 3) for axis in ('yaw', 'ext')])
    pick_tray = [('固定车盘口：先到这个实际位置，再闭爪', TRAY_POSE + heights),
                 ('空爪回盘30、实际到位闭爪175', ['eye_tray_open_deg', 'eye_close_deg', 'eye_claw_close_ms']),
                 ('取料修正：1槽下降后转、2槽下降前转、3槽不转', ['eye_tray_pick1_deg', 'eye_tray_pick2_deg']),
                 ('车盘槽角（进入本件时已提前转盘）', TRAY)]
    release_tray = [('固定车盘口：收回0、转过去、伸出下降', TRAY_POSE + heights),
                    ('回盘放料：到位才张爪，再等够时间', ['eye_release_deg', 'eye_claw_open_ms']),
                    ('车盘槽角（进入本件时已提前转盘）', TRAY)]
    if kind == 1:
        groups = {
            0: [('G0：把相机放到观察位置', fields('observe_lift', 'observe_ext', 'safe_lift') + ['arm_work_yaw']),
                ('机构到位后，准备张爪', ['eye_open_deg', 'eye_claw_open_ms'])],
            1: [('G1：圆心目标XY与逼近', ['eye_circle_stop_v', 'eye_circle_stop_u', 'eye_circle_dead', 'eye_circle_gain', 'eye_base_hold_speed']),
                ('当前圆心XY（只读，mm）', ['eye_disk_u', 'eye_disk_v']),
                ('圆心到位后记录的实际前限（只读）', ['eye_front_x', 'eye_front_y', 'eye_front_yaw', 'eye_front_valid']),
                ('等本件连续新图像', frames)],
            2: [('G2：实际抓取高度与模式', fields('contact_lift') + ['eye_grab_fixed_mode', 'eye_grab_extend_mm']),
                ('下降中对准：X修伸缩，Y修底盘', tracking),
                ('伸缩行程与底盘跟随范围', limits + ['eye_grab_lateral_max', 'eye_grab_back_max', 'eye_base_feed_speed']),
                ('对准后本步下发闭爪角', ['eye_close_deg']), ('新帧确认与丢失处理', frames + ['eye_lost_ms'])],
            3: [('G3：双限位后抬高到哪里跟随', fields('approach_lift')),
                ('跟到目标且恢复可伸缩范围，才回G2', tracking + limits),
                ('底盘跟随范围与速度', ['eye_grab_lateral_max', 'eye_grab_back_max', 'eye_base_feed_speed']),
                ('新帧与丢失处理', frames + ['eye_lost_ms'])],
            4: [],
            5: [('G5：已闭爪，等多久再抬起', ['eye_claw_close_ms', 'eye_close_deg']),
                ('闭爪等待期间仍按新帧跟随', tracking + limits + ['eye_frame_ms'])],
            6: [('G6：拿到料，先抬到最高处', heights)],
            7: [('G7：底盘先回记录位置', base)] + release_tray,
            8: [('G8：本件完成，进下一件时预转槽位', TRAY)],
            9: [('G9：丢目标后抬最高重新观察', heights + ['eye_lost_ms'])],
        }.get(step, [])
    elif kind == 2:
        groups = {
            0: [('P0：先看2号环的机构位置', fields('observe_lift', 'observe_ext', 'safe_lift') + ['arm_work_yaw']),
                ('空爪准备角', ['eye_open_deg', 'eye_claw_open_ms']),
                ('2号环在相机里的目标XY（两次共用）', ALIGN),
                ('是否再下降对准一次', ['eye_second_align'] + frames)],
            1: [('P1：保持伸缩，只下降再看2号环', fields('approach_lift', 'observe_ext')),
                ('同一组2号环相机XY', ALIGN), ('连续新帧确认', frames)],
            2: [('P2：先等底盘回到记录XY/yaw', base)] + pick_tray +
                [('取完料后下发的地面放置目标（下一步用）', ring_pose + fields('contact_lift') + ['arm_work_yaw'])],
            3: [('P3：目标在P2结束时下发，改完需下一次取放验证', ring_pose + fields('contact_lift', 'safe_lift') + ['arm_work_yaw']),
                ('到实际放料姿态才张爪', ['eye_release_deg', 'eye_claw_open_ms']), ('底盘基准容差与回位速度', base)],
            4: [('P4：换下一件或三件结束后抓回', ['eye_auto_back'] + TRAY)],
        }.get(step, [])
    elif kind == 4:
        groups = {
            0: [('B0：先作业角、收回0、最高位', ['arm_work_yaw'] + heights),
                ('去看各环物块的伸出和开始高度', fields('ring_ext_1', 'ring_ext_2', 'ring_ext_3', 'approach_lift')),
                ('实际准备位置到位后张爪', ['eye_open_deg', 'eye_claw_open_ms'])],
            1: [('B1：下降到真正闭爪的高度', fields('contact_lift')),
                ('下降中：X修伸缩，Y修云台', tracking + limits), ('新帧、到位确认和超时', frames)],
            2: [('B2：在实际抓取高度继续修正和确认', fields('contact_lift') + tracking + limits),
                ('连续几张新图算对准', frames)],
            3: [('B3：闭爪前再查当前XY窗口', fields('contact_lift') + tracking[:6] + ['eye_frame_ms']),
                ('当前机构实际位置（只读）', ['arm_yaw_now', 'arm_ext_now', 'arm_lift_now'])],
            4: [('B4：实际到位才闭爪，等够再抬高', ['eye_close_deg', 'eye_claw_close_ms'] + heights),
                ('闭爪前复核的相机窗口', tracking[:6] + ['eye_frame_ms'])],
            5: release_tray,
            6: [('B6：本件完成，下一槽先转过去', TRAY)],
        }.get(step, [])
    else:
        groups = {
            0: [('S0：先在这里看2号底块', fields('observe_lift', 'observe_ext', 'safe_lift') + ['arm_work_yaw']),
                ('空爪准备角', ['eye_open_deg', 'eye_claw_open_ms']),
                ('把中间底块对到相机这个XY', ALIGN), ('确认新图像', frames)],
            1: [('S1：各环示教起点，先伸出/转到大概位置', ring_pose + fields('approach_lift', 'safe_lift') + ['arm_work_yaw']),
                ('边下降边对准，到这个实际高度记录', fields('contact_lift') + tracking + limits),
                ('连续新帧与超时', frames), ('三环实际示教结果（只读）', STACK_TAUGHT)],
            2: pick_tray + [('回放前检查底盘有没有偏', ['eye_teach_drift'] + base),
                           ('取完后要回放的示教结果（只读）', STACK_TAUGHT)],
            3: [('S3：回放实际三轴姿态（只读）', STACK_TAUGHT),
                ('实际到位后才放爪并抬最高', ['eye_release_deg', 'eye_claw_open_ms'] + heights),
                ('底盘偏移多少需要重新示教', ['eye_teach_drift'] + base)],
            4: [],
            5: [('S5：下一件预转哪个车盘槽', TRAY)],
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
