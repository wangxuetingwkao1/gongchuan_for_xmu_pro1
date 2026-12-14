#include "eye_station.h"

/* 0等待人工完成实际姿态/方向校准；面板写1允许作业。不会随上电自动开机作业。 */
volatile uint8_t eye_setup_ready;
volatile uint8_t eye_cmd, eye_station = 1, eye_active, eye_step, eye_substep;
volatile uint8_t eye_paused;
volatile uint8_t eye_batch = 1, eye_item, eye_done, eye_missing, eye_error, eye_wait;
volatile uint8_t eye_auto_back = 1, eye_teach_mask, eye_job;
volatile uint8_t eye_home_done; /* 本次站已回到初始姿态：云台作业角、伸缩0 */
volatile uint32_t eye_qr_count, eye_qr_bad;
volatile uint8_t eye_qr_result; /* 1任务已写入，2格式错误，3作业中不换任务，4重复任务 */
volatile uint8_t eye_task_valid, eye_slot, eye_label, eye_ring, eye_stable;
volatile uint8_t eye_colors[2][3] = {{1, 2, 3}, {1, 2, 3}};
volatile uint8_t eye_rings[2][3] = {{1, 2, 3}, {1, 2, 3}};
volatile uint8_t eye_min_frames = 3, eye_second_align = 0;
volatile uint8_t eye_grab_fixed_mode; /* 旧模式编号保留，G1~G3始终跟随。 */
volatile float eye_grab_extend_mm = 100; /* 固定伸出的绝对伸出量，mm */
volatile uint32_t eye_state_ms, eye_complete_count;
volatile float eye_du, eye_dv;

/* 夹爪/PWM计时。时间从命令发出算，另检查软件角；物理行程现场量。 */
volatile float eye_open_deg = 140; /* 直接舵机角：作业姿态张开140度；空爪准备不计软延时。 */
volatile float eye_close_deg = 10.0f; /* 机构实际到位才闭爪。 */
volatile float eye_release_deg = 165; /* 反夹放置、码垛松爪 */
volatile float eye_tray_open_deg = 160; /* 车盘张开160度：存料放开、空爪取料准备共用。 */
volatile float eye_claw_close_ms = 500;
volatile float eye_claw_open_ms = 250;
volatile float eye_tray_ms = 0; /* 旧面板兼容；不再参与状态机料盘等待。 */
volatile float eye_tray_pick1_deg = 0;   /* 1槽：下降到车盘取料高度后转到此角，再闭爪。 */
volatile float eye_tray_pick2_deg = 117; /* 2槽：提前转到此角，软件角到位再下降取料；3槽保持268度。 */

/* 原料丢帧保持当前位置，不预测，不自动抬升。 */
volatile float eye_timeout_ms = 12000;
volatile float eye_lost_ms = 500;
volatile float eye_frame_ms = 150;

/* 原料区行程从进站位置量。前后都量好并打开开关，下一次启动才允许纵向补偿。 */
volatile uint8_t eye_grab_feed_enable = 1U;
volatile float eye_grab_ext_share = 0.80f; /* 正常伸缩承担比例，端点由底盘补余量。 */
volatile float eye_grab_rel_speed = 25.0f; /* 画面相对速度上限 mm/s */
volatile float eye_grab_drop_window = 10.0f; /* 下探偏离此窗口就暂停升降，仍纠偏。 */
volatile float eye_grab_lateral_max = 120.25f; /* 中心左右各120.25mm，总宽240.5mm。 */
volatile float eye_grab_back_max = 87.9f;
volatile float eye_grab_forward_max = 30.0f;
/* 只判相对稳定，允许物块随盘移动。 */
volatile float eye_grab_still_mm = 3.0f;
volatile float eye_grab_still_frames = 3;
/* 旧远位参数仅保留调试编号，G1~G3统一用抓取XY。 */
volatile uint8_t eye_grab_far_enable = 0;
volatile float eye_grab_far_x = 0;
volatile float eye_grab_far_y = 0;
volatile float eye_grab_ext_ratio = 1.0f; /* 相机Y每差1mm，伸缩实际要补多少mm。 */
/* 视觉外环起调参数：P/D输出速度；I固定为0。 */
volatile float eye_grab_kp_u = 3.0f;
volatile float eye_grab_kp_v = 3.0f;
volatile float eye_grab_kd_u = 0.15f;
volatile float eye_grab_kd_v = 0.15f;
volatile float eye_grab_speed_u = 70.0f;
volatile float eye_grab_speed_v = 40.0f;
volatile float eye_grab_accel_u = 180.0f;
volatile float eye_grab_accel_v = 180.0f;
/* 圆心标定完成时的前限全场坐标；沿建立基准时的车体前进方向限制，面板只读。 */
volatile float eye_front_x, eye_front_y, eye_front_yaw;
volatile uint8_t eye_front_valid;
volatile float eye_ext_min = 0;
volatile float eye_ext_max = 139.98f;
volatile float eye_lift_min = 0;
volatile float eye_lift_max = 168.45f; /* 升降下降为正，最高位0。 */
volatile float eye_ext_margin = 1.0f;
volatile float eye_base_feed_speed = 20;
volatile float eye_circle_stop_v = 11.0f; /* G1圆心目标X，向右，mm；保留旧名。 */
volatile float eye_circle_stop_u = 16.0f;   /* G1圆心目标Y，向下，mm。 */
volatile float eye_circle_dead = 5.0f;     /* G1圆心XY同时到位的距离误差，mm。 */
volatile float eye_circle_gain = 1;     /* G1相机毫米误差到车体速度的增益。 */
volatile float eye_circle_mm_px = 1;
volatile float eye_circle_margin = 10;
volatile float eye_base_hold_speed = 40.0f;
volatile float eye_base_dead = 1.5f;
volatile float eye_teach_drift = 3;

/* 云台角相对上电零位，单位输出轴度；伸缩以收回零位向外为正，升降以最高零位向下为正。
 * 下列高度/半径仅作起调初值。现场示教并确认eye_setup_ready后才启动。 */

/* 原料 G1高位跟随，G2相对稳定确认，G3边下边跟，到高度后用新帧确认再闭爪。
 * target_u是相机Y向下，target_v是相机X向右。旧contact_u/v不参与控制。 */
volatile EyeSetting eye_grab = {
    .observe_lift = 0,           /* 观察高度 mm */
    .approach_lift = 26.29f,        /* 跟随高度（抓取中段） mm */
    .contact_lift = 89.0f,        /* 抓取高度 mm */
    .safe_lift = 0,              /* 抓后最高位 mm，不是净空 */
    .observe_ext = 100.0f,          /* 观察位固定伸出 mm */
    .target_u = -29.0f,             /* 观察目标相机y/向下 mm */
    .target_v = 1.0f,             /* 观察目标相机x/向右 mm */
    .contact_u = 4.0f,            /* 抓取目标相机y/向下 mm */
    .contact_v = 8.0f,            /* 抓取目标相机x/向右 mm */
    .window_u = 5,               /* Y向下窗口 mm */
    .window_v = 5,               /* X向右窗口 mm */
    .gain_u = 4.0f,             /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 4.0f,             /* 伸缩增益 mm/mm */
    .max_step_mm = 4,            /* 跟随时伸缩指令最多领先实测 mm */
    .max_step_deg = 1,           /* 每新帧云台修正上限 deg */
    .ring_yaw = {0, 0, 0},       /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {100, 100, 100}, /* 环1/2/3粗定位伸出 mm */
};
/* 粗加工P0空爪对环2，P3带料按任务环视觉对准。 */

/* 反夹放置和码垛。带料观察伸出是绝对量，补伸只在XY对准后加一次。 */
volatile uint8_t eye_place_calibrated = 0; /* 确认带料XY和补伸后设1 */
volatile float eye_place_view_ext = 95; /* 粗加工带料看目标时的起始伸出 */
volatile float eye_place_extra_mm = 0; /* 粗加工对准后随下降一次补伸 */
volatile float eye_place_kp_u = 0.8f; /* 放置云台P */
volatile float eye_place_kd_u = 0.03f; /* 放置云台D */
volatile float eye_place_kp_v = 1.0f; /* 放置伸缩P */
volatile float eye_place_kd_v = 0.03f; /* 放置伸缩D */
volatile float eye_place_accel_yaw = 80.0f; /* 放置云台加速度 */
volatile float eye_place_accel_ext = 180.0f; /* 放置伸缩加速度 */
volatile float eye_place_yaw_speed = 20.0f; /* 放置云台速度 */
volatile float eye_place_ext_speed = 70.0f; /* 放置伸缩速度 */
volatile float eye_place_smooth_ms = 80.0f; /* 放置平滑时间 */
volatile uint8_t eye_temp_calibrated = 0; /* 确认带料XY和补伸后设1 */
volatile float eye_temp_view_ext = 95; /* 暂存带料看目标时的起始伸出 */
volatile float eye_temp_extra_mm = 0; /* 暂存对准后随下降一次补伸 */
volatile uint8_t eye_stack_calibrated = 0; /* 确认带料XY和补伸后设1 */
volatile float eye_stack_view_ext = 100; /* 码垛带料看目标时的起始伸出 */
volatile float eye_stack_extra_mm = 0; /* 码垛对准后随下降一次补伸 */
volatile float eye_stack_kp_u = 0.8f; /* 码垛云台P */
volatile float eye_stack_kd_u = 0.03f; /* 码垛云台D */
volatile float eye_stack_kp_v = 1.0f; /* 码垛伸缩P */
volatile float eye_stack_kd_v = 0.03f; /* 码垛伸缩D */
volatile float eye_stack_accel_yaw = 80.0f; /* 码垛云台加速度 */
volatile float eye_stack_accel_ext = 180.0f; /* 码垛伸缩加速度 */
volatile float eye_place_goal_yaw, eye_place_goal_ext, eye_place_cmd_yaw, eye_place_cmd_ext;

volatile EyeSetting eye_place = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 20,       /* 逼近高度 mm */
    .contact_lift = 166.33f,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 95,          /* 观察伸出 mm */
    .target_u = 2.6f,            /* 目标相机y/向下 mm */
    .target_v = 139.4f,            /* 目标相机x/向右 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 4,              /* Y向下窗口 mm */
    .window_v = 4,              /* X向右窗口 mm */
    .gain_u = 0.15f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 18.0f,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 4.0f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {42.06f, -0.04f, -41.57f}, /* 作业角-155时，绝对角-112.94/-155.04/-196.57。 */
    .ring_ext = {102.31f, 40.35f, 104.72f}, /* 环1/2/3粗定位伸出 mm */
};
/* 首批暂存放料：三环机械姿态使用用户同一组已标定放置值；其余参数保留。 */
volatile EyeSetting eye_temp = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 20,       /* 逼近高度 mm */
    .contact_lift = 166.33f,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 95,          /* 观察伸出 mm */
    .target_u = 2.6f,            /* 目标相机y/向下 mm */
    .target_v = 139.4f,            /* 目标相机x/向右 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 4,              /* Y向下窗口 mm */
    .window_v = 4,              /* X向右窗口 mm */
    .gain_u = 0.15f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 18.0f,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 4.0f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {42.06f, -0.04f, -41.57f},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {102.31f, 40.35f, 104.72f}, /* 环1/2/3粗定位伸出 mm */
};
/* 抓回 B0作业角起点，B1逼近高度一次精对齐，B2/B3只下降和等实际到位。gain_u单位度/毫米。 */
/* B1：新帧根据实际位置算目标，5ms连续平滑下发；到窗口后本轴不再修正。 */
volatile float eye_back_yaw_speed = 20.0f;   /* 视觉微调云台目标变化速度 deg/s；不是电机转子rpm。 */
volatile float eye_back_ext_speed = 70.0f;   /* 视觉微调伸缩目标变化速度 mm/s。 */
volatile float eye_back_smooth_ms = 80.0f;   /* 目标平滑时间 ms；越大越柔和，0仅保留速度限制。 */
volatile float eye_back_kp_u = 0.8f;
volatile float eye_back_kp_v = 1.0f;
volatile float eye_back_kd_u = 0.03f;
volatile float eye_back_kd_v = 0.03f;
volatile float eye_back_accel_yaw = 80.0f;
volatile float eye_back_accel_ext = 180.0f;
/* 码垛S1独立平滑/速度：和抓回B1同逻辑，但参数不共用。 */
volatile float eye_stack_yaw_speed = 20.0f;
volatile float eye_stack_ext_speed = 70.0f;
volatile float eye_stack_smooth_ms = 80.0f;
volatile float eye_stack_goal_yaw, eye_stack_goal_ext;
volatile float eye_stack_cmd_yaw, eye_stack_cmd_ext;
volatile float eye_stack_teach_drift = 10.0f;
volatile EyeSetting eye_back = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 60,       /* 逼近高度 mm */
    .contact_lift = 110,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 100,         /* 观察伸出 mm */
    .target_u = 6.6f,            /* 目标相机y/向下 mm */
    .target_v = -0.8f,            /* 目标相机x/向右 mm */
    .contact_u = 6.6f,           /* 接触相机y mm */
    .contact_v = -0.8f,           /* 接触相机x mm */
    .window_u = 8.0f,              /* Y向下窗口 mm */
    .window_v = 8.0f,              /* X向右窗口 mm */
    .gain_u = 1.2f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 8.0f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 18.0f,      /* 每新帧位移修正上限 mm */
    .max_step_deg = 4.0f,      /* 每新帧云台修正上限 deg */
    .ring_yaw = {-45, 0, 45},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {0.0f, 0.0f, 0.0f}, /* 环1/2/3粗定位伸出 mm */
};
/* 码垛 S2 带料对底块，S3补伸并下降到contact_lift。 */
volatile EyeSetting eye_stack = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 60,       /* 逼近高度 mm */
    .contact_lift = 90,        /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 100,         /* 观察伸出 mm */
    .target_u = 8.2f,            /* 目标相机y/向下 mm */
    .target_v = -2.7f,            /* 目标相机x/向右 mm */
    .contact_u = 8.2f,           /* 接触相机y mm */
    .contact_v = -2.7f,           /* 接触相机x mm */
    .window_u = 4,              /* Y向下窗口 mm */
    .window_v = 4,              /* X向右窗口 mm */
    .gain_u = 0.03f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 18.0f,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 4.0f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {0, 0, 0},     /* 兼容预留：码垛不读固定云台表。 */
    .ring_ext = {0, 0, 0},     /* 兼容预留：码垛不读固定伸出表。 */
};
/* 三槽从车体看相同爪姿，料盘舵机负责槽位，现场可逐槽调。抓取/抓回把物料放回车盘用此姿态。 */
volatile ArmPose eye_tray_pose = {-14.43f, 0, 43.66f};
/* 放置/码垛空爪回车盘取料：云台-15.84、伸出132.25、下降46.84；张爪165后反向闭合到175。
 * 只有放置/码垛取料用这一组；抓取/抓回回盘放料仍用上面的eye_tray_pose和eye_tray_open_deg。 */
volatile ArmPose eye_tray_pick_pose = {-15.84f, 132.25f, 46.84f};
volatile float eye_tray_pick_open_deg = 165.0f;
volatile float eye_tray_pick_close_deg = 175.0f;
volatile ArmPose eye_taught[3];

/* 空爪整车精定位：新0x35的相机X向右/Y向下，P0/P1共用目标。 */
volatile float eye_align_x = -1.21f;
volatile float eye_align_y = -3.73f;
volatile float eye_align_x_dir = 1;  /* 面板快捷X反向：+1/-1 */
volatile float eye_align_y_dir = 1;  /* 面板快捷Y反向：+1/-1 */
volatile float eye_align_dead = 3;
volatile float eye_align_yaw_dead = 1;
volatile float eye_align_gain = 1.5f;
volatile float eye_align_yaw_gain = 3.0f;
/* 码垛S0独立XY目标，不再和放置共用 eye_align_x/y。 */
volatile float eye_stack_align_x = -1.21f;
volatile float eye_stack_align_y = -3.73f;
volatile float eye_stack_align_x_dir = 1;
volatile float eye_stack_align_y_dir = 1;
volatile float eye_stack_align_dead = 3;
/* 码垛S0底盘XY单独调：不影响放置精定位、S2带料定位和抓回。 */
volatile float eye_stack_base_gain = 0.6f;
volatile float eye_stack_base_speed = 20.0f; /* mm/s，平移合速度上限。 */
volatile float eye_align_kp = 0.65f;
volatile float eye_align_kd = 0.025f;
volatile float eye_align_accel = 120.0f;
volatile float eye_stack_align_kp = 0.55f;
volatile float eye_stack_align_kd = 0.02f;
volatile float eye_stack_align_accel = 80.0f;

/* 单Case调试入口：1执行一次，2停止并保持当前位置，3记录当前为所选环测试示教点。 */
volatile uint8_t eye_test_cmd, eye_test_station = 1, eye_test_case, eye_test_slot = 1, eye_test_ring = 1;
volatile uint8_t eye_test_active, eye_test_state, eye_test_error, eye_test_phase, eye_test_mask;
volatile uint32_t eye_test_ms;
volatile ArmPose eye_test_taught[3]; /* 只用于手动单测，不覆盖正式eye_taught。 */
const uint8_t eye_test_version = 2;
