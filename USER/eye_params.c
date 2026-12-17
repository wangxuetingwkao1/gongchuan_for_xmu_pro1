#include "eye_station.h"

/* 0等待人工完成实际姿态/方向校准；面板写1允许作业。不会随上电自动开机作业。 */
volatile uint8_t eye_setup_ready;
volatile uint8_t eye_cmd, eye_station = 1, eye_active, eye_step, eye_substep;
volatile uint8_t eye_paused;
/* Case暂停点：0关闭；N+1=在眼状态机Case N执行前冻结，eye_cmd=5清除并继续。 */
volatile uint8_t eye_hold_case;
volatile uint8_t eye_batch = 1, eye_item, eye_done, eye_missing, eye_error, eye_wait;
volatile uint8_t eye_auto_back = 1, eye_teach_mask, eye_job;
volatile uint8_t eye_home_done; /* 本次站已回到初始姿态：云台作业角、伸缩0 */
volatile uint32_t eye_qr_count, eye_qr_bad;
volatile uint8_t eye_qr_result; /* 1任务已写入，2格式错误，3作业中不换任务，4重复任务 */
volatile uint8_t eye_task_valid, eye_slot, eye_label, eye_ring, eye_stable;
volatile uint8_t eye_colors[2][3] = {{1, 2, 3}, {1, 2, 3}};
volatile uint8_t eye_rings[2][3] = {{1, 2, 3}, {1, 2, 3}};
volatile uint8_t eye_min_frames = 3, eye_second_align = 0;
volatile uint8_t eye_grab_fixed_mode; /* 旧模式编号保留，G1高位确认，G3低位闭环跟随；本编号不切换动作。 */
volatile float eye_grab_extend_mm = 100; /* 固定伸出的绝对伸出量，mm */
volatile uint32_t eye_state_ms, eye_complete_count;
volatile float eye_du, eye_dv;

/* 夹爪/PWM计时。时间从命令发出算，另检查软件角；物理行程现场量。 */
volatile float eye_open_deg = 100.0f; /* 直接舵机角：作业姿态张开140度；空爪准备不计软延时。 */
volatile float eye_close_deg = 3.0f; /* 机构实际到位才闭爪。 */
volatile float eye_release_deg = 140; /* 前夹爪放置、码垛松爪 */
volatile float eye_tray_open_deg = 160; /* 车盘张开160度：存料放开、空爪取料准备共用。 */
volatile float eye_claw_close_ms = 1000.0f;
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
volatile float eye_grab_ext_share = 1.0f; /* 1=伸缩全承担，到端点才让底盘补；0.8会在中段就让底盘动。 */
/* 伸出方向在车体前后上的符号：作业角-155时伸缩朝车尾（转盘在车尾），朝转盘=车体后退，取-1。
 * 12-14 CSV：伸缩到最小还要收时底盘按旧符号后退，反而撞向转盘，证明旧符号反了。 */
volatile float eye_grab_feed_dir = -1.0f;
volatile float eye_grab_rel_speed = 25.0f; /* 已停用：抓取不再用相对速度门槛，仅保留参数编号。 */
volatile float eye_grab_drop_window = 10.0f; /* 已停用：下探不再因偏差暂停，仅保留参数编号。 */
volatile float eye_grab_lateral_max = 120.25f; /* 中心左右各120.25mm，总宽240.5mm。 */
volatile float eye_grab_back_max = 87.9f;    /* 后限：从进站点远离转盘的最大距离 mm */
volatile float eye_grab_forward_max = 35.0f; /* 前限：从进站点朝转盘的最大距离 mm */
/* 已停用相对稳定及帧间变化门槛，高位仅需两张有效新图各自入窗。 */
volatile float eye_grab_still_mm = 3.0f; /* 已停用：稳定只看连续入窗帧数，仅保留参数编号。 */
volatile float eye_grab_still_frames = 3;
/* 旧远位参数仅保留调试编号，G1~G3统一用抓取XY。 */
volatile uint8_t eye_grab_far_enable = 0;
volatile float eye_grab_far_x = 0;
volatile float eye_grab_far_y = 0;
volatile float eye_grab_ext_ratio = 1.0f; /* 相机Y每差1mm，伸缩实际要补多少mm。 */
/* 视觉外环起调参数：P/D输出速度；I固定为0。 */
volatile float eye_grab_kp_u = 2.0f;
volatile float eye_grab_min_ext = 10.0f; /* 原料抓取最小实测伸出 mm，0关闭。回车盘不受影响。 */
volatile float eye_grab_open_deg = 0.0f; /* 仅原料预张角，0沿用公共张角，下一次准备生效。 */
volatile float eye_grab_low_x = 3.0f; /* 低位相机X目标；进入实际抓取高度容差后直接用本值。 */
volatile float eye_grab_low_y = -8.0f; /* 低位相机Y目标，下降过程连续过渡到此值。 */
volatile float eye_grab_drop_speed = 500.0f; /* G3升降目标下降速度 mm/s。 */
volatile float eye_grab_close_x = 7.0f; /* G3低位横移停修和闭爪同用±7mm，高位仍按原窗。 */
volatile float eye_grab_close_y = 5.0f; /* 低位闭爪Y窗口，当前5mm。 */
volatile float eye_grab_lift_dead = 3.0f; /* G1/G3升降到位容差 mm，不等电机降至80rpm。 */
volatile float eye_grab_ext_ang_p = 24.0f; /* 抓取机构伸缩位置环P，其余动作沿用原值。 */
volatile float eye_grab_lift_ang_p = 24; /* 抓取机构升降位置环P，其余动作沿用原值。 */
volatile float eye_grab_drop_p = 16.0f; /* G3升降速度环P，其余步骤保留原PID。 */
volatile float eye_grab_drop_i = .25f;
volatile float eye_grab_drop_d = .3f;
volatile float eye_grab_yaw_p = 3.5f; /* 抓取纠航P：沿用专项CSV记录的3.5，低高速默认一致。 */
volatile float eye_grab_yaw_d = 0.18f; /* 抓取纠航D：沿用专项CSV记录的0.18，不使用未验证0.25。 */
volatile float eye_grab_yaw_p_high = 3.5f; /* 抓取高速纠航P；与低速组统一3.5。 */
volatile float eye_grab_yaw_d_high = 0.18f; /* 抓取高速纠航D；与低速组统一0.18。 */
volatile float eye_grab_yaw_share = .45f; /* 抓取横移时，前馈和PD合计最多占横移轮速的45%。 */
volatile float eye_grab_yaw_ff = .16f; /* 车体右移给正纠航，左移给负纠航，填0关闭。 */
volatile float eye_grab_slew_mix = .75f; /* 抓取高速纠航优先权重，与横移模式3一致。 */
volatile float eye_grab_wheel_kv[4] = {0, 0, 0, 0}; /* 左前/右前/右后/左后，仅抓取跟随。 */
volatile float eye_grab_wheel_ka[4] = {4, 4, 0, 0}; /* 左前/右前/右后/左后，仅抓取跟随。 */
volatile float eye_grab_side_boost = 1.0f; /* G1横移窗口边缘增强，1恢复线性PD。 */
volatile float eye_grab_pair_mm = 5.0f; /* G1 两帧间 X、Y 各自允许变化的毫米数 */
volatile float eye_grab_kp_v = 1.8f;
volatile float eye_grab_kd_u = 0.03f;
volatile float eye_grab_kd_v = 0.10f;
volatile float eye_grab_speed_u = 140.0f;
volatile float eye_grab_speed_v = 100.0f;
volatile float eye_grab_accel_u = 500.0f;
volatile float eye_grab_accel_v = 600.0f;
/* 圆心标定完成时的前限全场坐标；沿建立基准时的车体前进方向限制，面板只读。 */
volatile float eye_front_x, eye_front_y, eye_front_yaw;
volatile uint8_t eye_front_valid;
volatile float eye_ext_min = 0;
volatile float eye_ext_max = 139.98f;
volatile float eye_lift_min = 0;
volatile float eye_lift_max = 168.45f; /* 升降下降为正，最高位0。 */
volatile float eye_ext_margin = 1.0f;
volatile float eye_base_feed_speed = 300.0f;
volatile float eye_circle_stop_v = 11.0f; /* G1圆心目标X，向右，mm；保留旧名。 */
volatile float eye_circle_stop_u = 16.0f;   /* G1圆心目标Y，向下，mm。 */
volatile float eye_circle_dead = 5.0f;     /* G1圆心XY同时到位的距离误差，mm。 */
volatile float eye_circle_gain = 1;     /* G1相机毫米误差到车体速度的增益。 */
volatile float eye_circle_mm_px = 1;
volatile float eye_circle_margin = 10;
volatile float eye_base_hold_speed = 100.0f;
volatile float eye_base_dead = 3.0f; /* 机构取放后，底盘回基准允许距离 mm */
volatile float eye_teach_drift = 3;

/* 云台角相对上电零位，单位输出轴度；伸缩以收回零位向外为正，升降以最高零位向下为正。
 * 下列高度/半径仅作起调初值。现场示教并确认eye_setup_ready后才启动。 */

/* 原料 G1高位两次入窗，G2兼容G1，G3边下边跟；实际高度及当前有效图低位XY到位即闭爪。
 * target_u是相机Y向下，target_v是相机X向右。旧contact_u/v不参与控制。 */
volatile EyeSetting eye_grab = {
    .observe_lift = 0,           /* 观察高度 mm */
    .approach_lift = 26.29f,        /* 跟随高度（抓取中段） mm */
    .contact_lift = 90.55f,        /* 抓取高度 mm */
    .safe_lift = 0,              /* 抓后最高位 mm，不是净空 */
    .observe_ext = 100.0f,          /* 观察位固定伸出 mm */
    .target_u = -28.0f,             /* 观察目标相机y/向下 mm */
    .target_v = 7.0f,             /* 观察目标相机x/向右 mm */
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
volatile uint8_t eye_place_calibrated = 0; /* 兼容旧参数；固定姿态流程不读取 */
volatile float eye_place_view_ext = 95; /* 兼容旧参数；固定姿态流程不读取 */
volatile float eye_place_extra_mm = 0; /* 旧相对补伸，后爪P4改用绝对伸出。 */
volatile float eye_place_kp_u = 0.8f; /* 放置云台P */
volatile float eye_place_kd_u = 0.03f; /* 放置云台D */
volatile float eye_place_kp_v = 1.1f; /* 放置P3前后P，减轻近点反复越窗。 */
volatile float eye_place_kd_v = 0.05f; /* 放置P3前后D。 */
volatile float eye_place_accel_yaw = 80.0f; /* 放置云台加速度 */
volatile float eye_place_accel_ext = 180.0f; /* 放置P3前后加速度mm/s2。 */
volatile float eye_place_yaw_speed = 20.0f; /* 放置云台速度 */
volatile float eye_place_ext_speed = 140.0f; /* 放置底盘前后速度上限 mm/s，按抓取Y轴同款。 */
volatile float eye_place_smooth_ms = 80.0f; /* 放置平滑时间 */
volatile float eye_place_ext_share = .8f; /* 旧版分担比例，后爪固定伸出对环时停用。 */
volatile float eye_place_fixed_ext = 135.71f; /* P4对准后先到固定绝对伸出，再下降。 */
volatile float eye_place_min_ext = 54.0f; /* 后爪夹起抬高后收到这里再转云台。 */
volatile float eye_place_retract_ext = 54.0f; /* 后爪松爪后绝对收回伸出。 */
volatile float eye_place_pick_hold_ms = 1000.0f; /* 后爪取料闭爪到位后保持时间 ms，然后才抬升。 */
volatile uint8_t eye_temp_calibrated = 0; /* 兼容旧参数；固定姿态流程不读取 */
volatile float eye_temp_view_ext = 95; /* 兼容旧参数；固定姿态流程不读取 */
volatile float eye_temp_extra_mm = 0; /* 兼容旧参数；固定姿态流程不读取 */
volatile uint8_t eye_stack_calibrated = 0; /* 兼容旧参数；固定姿态流程不读取 */
volatile float eye_stack_view_ext = 76.0f; /* 码垛固定放料绝对伸出mm，面板实测填写；不是相对补伸。 */
volatile float eye_stack_extra_mm = 0; /* 旧相对补伸参数，已停用，保留编号和值。 */
volatile float eye_stack_kp_u = 0.8f; /* 码垛云台P */
volatile float eye_stack_kd_u = 0.03f; /* 码垛云台D */
volatile float eye_stack_kp_v = 1.0f; /* 码垛伸缩P */
volatile float eye_stack_kd_v = 0.03f; /* 码垛伸缩D */
volatile float eye_stack_accel_yaw = 80.0f; /* 码垛云台加速度 */
volatile float eye_stack_accel_ext = 180.0f; /* 码垛伸缩加速度 */
volatile float eye_place_goal_yaw, eye_place_goal_ext, eye_place_cmd_yaw, eye_place_cmd_ext;

volatile float eye_place_ring_lift[3] = {168.45f, 161.94f, 166.05f}; /* 放置1/2/3环实际下降高度mm。 */
volatile EyeSetting eye_place = {
    .observe_lift = 24.48f,     /* 观察高度 mm（面板反馈） */
    .approach_lift = 20,       /* 逼近高度 mm */
    .contact_lift = 161.0f,       /* P4放料高度mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 52.09f,      /* P3固定观察伸出mm */
    .target_u = 33.0f,          /* 目标相机y/向下 mm */
    .target_v = -2.0f,         /* 目标相机x/向右 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 4,              /* Y向下窗口 mm */
    .window_v = 4,              /* X向右窗口 mm */
    .gain_u = 0.15f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 18.0f,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 4.0f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {37.63f, -0.85f, -34.80f}, /* 环1/2/3绝对云台-117.37/-155.85/-189.80，作业角-155。 */
    .ring_ext = {123.90f, 71.73f, 121.90f}, /* 环1/2/3放料实测伸出mm。 */
};
/* 首批暂存放料：三环机械姿态使用用户同一组已标定放置值；其余参数保留。 */
volatile EyeSetting eye_temp = {
    .observe_lift = 0.0f,     /* 观察高度 mm（后爪放置共用） */
    .approach_lift = 20,       /* 逼近高度 mm */
    .contact_lift = 167.04f,       /* P4放料高度mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 52.15f,      /* P3固定观察伸出mm */
    .target_u = 31.0f,          /* 目标相机y/向下 mm */
    .target_v = 15.0f,         /* 目标相机x/向右 mm */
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
/* 抓回：B7底盘对准中间物块，B0分环预转，B1视觉精调，B2锁住实测姿态下降。 */
/* 抓回转向看相对作业角，下降看物理环号；均用实测伸出，不扣到位容差。 */
volatile float eye_back_side_deg = 20.0f;
volatile float eye_back_center_min_ext_mm = 20.0f;
volatile float eye_back_turn_min_ext_mm = 20.0f;
volatile float eye_back_min_ext_mm = 84.27f;
volatile float eye_back_center_limit_mm = 200.0f; /* B7相对本站起点的平移半径，mm */
volatile uint8_t eye_back_min_frames = 2;         /* B7对中及B1精调各自要求的连续新图数 */
volatile float eye_back_close_ms = 800.0f;        /* B4闭爪下发后等待，ms；软件角也须到位 */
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
    .approach_lift = 50.0f,       /* 逼近高度 mm */
    .contact_lift = 165.0f,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 70.0f,       /* B7对中伸出，mm，与各环预伸分开 */
    .target_u = -8.0f,            /* 目标相机y/向下 mm */
    .target_v = 3.0f,            /* 目标相机x/向右 mm */
    .contact_u = 6.6f,           /* 接触相机y mm */
    .contact_v = -0.8f,           /* 接触相机x mm */
    .window_u = 8.0f,              /* Y向下窗口 mm */
    .window_v = 8.0f,              /* X向右窗口 mm */
    .gain_u = 1.2f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 8.0f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 18.0f,      /* 每新帧位移修正上限 mm */
    .max_step_deg = 4.0f,      /* 每新帧云台修正上限 deg */
    .ring_yaw = {36.0f, 0, -35.0f}, /* B0相对作业角预转，默认绝对角−119/−155/−190° */
    .ring_ext = {100.0f, 70.0f, 100.0f}, /* B0各环预伸，mm。3号待实车复核 */
};
/* 码垛 S2 带料对底块，S3补伸并下降到contact_lift。 */
volatile EyeSetting eye_stack = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 60,       /* 逼近高度 mm */
    .contact_lift = 108.0f,        /* 码垛固定放料高度 mm，需现场确认 */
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
    .ring_yaw = {42.06f, -0.04f, -41.57f}, /* 码垛固定云台姿态，沿用三环放置姿态。 */
    .ring_ext = {102.31f, 40.35f, 104.72f}, /* 码垛固定伸出，沿用三环放置姿态。 */
};
/* 三槽从车体看相同爪姿，料盘舵机负责槽位，现场可逐槽调。抓取/抓回把物料放回车盘用此姿态。 */
volatile ArmPose eye_tray_pose = {-19.94f, 0, 46.56f};
/* 放置/码垛空爪回车盘取料：云台-15.84、伸出132.25、下降46.84；张爪165后反向闭合到175。
 * 只有放置/码垛取料用这一组；抓取/抓回回盘放料仍用上面的eye_tray_pose和eye_tray_open_deg。 */
volatile ArmPose eye_tray_pick_pose = {-24.44f, 0, 43.58f};
volatile float eye_tray_pick_open_deg = 160.0f;
volatile float eye_tray_pick_close_deg = 3.0f;
/* 后爪放置/暂存取车盘：只用后爪版参数，码垛继续用上面的前夹爪参数。 */
volatile ArmPose eye_place_pick_pose = {-20.54f, 119.87f, 40.54f}; /* 后爪回盘实测，2026-12-17。 */
volatile float eye_place_pick_open_deg = 150.0f;
volatile float eye_place_pick_close_deg = 170.0f;
volatile float eye_place_release_deg = 150.0f;
volatile float eye_place_pick_tray_deg[3] = {0, 117, 236}; /* 后爪版取盘角：1槽0、2槽117、3槽236。 */
volatile ArmPose eye_taught[3];

/* 空爪整车精定位：新0x35的相机X向右/Y向下，P0/P1共用目标。 */
volatile float eye_align_x = 10.0f;
volatile float eye_align_y = 8.0f;
volatile float eye_align_x_dir = 1;  /* 面板快捷X反向：+1/-1 */
volatile float eye_align_y_dir = 1;  /* 面板快捷Y反向：+1/-1 */
volatile float eye_align_dead = 4.0f; /* 放置观察位XY到位窗口 mm，码垛另有独立参数。 */
volatile float eye_align_yaw_dead = .5f; /* 放置/底盘守位航向到位窗口 deg，面板可调。 */
volatile float eye_align_gain = 1.5f;
volatile float eye_align_yaw_gain = .8f; /* 放置相对yaw纠偏力度，减轻来回摆头。 */
/* 码垛S0独立XY目标，不再和放置共用 eye_align_x/y。 */
volatile float eye_stack_align_x = 15.0f;
volatile float eye_stack_align_y = 5.0f;
volatile float eye_stack_align_x_dir = 1;
volatile float eye_stack_align_y_dir = 1;
volatile float eye_stack_align_dead = 4.0f; /* 码垛S0合距离，纠航时偏出两倍窗口才立即恢复平移。 */
/* 码垛S0独立调速。P、D同时乘倍率，默认实际P=1.40、D=0.035。 */
volatile float eye_stack_base_gain = 0.70f;
volatile float eye_stack_base_speed = 300.0f; /* mm/s，平移合速度上限。 */
volatile float eye_align_kp = 1.05f; /* 放置P3横向、抓回B7双轴P。 */
volatile float eye_align_kd = 0.04f; /* 放置P3横向、抓回B7双轴D。 */
volatile float eye_align_accel = 180.0f; /* 放置P3横向、抓回B7双轴加速度mm/s²。 */
volatile float eye_align_speed = 80.0f; /* 放置P3、抓回B7合速度上限mm/s。 */
volatile float eye_align_yaw_max = .10f; /* 放置纠航上限rad/s，约5.7度/s。 */
volatile float eye_align_d_filter_ms = 80.0f; /* 放置D项平滑时间ms；0关闭平滑。 */
volatile float eye_stack_align_kp = 2.0f;
volatile float eye_stack_align_kd = 0.05f;
volatile float eye_stack_align_accel = 180.0f; /* mm/s²，起步、减速和换向共用。 */

/* 单Case调试入口：1执行一次，2停止并保持当前位置，3记录当前为所选环测试示教点。 */
volatile uint8_t eye_test_cmd, eye_test_station = 1, eye_test_case, eye_test_slot = 1, eye_test_ring = 1;
volatile uint8_t eye_test_active, eye_test_state, eye_test_error, eye_test_phase, eye_test_mask;
volatile uint32_t eye_test_ms;
volatile ArmPose eye_test_taught[3]; /* 只用于手动单测，不覆盖正式eye_taught。 */
const uint8_t eye_test_version = 2;

volatile uint8_t eye_verify_enable = 1; /* 新复核默认开启；0兼容未接入视觉，开启后失败不得绕过。 */
volatile uint8_t eye_verify_cmd; /* 复核超时/异常保持后写1重检；匹配0x37失败自动回工作位重抓。 */
volatile ArmPose eye_verify_pose = {0, 0, 0}; /* 放下后保持云台方向，伸缩收回并抬最高；yaw进入时锁存。 */

volatile float eye_place_pose_mm = .5f; /* 放置松爪前机构位置容差mm。 */
volatile float eye_place_pose_deg = .2f; /* 放置松爪前云台角度容差deg。 */

volatile float eye_grab_lift_rpm = 10000.0f; /* 抓取升降角度环速度上限rpm，从7500翻倍；其他状态机不变。 */

volatile float eye_pick_tray_deg[3] = {25, 148.79f, 267.75f};
volatile float eye_tray_after_deg[3] = {0, 124, 252};
volatile float eye_place_prepare_first = 20, eye_place_prepare_next = 20.0f;
volatile float eye_pick_prepare_ms = 300.0f;
volatile float eye_stack_prepare_deg = 0;
volatile float eye_back_open_deg = 70, eye_back_open_ms = 600;

volatile uint8_t eye_grab_yaw_enable = 1; /* 仅控制抓取纠航输出，不参与任何入窗或闭爪到位判断。 */
volatile float eye_grab_yaw_max = .4f; /* 抓取纠航角速度上限rad/s，与横移模式3的0.4一致。 */

/* 第三件放料避碰：其余抓取参数恢复本轮提速前。 */
volatile float eye_grab_last_clear_deg = 20.0f; /* 第三件直接开20度放料，最高位才开140度。 */
volatile float eye_grab_last_clear_ms = 100.0f; /* 第三件在放料高度开20度后的等待。 */

/* 放置S0：小误差微移和全场角速度阻尼；不影响其他站内动作。 */
volatile float eye_align_min_speed = 6.0f; /* P3纯前后、B7平移的最低速度mm/s。 */
/* 后爪放置 P3。只调底盘对环，不影响取料、伸出和下降。 */
volatile float eye_place_yaw_share = 0.45f; /* P3和B7平移时限制转向占用的轮速比例，0不限。 */
volatile float eye_place_lat_min = 12.0f; /* 横移起步最低速度，靠近窗口时减小。 */
volatile float eye_place_turn_first = 1.5f; /* P3距环24mm内，偏航超过此角先纠航，0关闭。 */
volatile float eye_place_yaw_min = 0.025f; /* 原地纠航最低角速度rad/s，航向合格即停。 */
volatile float eye_align_yaw_kd = .25f; /* 实测全场yaw角速度阻尼，无新定位帧不重复求导。 */

/* 码垛S0独立确认与全程0度保持，不使用视觉yaw，不做XY回位。 */
volatile uint8_t eye_stack_min_frames = 2;
volatile float eye_stack_align_min_speed = 12.0f; /* S0窗外最低微移mm/s，入窗立即停 */
volatile float eye_stack_align_filter_ms = 60.0f; /* S0误差变化率D滤波ms */
volatile float eye_stack_yaw_p = 1.5f; /* 放置/码垛路线航向P */
volatile float eye_stack_yaw_d = 0.2f; /* 全场yaw角速度阻尼D */
volatile float eye_stack_yaw_max = 0.15f; /* 放置/码垛路线纠航限速rad/s */
volatile float eye_stack_yaw_dead = 0.5f; /* 路线航向到位容差，P3/S0与放置下降/松爪检查 */

/* 只在有效跟随且底盘平移时，给低速纠航保留可用额度；不是强制转速。 */
volatile float eye_grab_yaw_floor = 0.04f; /* 抓取前后移动额外可用的纠航上限，码垛共用原值。 */

/* 码垛S0平移纠航复用抓取同款；最低额度沿用eye_grab_yaw_floor(0.04rad/s)。 */
volatile float eye_stack_move_yaw_p = 3.5f; /* S0平移中路线航向纠偏P */
volatile float eye_stack_move_yaw_d = .18f; /* S0平移中纠航D */
volatile float eye_stack_yaw_share = .8f; /* S0转向占可用轮速预算，抓取同款0.8 */
volatile float eye_stack_move_yaw_max = .4f; /* S0平移纠航角速度上限rad/s */
volatile float eye_stack_slew_mix = .75f; /* S0高速纠航轮组斜坡优先权重 */
volatile float eye_stack_wheel_kv[4] = {0, 0, 0, 0};
volatile float eye_stack_wheel_ka[4] = {0, 0, 0, 0}; /* 稳定回退：不做单轮不对称起步前馈 */
volatile float eye_stack_yaw_cap; /* 只读：当前S0转向可用额度rad/s */

volatile float eye_grab_confirm_ms = 300.0f; /* 高位容忍一次漏检的确认记忆；控制图龄仍150ms。 */

/* P3丢图后只小退一次，距离填0关闭。 */
volatile float eye_place_lost_back_mm = 5.0f;
volatile float eye_place_lost_back_speed = 10.0f;

volatile float eye_place_release_ms = 500.0f; /* 放置/暂存松爪后等待再抬升，独立于回盘存料。 */

/* 旧面板字段保留；B1不再挪动底盘。 */
volatile float eye_back_assist_step_mm = 5.0f;
volatile float eye_back_assist_limit_mm = 120.25f;
