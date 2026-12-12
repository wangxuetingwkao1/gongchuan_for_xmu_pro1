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
volatile uint8_t eye_grab_fixed_mode; /* 0=动态跟随(当前逻辑),1=静止后固定伸出 */
volatile float eye_grab_extend_mm = 100; /* 固定伸出的绝对伸出量，mm */
volatile uint32_t eye_state_ms, eye_complete_count;
volatile float eye_du, eye_dv;

/* 夹爪/PWM计时。时间从命令发出算，另检查软件角；物理行程现场量。 */
volatile float eye_open_deg = 140; /* 直接舵机角：作业姿态张开140度；空爪准备不计软延时。 */
volatile float eye_close_deg = 10.0f; /* 机构实际到位才闭爪。 */
volatile float eye_release_deg = 140;
volatile float eye_tray_open_deg = 160; /* 车盘张开160度：存料放开、空爪取料准备共用。 */
volatile float eye_claw_close_ms = 500;
volatile float eye_claw_open_ms = 250;
volatile float eye_tray_ms = 0; /* 旧面板兼容；不再参与状态机料盘等待。 */
volatile float eye_tray_pick1_deg = 0;   /* 1槽：下降到车盘取料高度后转到此角，再闭爪。 */
volatile float eye_tray_pick2_deg = 117; /* 2槽：提前转到此角，软件角到位再下降取料；3槽保持268度。 */

/* 丢目标先保持最后位置，停止下探；长时间丢失回观察姿态。不会预测物块。 */
volatile float eye_timeout_ms = 12000;
volatile float eye_lost_ms = 500;
volatile float eye_frame_ms = 150;

/* 原料底盘位移以进站位置为原点，单位mm。跟随常态只允许底盘横移+伸缩纵向；
 * 底盘前后移动仅在伸缩顶到行程端点时作纵向接力。
 * 前限当前=进站点+eye_grab_forward_max占位；最终前限待由全场定位边界计算给出（留空待填）。 */
volatile float eye_grab_lateral_max = 120.25f; /* 中心左右各120.25mm，总宽240.5mm。 */
volatile float eye_grab_back_max = 130;
volatile float eye_grab_forward_max = 130;
/* 原料抓取停稳判据：相邻有效帧物块位移与本帧机构修正量都不超过still_mm，
 * 连续still_frames帧即认为转盘已停（跟随中相机也在动，两项必须同时满足）。 */
volatile float eye_grab_still_mm = 3.0f;
volatile float eye_grab_still_frames = 3;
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
volatile float eye_base_hold_speed = 100;
volatile float eye_base_dead = 1.5f;
volatile float eye_teach_drift = 3;

/* 云台角相对上电零位，单位输出轴度；伸缩以收回零位向外为正，升降以最高零位向下为正。
 * 下列高度/半径仅作起调初值。现场示教并确认eye_setup_ready后才启动。 */

/* 原料 Grab：观察/对准/抓取/抓后最高；观察位固定伸出。
 * G1转动中跟随预置位；停稳后G2底盘锁定+伸缩按帧对准，下降前复核收敛后锁定；
 * G3锁定伸缩直接盲降到标定抓取高度闭爪。
 * 前限不用圆心，由进站点+eye_grab_forward_max给出。
 * target_u/contact_u 是相机 y/向下，target_v/contact_v 是相机 x/向右。 */
volatile EyeSetting eye_grab = {
    .observe_lift = 0,           /* 观察高度 mm */
    .approach_lift = 26.29f,        /* 跟随高度（抓取中段） mm */
    .contact_lift = 89.0f,        /* 抓取高度 mm */
    .safe_lift = 0,              /* 抓后最高位 mm，不是净空 */
    .observe_ext = 100.0f,          /* 观察位固定伸出 mm */
    .target_u = 5.0f,             /* 观察目标相机y/向下 mm */
    .target_v = 1.0f,             /* 观察目标相机x/向右 mm */
    .contact_u = 4.0f,            /* 抓取目标相机y/向下 mm */
    .contact_v = 8.0f,            /* 抓取目标相机x/向右 mm */
    .window_u = 5,               /* Y向下窗口 mm */
    .window_v = 5,               /* X向右窗口 mm */
    .gain_u = 4.0f,             /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 4.0f,             /* 伸缩增益 mm/mm */
    .max_step_mm = 4,            /* 每新帧位移修正上限 mm */
    .max_step_deg = 1,           /* 每新帧云台修正上限 deg */
    .ring_yaw = {0, 0, 0},       /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {100, 100, 100}, /* 环1/2/3粗定位伸出 mm */
};
/* 粗加工 P0观察位一次对环2，P3回放三环实测姿态。 */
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
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.7f,       /* 每新帧云台修正上限 deg */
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
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.7f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {42.06f, -0.04f, -41.57f},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {102.31f, 40.35f, 104.72f}, /* 环1/2/3粗定位伸出 mm */
};
/* 抓回 B0作业角起点，B1逼近高度一次精对齐，B2/B3只下降和等实际到位。gain_u单位度/毫米。 */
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
    .window_u = 5,              /* Y向下窗口 mm */
    .window_v = 5,              /* X向右窗口 mm */
    .gain_u = 0.03f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.8f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {-45, 0, 45},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {0.0f, 0.0f, 0.0f}, /* 环1/2/3粗定位伸出 mm */
};
/* 码垛 S1实际下降中示教，contact_lift是第一层顶面对应的爪心高度。 */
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
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.8f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {0, 0, 0},     /* 兼容预留：码垛不读固定云台表。 */
    .ring_ext = {0, 0, 0},     /* 兼容预留：码垛不读固定伸出表。 */
};
/* 三槽从车体看相同爪姿，料盘舵机负责槽位，现场可逐槽调。 */
volatile ArmPose eye_tray_pose = {-14.43f, 0, 43.66f};
volatile ArmPose eye_taught[3];

/* 空爪整车精定位：新0x35的相机X向右/Y向下，P0/P1共用目标。 */
volatile float eye_align_x = -1.21f;
volatile float eye_align_y = -3.73f;
volatile float eye_align_x_dir = 1;  /* 面板快捷X反向：+1/-1 */
volatile float eye_align_y_dir = 1;  /* 面板快捷Y反向：+1/-1 */
volatile float eye_align_dead = 3;
volatile float eye_align_yaw_dead = 1;
volatile float eye_align_gain = 2.0f;
volatile float eye_align_yaw_gain = 5;

/* 单Case调试入口：1执行一次，2停止并保持当前位置，3记录当前为所选环测试示教点。 */
volatile uint8_t eye_test_cmd, eye_test_station = 1, eye_test_case, eye_test_slot = 1, eye_test_ring = 1;
volatile uint8_t eye_test_active, eye_test_state, eye_test_error, eye_test_phase, eye_test_mask;
volatile uint32_t eye_test_ms;
volatile ArmPose eye_test_taught[3]; /* 只用于手动单测，不覆盖正式eye_taught。 */
const uint8_t eye_test_version = 1;
