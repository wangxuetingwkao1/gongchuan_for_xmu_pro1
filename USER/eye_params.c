#include "eye_station.h"

/* 0等待人工完成实际姿态/方向校准；面板写1允许作业。不会随上电自动开机作业。 */
volatile uint8_t eye_setup_ready;
volatile uint8_t eye_cmd, eye_station = 1, eye_active, eye_step, eye_substep;
volatile uint8_t eye_batch = 1, eye_item, eye_done, eye_missing, eye_error, eye_wait;
volatile uint8_t eye_auto_back = 1, eye_teach_mask, eye_job;
volatile uint8_t eye_home_done; /* 本次站已回到初始姿态：云台作业角、伸缩0 */
volatile uint32_t eye_qr_count, eye_qr_bad;
volatile uint8_t eye_qr_result; /* 1任务已写入，2格式错误，3作业中不换任务，4重复任务 */
volatile uint8_t eye_task_valid, eye_slot, eye_label, eye_ring, eye_stable;
volatile uint8_t eye_colors[2][3] = {{1, 2, 3}, {1, 2, 3}};
volatile uint8_t eye_rings[2][3] = {{1, 2, 3}, {1, 2, 3}};
volatile uint8_t eye_min_frames = 3, eye_second_align = 1;
volatile uint8_t eye_grab_fixed_mode; /* 0=动态跟随(当前逻辑),1=静止后固定伸出 */
volatile float eye_grab_extend_mm = 100; /* 固定伸出的绝对伸出量，mm */
volatile uint32_t eye_state_ms, eye_complete_count;
volatile float eye_du, eye_dv;

/* 夹爪/PWM计时。时间从命令发出算，另检查软件角；物理行程现场量。 */
volatile float eye_open_deg = 100; /* 直接舵机角：作业姿态张开100度。 */
volatile float eye_close_deg = 175; /* 机构实际到位才闭爪。 */
volatile float eye_release_deg = 100;
volatile float eye_tray_open_deg = 30; /* 放置/码垛空爪回车盘时的角度。 */
volatile float eye_claw_close_ms = 150;
volatile float eye_claw_open_ms = 250;
volatile float eye_tray_ms = 0; /* 旧面板兼容；不再参与状态机料盘等待。 */
volatile float eye_tray_pick1_deg = 0;   /* 1槽：下降到车盘取料高度后转到此角，再闭爪。 */
volatile float eye_tray_pick2_deg = 117; /* 2槽：提前转到此角，软件角到位再下降取料；3槽保持268度。 */

/* 丢目标先保持最后位置，停止下探；长时间丢失回观察姿态。不会预测物块。 */
volatile float eye_timeout_ms = 12000;
volatile float eye_lost_ms = 500;
volatile float eye_frame_ms = 150;

/* 原料底盘位移以进站位置为原点，单位mm。前后限位来自实测圆心。 */
volatile float eye_grab_lateral_max = 110;
volatile float eye_grab_back_max = 130;
volatile float eye_grab_forward_max = 130;
/* 圆心标定完成时的前限全场坐标；沿建立基准时的车体前进方向限制，面板只读。 */
volatile float eye_front_x, eye_front_y, eye_front_yaw;
volatile uint8_t eye_front_valid;
volatile float eye_ext_min = 0;
volatile float eye_ext_max = 188;
volatile float eye_ext_margin = 15;
volatile float eye_base_feed_speed = 20;
volatile float eye_circle_stop_v = 120; /* G1圆心目标X，向下，mm；保留旧名。 */
volatile float eye_circle_stop_u = 0;   /* G1圆心目标Y，向右，mm。 */
volatile float eye_circle_dead = 3;     /* G1圆心XY同时到位的距离误差，mm。 */
volatile float eye_circle_gain = 1;     /* G1相机毫米误差到车体速度的增益。 */
volatile float eye_circle_mm_px = 1;
volatile float eye_circle_margin = 10;
volatile float eye_base_hold_speed = 40;
volatile float eye_base_dead = 1.5f;
volatile float eye_teach_drift = 3;

/* 角度是云台相对人工正对零位的输出轴度数。新采集坐标：lift下降为正，0~148mm。
 * 下列高度/半径仅作起调初值。现场示教并确认eye_setup_ready后才启动。 */

/* 原料 Grab：观察/跟随/抓取/抓后最高；观察位固定伸出。
 * 只有伸缩到最大限位且底盘到圆心标定前限，才抬到跟随高度；跟到目标坐标后下抓。
 * target_u/contact_u 是相机 y/向右，target_v/contact_v 是相机 x/向下。 */
volatile EyeSetting eye_grab = {
    .observe_lift = 0,           /* 观察高度 mm */
    .approach_lift = 60,        /* 跟随高度（抓取中段） mm */
    .contact_lift = 110,        /* 抓取高度 mm */
    .safe_lift = 0,              /* 抓后最高位 mm，不是净空 */
    .observe_ext = 100,          /* 观察位固定伸出 mm */
    .target_u = 2.6f,             /* 观察目标相机y/向右 mm */
    .target_v = 139.4f,             /* 观察目标相机x/向下 mm */
    .contact_u = 2.6f,            /* 抓取目标相机y/向右 mm */
    .contact_v = 139.4f,            /* 抓取目标相机x/向下 mm */
    .window_u = 5,               /* 横向窗口 mm */
    .window_v = 5,               /* 纵向窗口 mm */
    .gain_u = 0.15f,             /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,             /* 伸缩增益 mm/mm */
    .max_step_mm = 4,            /* 每新帧位移修正上限 mm */
    .max_step_deg = 1,           /* 每新帧云台修正上限 deg */
    .ring_yaw = {0, 0, 0},       /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {100, 100, 100}, /* 环1/2/3粗定位伸出 mm */
};
/* 粗加工 P0/P1观察，P3按工位角和伸出回放。 */
volatile EyeSetting eye_place = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 20,       /* 逼近高度 mm */
    .contact_lift = 140,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 95,          /* 观察伸出 mm */
    .target_u = 2.6f,            /* 目标相机y/向右 mm */
    .target_v = 139.4f,            /* 目标相机x/向下 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 4,              /* 横向窗口 mm */
    .window_v = 4,              /* 纵向窗口 mm */
    .gain_u = 0.15f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.7f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {-45, 0, 45},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {150, 95, 150}, /* 环1/2/3粗定位伸出 mm */
};
/* 首批暂存独立参数，不与粗加工混用。 */
volatile EyeSetting eye_temp = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 20,       /* 逼近高度 mm */
    .contact_lift = 140,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 95,          /* 观察伸出 mm */
    .target_u = 2.6f,            /* 目标相机y/向右 mm */
    .target_v = 139.4f,            /* 目标相机x/向下 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 4,              /* 横向窗口 mm */
    .window_v = 4,              /* 纵向窗口 mm */
    .gain_u = 0.15f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.7f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {-45, 0, 45},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {150, 95, 150}, /* 环1/2/3粗定位伸出 mm */
};
/* 抓回 B0作业角起点，B1下降同时修云台/伸缩，B2/B3抓取高度复核。gain_u单位度/毫米。 */
volatile EyeSetting eye_back = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 60,       /* 逼近高度 mm */
    .contact_lift = 110,       /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 100,         /* 观察伸出 mm */
    .target_u = 2.6f,            /* 目标相机y/向右 mm */
    .target_v = 139.4f,            /* 目标相机x/向下 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 5,              /* 横向窗口 mm */
    .window_v = 5,              /* 纵向窗口 mm */
    .gain_u = 0.03f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.8f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {-45, 0, 45},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {150, 95, 150}, /* 环1/2/3粗定位伸出 mm */
};
/* 码垛 S1实际下降中示教，contact_lift是第一层顶面对应的爪心高度。 */
volatile EyeSetting eye_stack = {
    .observe_lift = 0,          /* 观察高度 mm */
    .approach_lift = 60,       /* 逼近高度 mm */
    .contact_lift = 90,        /* 夹取/放下高度 mm */
    .safe_lift = 0,             /* 拿料/放完先抬最高位 mm */
    .observe_ext = 100,         /* 观察伸出 mm */
    .target_u = 2.6f,            /* 目标相机y/向右 mm */
    .target_v = 139.4f,            /* 目标相机x/向下 mm */
    .contact_u = 2.6f,           /* 接触相机y mm */
    .contact_v = 139.4f,           /* 接触相机x mm */
    .window_u = 4,              /* 横向窗口 mm */
    .window_v = 4,              /* 纵向窗口 mm */
    .gain_u = 0.03f,            /* 横向增益：抓取mm/mm，其余deg/mm */
    .gain_v = 0.15f,            /* 伸缩增益 mm/mm */
    .max_step_mm = 3,           /* 每新帧位移修正上限 mm */
    .max_step_deg = 0.8f,       /* 每新帧云台修正上限 deg */
    .ring_yaw = {-45, 0, 45},   /* 地面环1/2/3相对作业角偏移 deg */
    .ring_ext = {150, 95, 150}, /* 环1/2/3粗定位伸出 mm */
};
/* 三槽从车体看相同爪姿，料盘舵机负责槽位，现场可逐槽调。 */
volatile ArmPose eye_tray_pose = {-30, 26, 32};
volatile ArmPose eye_taught[3];

/* 空爪整车精定位：新0x35的相机X向下/Y向右，P0/P1共用目标。 */
volatile float eye_align_x = 139.4f;
volatile float eye_align_y = 2.6f;
volatile float eye_align_dead = 3;
volatile float eye_align_yaw_dead = 1;
volatile float eye_align_gain = 0.6f;
volatile float eye_align_yaw_gain = 2;
