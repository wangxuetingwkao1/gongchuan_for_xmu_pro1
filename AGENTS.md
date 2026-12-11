> 2026-12-11 圆心G1已改：目标X=eye_circle_stop_v、目标Y=eye_circle_stop_u，双轴底盘逼近，连续新帧达标后记录实际最前限位，不再单靠X推算。新增本页写源码按钮，支持结构体/数组初值；保存不自动下发RAM。

> 2026-12-11 面板更新：五项机构当前值进入USB/蓝牙优先遥测；圆心原始X/Y用eye_disk_u/v，未启动也记录、不用于动作控制。面板数值输入及板端W参数表上下限已取消；只读/有限数/字段格式仍有效。新增8321/8322需重烧。

> 2026-12-10 当前更新：以收到的`指令集.md`及用户最终确认优先。0x35为16B；type1/3 label=存料槽1~3，type4=取料槽1~3，type2=地面环1~3，type6=0；颜色由15字符任务码映射。XY保持X向下/Y向右，不换轴。夹爪直接输出：作业张开/放料100°、闭爪175°，放置/码垛空爪回盘30°；无180减角度换算。料盘30/147/268，2槽提前转117，1槽到取料高度转0；无料盘计时，仍查软件角。作业角-155°，固定车盘口(-30,26,32)，已调PID保留。29为变化即发+5Hz、28恢复25Hz、23保留。最新版流程/标定见`docs/eye_station/CURRENT_FLOW_AND_CALIBRATION_20261210.md`和`PANEL_CALIBRATION_GUIDE.html`。下方早期速查可能过时，不可据此恢复颜色label或旧舵机角。

> 2026-12-09 四状态机版（本目录）：`MECH_COLLECTION_ONLY=0`，主循环走 `RouteExec`/`EyeStation`；采集模块保留但默认关闭（面板发 CE1 才进）。烧录 `OBJ/F407Practice.hex`；四状态机面板 `启动四状态机面板.bat`。用户已确认 0x35 为 16 字节毫米观测、停用 0x38；三轴首组有效反馈设初始 0 位；云台 36×69÷41；夹爪 30/5/80°。下方 12 月 7 日协议/接口速查含历史信息，不能据此恢复旧协议。

# AGENTS.md — AGV 眼在手上（采集/标定固件）

本文件给任何接手本目录的 AI/开发者用。**开工前先读完本文件，再读第 2 节的文档。**
目标是：动作顺序正确、参数好找、调试快，不靠猜。

---

## 1. 这是什么、当前工作副本

- 项目：中国大学生工程实践与创新能力大赛（工创赛）智能物流搬运 AGV。
- 主控/系统：STM32F407 + uCOS-II，ST 标准外设库 + 厦大 RCSLIB 机器人库。
- 工具链：Keil MDK，**ARMCLANG V6.24，优化 O1**（其它等级会报 inline 错误）。
- 本目录身份：**眼在手上 v1 的 2026-12-08 采集/标定副本**。
  - `mech_calibration.h` 中 `MECH_COLLECTION_ONLY = 1U` → 当前是**采集固件**：保留路线与状态机源码，但不自动跑比赛流程；完成实车标定后再改 0。
  - 本目录**没有 `.git`**，是快照副本。git 权威副本在 `..\agv_stm32_eye_hand_v1`（分支 `feat/eye-hand-actions`，尚未推送）。
  - 旧母版 `..\agv_stm32_v1.0_0x42grab`（及 `Downloads\agv_stm32_v1.0\agv_stm32_v1.0`）**不要改**，只作对照。
- 存在多份同名副本，改代码前先用 `.uvprojx` 的 IncludePath/文件分组确认**你改的就是被编译的那份**。

---

## 2. 文档阅读优先级

1. `docs/eye_station/HANDOVER_CURRENT_20261207.md` —— 当前交接主文档（先读它）。
2. `docs/eye_station/PROTOCOL_DECISIONS_20261207.md` —— 已确认/未定稿协议，区分“用户确认 / 当前实现 / 待定稿”。
3. `EYE_HAND_V1_README.md` —— 本轮已落实项、入口、Watch、待办清单。
4. `Desktop\RCS项目_AI代码规范.md` —— **代码风格与分层的权威规范**。
5. 架构/协议输入：`Desktop\09_代码架构与视觉对接.md`、`10_给视觉的对接说明.md`、`11_定位与控制.md`、`12_状态编码表.md`、`13_定位切换与调试代码.md`；副本在 `docs/eye_station/reference/`。
6. UML 与全量参数索引：`docs/eye_station/uml/index.html`；
   旧母版背景：根目录 `HANDOVER.md`、`STATE_MACHINES.md`、`MAINTENANCE_NOTES.md`（部分已过时）。
7. `tools/eye_in_hand/` 属历史资料，部分参数/流程已过时，勿照抄。

---

## 3. 构建与验证

- Keil 工程：`USER/F407Practice.uvprojx`，Target `Target 1`。
- 命令行构建示例（路径按本机 Keil 安装调整）：
  `UV4.exe -b USER\F407Practice.uvprojx -j0 -o build_calibration.log`
  期望 `0 Error(s), 0 Warning(s)`。
- **当前状态**：`build_calibration.log` 最近一次为 `0 Error / 0 Warning`，
  `Code=119088 RO-data=64712 RW-data=1976 ZI-data=63280`。
- Python 离线测试（直接编译并运行**实际 C 代码**，硬件反馈替换为确定性模拟）：
  - `tests/eye_station/test_actual_c.py` 四动作/取放/观测
  - `tests/eye_station/test_loc_c.py` 定位接口与 G431 字节解析
  - `tests/eye_station/test_route_c.py` 路径执行 + 0x23 排队
  - `tests/eye_station/test_wire_c.py` 旧/新协议真实收发字节
  - `tests/eye_station/test_business35_c.py`、`test_calibration_c.py`、`test_calibration_panel.py` 本轮采集/观测相关
- 面板：`tools/eye_station/start.bat`（新四状态机面板）、`tools/eye_station/route_panel.py`（跑点副面板）。面板从本地源码读参数名，串口读写走后台线程，不拉整张 Q 表。
- 报告纪律：**源码检查 / 编译验证 / 离线测试 / 实车验证** 分开如实报告，未做的不写“已通过”。未烧录、未上新机构的不等于验证。

---

## 4. 代码分层与关键文件

同一时刻**只有一个模块写底盘**（控制权仲裁在 `agv_mission.c`）。

| 层 / 职责 | 文件 |
|---|---|
| 主循环 + 周期调度 | `USER/UpctrlTask.c`（5ms：定位/视觉 → 机构闭环 → 面板 → 新状态机 → 状态回传） |
| 站序 / 任务阶段 | `USER/agv_mission.c/.h` |
| 站内四动作（新） | `USER/eye_station.c/.h`：`EyeStation_Grab/Place/Back/Stack` |
| 旧四状态机（保留兼容） | `USER/agv_actions.c/.h`（`act_kind` 等）、`agv_observe.c` |
| 公共取放/转移 | `USER/arm_preset.c/.h`：抬净空→收缩→转云台→伸出→下降→开合爪等待→抬起 |
| 三轴 RM2006 | `USER/arm_motor.c/.h`（三轴 CAN 反馈有效性、云台位置/速度环、零位） |
| 机构底层（舵机/云台/盘/爪） | `USER/mechanism_control.c/.h` |
| 标定/采集 | `USER/mech_calibration.c/.h` + `USER/mech_cal_debug_table.inc` |
| 坐标变换 | `USER/coord_tf.c/.h` |
| 定位统一口 | `USER/loc_source.c/.h`：`Loc_Get()/Loc_GetYaw()`，Action 与 G431 共用 USART2 |
| 路径执行（只执行不规划） | `USER/route_exec.c/.h`，18 节点 |
| 视觉链路 | `USER/eye_link.c/.h`、`vision_comm.c`、`vision_cmd.c` |
| 参数表/调试面板 | `USER/eye_params.c`、`USER/eye_debug_table.inc`、`route_debug_table.inc`、`dbg_link.c` |
| 机构参数 | `USER/eye_params.c`（每字段一行、带单位注释） |

规则：新增功能默认 `USER/功能名.c/.h`，加入 Keil「业务逻辑层/功能实现」，并同步 `.uvprojx`。

---

## 5. 硬件 / 串口 / CAN 速查

| 设备 | 连接 |
|---|---|
| 四轮麦轮底盘 | CAN1（C610 电调） |
| 升降 RM2006 | CAN1，ID **5** |
| 伸缩 RM2006 | CAN1，ID **6** |
| 云台 RM2006 | CAN1，ID **7**（减速比初值 36，外齿轮 1:1，**必须实测**） |
| 料盘舵机 | 270°，无物理角度反馈 |
| 夹爪舵机 | 180°，无物理角度反馈 |
| Action / G431 定位 | USART2，PD5=TX/PD6=RX，115200，**两种模块不共存、只初始化一路** |
| 视觉上位机 | USART6（可运行时切 1~6），115200 8N1 |
| 调试链路 | USART1（BT04 蓝牙，115200，吞吐受限） |
| 陀螺 JY901 | USART3 |
| 补光/屏幕 | USART4（`screen_hmi.c`） |

云台上电前**人工摆机械零位**，首组完整 CAN 反馈为零位，无自动寻零。
`eye_claw_target` / `arm_hold` 是命令/软件判断，**不是夹牢反馈**。

---

## 6. 通讯协议速查（以 `vision_comm.c` / `eye_link.c` 为准）

- 普通帧：`0x39 | code | payload | XOR | 0xFF`，多字节小端；按功能码查**固定长度**收帧（10 字节=6 载荷，14 字节=10 载荷）。
- **绝不能“见 0xFF 就截帧”**（float 载荷可能含 0xFF）；帧头 `0x39` 同时是“移动完成”响应码，靠长度区分。
- 保留原字段/长度：`0x21/22/23/24/25/31/33/39/40/43/45`。
- 新增：`0x26` 任务请求（MCU→视觉，10B）、`0x35` 像素观测（14B）、`0x28` 位姿、`0x29` 状态、`0x2A` 导航应答、`0x2B` 节点坐标、`0x36` 路径、`0x38` 控制/心跳（10B）。
- `0x38` **必须保留急停**（cmd=3，不受控制权限制）；心跳≠有效观测；急停后单纯心跳不自动解除。
- 当前 `0x35` 最后载荷字节仍为保留；视觉提案“统一用 35、35 末字节改 station、删 26”等**尚未定稿**，不能一边按旧首字节解释一边收新格式。详见 `PROTOCOL_DECISIONS_20261207.md`。
- `0x43` 完成帧必须幂等：重复 43 不得再次推进流程。

---

## 7. 代码风格红线

- 4 空格缩进、`UseTab: Never`、`BreakBeforeBraces: Linux`、`ColumnLimit: 0`（见 `USER/.clang-format`）。
- 一个语句一行；状态机每步写完整；中文简洁注释，说明动作、单位、条件、后果。
- **参数紧邻对应状态机、一项一行**，写清中文含义、单位、相对/绝对；需面板/Keil Watch 的参数接入参数表机制。
- 状态机**非阻塞**：每次调用推进当前步并尽快返回；等待期间保持机构/底盘/通讯更新。
- 电机：`MotorNode_Update_*` 会算输出，`MotorList_Excute` 发送后把节点 `Current` 清 0 → **需要控制的电机每个周期都要更新有效输出**；同一 CAN 组统一出口组帧，避免后帧覆盖前帧。
- 坐标/单位必须写清属于车体/场地/相机/电机，含 X/Y 正方向、yaw 零点与正方向、换轴/取负/偏置位置。
- 保留原文件编码：`USER/vision_*`、`dbg_link.c` 等为 UTF-8 无 BOM；`RCSLIB/*`、部分旧 USER 文件为 GBK。批量改文件显式指定编码，避免中文乱码。
- 不拿母库整文件覆盖当前实现；不擅自烧录、调探针、改 Keil 全局/DAP 配置或推动实物。
- 改宏（`ENABLE_*`、`MECH_COLLECTION_ONLY`）**必须重编重烧**才生效。

---

## 8. 当前任务与参数区段

- 当前任务（2026-12-08 起）：按新车做**机构标定 + 采集**，更新 `mechanism_control.c` / `coord_tf.c` / `arm_preset.c` / `eye_params.c` / `mech_calibration.c`，配套 `tools/eye_station` 面板与采集表。
- 采集入口：面板对三轴/舵机做相对/绝对点动，超时与到位窗口可调；`MechCal_Owns()` 为真时占用底盘控制权，`UpctrlTask.c:129` 调 `MechCal_Update()`。
- 参数 ID 区段（**只追加不改号**）：
  - `eye_debug_table.inc`：ID **8000** 起（站内四动作/五站参数）
  - `route_debug_table.inc`：ID **9000** 起（路径/控制权/点表）
  - `mech_cal_debug_table.inc`：ID **11000** 起（采集：`cal_*`、`arm_*_zero`、`cam_grip_*`、`grip_origin_*`、`cal_ext_k/lift_k`、`vision35_*`、`model_body_*`）
- 站内启动：`eye_station=1抓/2放/3抓回/4平放/5码垛`，`eye_batch=1/2`，`eye_cmd=1启动/2停止/3复位`；`eye_setup_ready=1` 表示已现场核对姿态方向；任务码有效后 `eye_task_valid=1`。
- 路线：`route_owner=1视觉/2面板`；`route_cmd=1执行/2停/3暂停/4继续/5清停止/6发点表`；`route_auto_work=0` 只跑点不作业。
- 必看 Watch：`eye_active/step/substep/error/state_ms/job/slot/label/ring/done/missing`、`arm_yaw_now/ext_now/lift_now`、`loc_valid/x/y/yaw`、`route_state/stage/error/node_now/node_next`、`ring_shift_state/reason/wait_ms`、`cal_state/cal_result/cal_trial`。
- 待办/未验证（见 `EYE_HAND_V1_README.md` 末尾）：三轴 CAN ID/方向/减速比/行程实测；爪心像点与三轴 PID 标定；移动抓取现场测试；G431 板端新 17B 发送；双串口持续收数压测；18 节点实测；与视觉联调。

---

## 9. 常见坑

- 两份/多份工作副本漂移：改了却没烧到实际编译的那份。
- 状态机是否存在由 `#if ENABLE_*` / `MECH_COLLECTION_ONLY` 决定，关掉后写步号无反应。
- `st_st/p_st/back_st` 等步号是只读参数，触发要用 `*_test`/`*_loop`/`eye_cmd`。
- 视觉侧长度表未同步（旧 10B vs 新 14B）→ 每帧都被丢，看 `vis_bad_len` 上涨。
- 调试串口（115200 BLE）吞吐有限，曲线通道别开太多。

---

## 10. 交给 AI 的开工约束

1. 先确认你改的是被 `.uvprojx` 实际编译的副本，列出要改的文件及分组。
2. 复用 RCS 接口前，读声明 + 实现 + 一个正常调用点。
3. 动作流程放功能实现层；任务文件只做初始化与周期调度。
4. 参数靠近对应状态机、一项一行；入口/Case/等待原因可查。
5. 改完先编译（0 错 0 警），必要时跑 `tests/eye_station/*.py`；如实报告验证层级。
6. 不修改母版；未确认的协议变更先讨论、保留旧兼容入口。
7. 代码改完才更新 UML（UML 图分支是显式维护的，不是自动从 C 生成）。
