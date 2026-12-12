> 2026-12-12 最终相机约定：所有视觉对接统一X向右、Y向下（mm）。原料物块目标由(4,8)交换为(8,4)，原料圆心目标由(-1,39)交换为(39,-1)。接收字段不再交换；X误差用于横移/云台，Y误差用于伸缩。抓回、码垛及参考环其他标定值保留，全场定位和路线轴向不变。以[最终坐标说明](docs/eye_station/CAMERA_XY_FINAL_20261212.md)为准；下文旧轴向/数值属于历史记录。本次未烧录。

> 2026-11-20整合更新：已保留ZIP的UART4显示屏/0x45，并加入面板视觉命令页；当前串口、坐标及使用入口以[整合说明](USER/INTEGRATION_20261120.md)为准。

> 2026-11-06：新 HC-05（B2:C2:B2:9F:E2:6B）已接回 STM32。复用旧配对时，HCI 记录到链路加密成功，但额外发出的配对请求未见回复，Windows 约 30 秒后断开。BLE 面板新增“修复重连”，仅重建所选 HC-05 的配对并立即连接。相同流程实车两轮各运行 64 秒，均拉回完整 388 项。见 USER/BT04_DEBUG_GUIDE.md。

> 2026-11-05：实物返回hc05V2.3_le，走BLE而非SPP。面板新增BLE扫描/连接，两套蓝牙启动脚本默认--ble，曲线、心跳、重拉表和动作入口共用原Link协议；模块UART已实测设成115200、8N1。实现见pid_tuner/ble_transport.py，说明见USER/BT04_DEBUG_GUIDE.md。本次只改Downloads面板及文档，不改固件控制流程。

> 2026-11-04：用户指定Downloads内工程改为BT04无线调试，当前默认DBG_LINK_BT04=1、115200；本次直接编译Downloads工程。USB/蓝牙调试发送均为非阻塞TXE队列，失联只提示、任务继续。步骤及双版本HEX见USER/BT04_DEBUG_GUIDE.md。Desktop旧编译副本本次未替换，勿误烧。

> 今晚最新：USER/TONIGHT_RUN_GUIDE.md。边界默认只记录冲突、继续行驶(field_warn_only=1)，不再默认拦截；可选两次原料出发点默认关闭，仍保留13主点和XY/YX。运行页39/43始终可见；专用面板不创建隐藏通用参数控件。必须烧录新HEX并用N3面板。

> 2026-11-01当前版本：以USER/VISION_SIM_AND_FLOW.md为准。默认XY恢复9月1日dc4db73（21步合并13点，边走边转），保留当前机构修复；中心安全线规则估算与点5/10/13有冲突，需现场校准。仿真新增独立视觉协议伙伴及卡点恢复记录，视觉原代码未修改。

> 当前实测跑点版（2026-10-24）：以 USER/MISSION_DEBUG.md、USER/ONSITE_POINTS.md 为准。新运行XY全部现场全场定位采集；旧21点、负Y路线和42入口说明保留作历史，不能直接用于当前程序。

# AGV 智能物流机器人 · 项目交接文档

| 项目 | 内容 |
|---|---|
| 文档生成日期 | 2026-10-19 |
| 对应代码 | 分支 `backup_before_589`，HEAD `95c96da`（2026-10-18）+ 工作区未提交改动（见 §7.4） |
| 固件仓库（git 权威） | `C:\Users\16844\Desktop\Downloads\agv_stm32_v1.0\agv_stm32_v1.0` |
| 实机编译副本（Keil 实际编译/烧录） | `C:\Users\16844\Desktop\agv_stm32_v1.0_0x42grab` |
| 远程仓库 | `https://github.com/wangxuetingwkao1/gongchuang_for_xmu.git` |
| 远程分支（已 `ls-remote` 核对） | `main` = `dc4db73`（2026-09-01）、`backup_before_589` = `2b78f24`（2026-10-17）；无 tag |
| 视觉上位机（另一套代码） | `C:\Users\16844\Desktop\Downloads\project-main (1)\project-main`（ROS2 + YOLO，独立目录/仓库） |
| 调参上位机 | `<仓库>\pid_tuner\dbg_panel.py`（Python + PyQt5，460800 8N1） |

> **⚠️ 最重要的一条**：这套工程存在**两个工作副本**——`Downloads\agv_stm32_v1.0\agv_stm32_v1.0`（git 记录在这里）和 `Desktop\agv_stm32_v1.0_0x42grab`（Keil 实际编译烧录的是这里）。
> 两边内容会漂移，曾经出现过"改了代码但烧的是旧固件"。**每次改动后必须确认两份一致**（或统一只用其中一份）。

---

## 1. 项目是什么

**中国大学生工程实践与创新能力大赛（工创赛）智能物流搬运机器人**。

一台四轮麦轮 AGV，车上装一套"视觉 + 机械臂"搬运机构，需要完成：
场地定位导航 → 视觉识别目标（物料 / 圆环）→ 底盘对准 → 抓取物料 → 放到指定圆环 / 往料盘码垛 → 把已放置的物料抓回。

代码分两半：

1. **下位机固件（本仓库）**：STM32F407 + uCOS-II。负责底盘运动、机构动作（云台/伸缩/升降/夹爪/料盘）、
   与视觉上位机的串口协议、以及一套自研的**参数调试链路**（可在线改参数、看波形）。
2. **上位机视觉**（`project-main`，ROS2 + YOLO）：摄像头识别圆环/物料，通过串口下发坐标偏差与命令。

一句话架构：

```
上位机视觉 ──(USART6, 协议帧)──> STM32 状态机 ──> 底盘 P2P / 机构动作 ──> 完成响应(0x39/0x40/0x43)
     ▲                                 ▲
     └──(0x43 等反馈)                   └──(USART1, 调试链路)── 调参上位机 dbg_panel.py
```

---

## 2. 基于什么基础

| 层次 | 内容 |
|---|---|
| 主控板 | 厦大 **Core407_RCS12** 核心板（STM32F407，168MHz） |
| RTOS | **uCOS-II**（`uCOS-II/`，任务优先级/栈大小在 `USER/App_Cfg.h`） |
| 底层库 | ST **标准外设库 StdPeriph**（`FWLIB/`）+ CMSIS（`CORE/`） |
| 机器人控制库 | 厦大 **RCSLIB**（`RCSLIB/`）：底层 GPIO/串口/CAN/PWM/定时器，以及上层 `RCS_BaseMove`、`RCS_AGV_BaseMove`、`RCS_Motor_Upctrl`、`RCS_PIDctrl`、`RCS_Scara`、`Gyro`、`RCS_OLED` 等 |
| 历史来源 | 仓库最初导入 `AGV2027` 模板（`6e5928e`/`3164afe`，2026-07-26），2026-08-20 `6afc3f1` 起为本工程实际开发 |
| 工具链 | **Keil MDK（ARMCLANG V6.24）**，优化等级 O1（O0/O1 之外会有 inline 报错，见 `USER/readme.md`），工程文件 `USER/F407Practice.uvprojx` |
| 上位机 | 视觉：Python/ROS2/YOLO；调参：Python + PyQt5 + pyserial |

### 2.1 硬件与资源分配（以代码为准）

| 设备 | 连接 | 代码位置 |
|---|---|---|
| 四轮麦轮底盘电机 | CAN1（C610 电调） | `RCSLIB/RCS_BaseMove.c`、`RCS_AGV_BaseMove.c` |
| 伸缩机构 RM2006 | CAN1，**ID 6** | `USER/mechanism_control.c` `Mech_Init()` |
| 升降机构 RM2006 | CAN1，**ID 5** | 同上 |
| 云台舵机 MG996R | `TIMER3_MAP` 通道 1，270° | 同上 |
| 物料盘舵机 MG996R | `TIMER3_MAP` 通道 2，270° | 同上 |
| 夹爪舵机 MG996R | `TIMER3_MAP` 通道 0，180° | 同上 |
| 视觉上位机 | **USART6**（默认，可运行时切换 1~6）115200 8N1 | `USER/vision_comm.c` |
| 调试链路（上位机调参） | **USART1**（PA9/PA10）460800 8N1 | `USER/dbg_link.c` |
| 陀螺仪 JY901 | **USART3**（`BleTask_Init` 已注释以腾出） | `RCSLIB/Gyro.c` |
| 全场定位（Action） | **USART2**（PD5=TX/PD6=RX） | `USER/action_localization.c` |
| OLED SSD1309 | 队友提供的显示驱动 | `RCSLIB/SSD1309_OLED.c` |

> 注：`README.md` 里写的"云台 TIMER2"是早期信息，**当前代码用 TIMER3**。

---

## 3. 代码架构

### 3.1 目录结构

| 目录 | 内容 |
|---|---|
| `USER/` | 应用层：任务、状态机、视觉协议、机构控制、参数调试链路、Keil 工程文件 |
| `RCSLIB/` | 厦大机器人控制库（底盘、电机、CAN、串口、PID、陀螺仪、OLED、Scara 等） |
| `BSP/` | 板级初始化（时钟、延时、中断） |
| `CORE/` | CMSIS + 启动文件 |
| `FWLIB/` | ST 标准外设库 |
| `SYSTEM/` | 系统级（sys/delay/usart 等） |
| `uCOS-II/` | RTOS 源码 |
| `pid_tuner/` | 上位机调参程序 `dbg_panel.py` |
| `OBJ/` | 编译中间产物、`.axf`/`.hex` |

> ⚠️ 仓库里存在大量 `xxx (2).c/h` 的**重复文件**（`RCSLIB/` 与 `CORE/` 里几乎每个文件都有一份 "(2)" 副本）。这些是拷贝副本，**不参与编译**（以 `.uvprojx` 收录的文件为准），但会干扰阅读与搜索，建议后续清理。

### 3.2 任务模型（uCOS-II）

| 任务 | 优先级 | 周期 | 职责 |
|---|---|---|---|
| `startup_task` | `STARTUP_TASK_PRIO` | 一次性 | 建立 `MainTask` 后挂起自己 |
| `MainTask` | `MainTask_PRIO` | 一次性 | `MainTask_AllInit()`（引脚映射、系统节拍）+ 创建 `upctrl_task` / `chassis_task` / GPS 等，然后挂起 |
| **`upctrl_task`** | **4** | **5ms（200Hz）** | **全部业务逻辑**：视觉解析、定位更新、4 套状态机、机构更新、调试链路 |
| `chassis_task` | 5 | 5ms | 空循环（占位） |
| `gps_task` | — | — | GPS/定位相关 |
| `bluetooth_task` | — | — | 已注释停用（`BleTask_Init()` 不调用，给陀螺仪腾 USART3） |

关键宏（`USER/App_Cfg.h`）：`UPCTRL_TASK_CYCLE_MS 5`、`NORMAL_TASK_STK_SIZE 512`、`upctrl_task_PRIO 4`、`chassis_task_PRIO 5`。

### 3.3 `upctrl_task` 单循环流水线（每 5ms 依次执行，`UpctrlTask.c:309-1148`）

```
0) #if MOTOR_TEST_2006  -> 只跑 2006 电机测试，其余跳过（调试用）
1) vision_uart_sel 变了就切换视觉串口
2) Stack_Pid_Apply()      码垛专用的底盘速度环 PID 切换（进/出码垛时替换 base_speed_pid[4]）
3) servo_step_scale = servo_scale_stack   舵机步进倍率（当前全局 1.5×）
4) Action_Localization_Update() / VisCmd_Update() / Action_Stack_ErrorTick()
5) Mech_Update()          机构动作更新（云台/伸缩/升降/夹爪/料盘）
6) DbgLink_Update()       调试链路：收 ASCII 命令 + 发 JustFloat 遥测
7) 机构 id5~8 电流快照，循环末尾用 Motor_Send_ADD() 补发一帧（防止底盘刷新把电流清 0）
8) #if PID_TUNE_ENABLE -> PidTune_Update()
9) 四个状态机（按编译开关）：
   #if ENABLE_GRAB   -> grab_test 1..15 + g3_st 轮次包装 + 0x33 空闲微调(auto_grab)
   #if ENABLE_BACK   -> back_st 1..15（抓回）
   #if ENABLE_PLACE  -> p_st 1..12（放置）
   #if ENABLE_ROT061 -> 0x61 陀螺闭环旋转
   #if ENABLE_STACK  -> st_st 1..11（码垛）
10) 空闲停车保护（没有状态机在跑就 BaseMove_P2P(0,0,0)）
11) post_hold_ms 递减（一轮结束后的强制停车时间）
12) delay_ms(5)
```

### 3.4 USER 模块职责

| 文件 | 职责 | 状态 |
|---|---|---|
| **`UpctrlTask.c/.h`** | 主循环 + 4 套状态机 + 所有入口触发 + 参数默认值 | 核心，49KB |
| **`dbg_link.c/.h`** | 调试链路协议（JustFloat 遥测 + ASCII 命令 + **参数表 200+ 项**） | 核心，41KB |
| **`action_localization.c/.h`** | Action 位姿 + 陀螺 Yaw、`BaseMove_P2P` 封装、梯形速度、**视觉伺服（3 模式）**、圆环/码垛/抓回对齐、`Vision_Ring_Align` | 核心 |
| **`mechanism_control.c/.h`** | 5 个机构初始化与动作（云台/料盘/夹爪/PWM，伸缩/升降 RM2006）、`Mech_Calc_XYZ`、`Ring_Save_3`、旧版 `Grab_*` 状态机 | 核心 |
| **`vision_comm.c/.h`** | 视觉串口中断收帧：普通帧/二维码帧、XOR 校验、定长收帧（0x31/0x33 = 14 字节）、响应发送（4 字节） | 已完成 |
| **`vision_cmd.c/.h`** | 解析功能码、连续数据（`obj_cam`/`obj_yaw`/`ring_*`）、一次性命令去重与忙碌、坐标锁定 | 已完成 |
| `vision_exec.c` | 早期执行层（`VisCmd_Run` 已注释） | **遗留/未启用** |
| `coord_tf.c/.h` | 相机 ↔ 云台 ↔ 夹爪 ↔ 底盘 ↔ 场地 坐标转换（外参） | 可用，外参靠实测填入 |
| `pid_tune.c/.h` | 另一套 PID 调参通道（`PID_TUNE_ENABLE`，占用视觉串口 USART6） | 调试工具，开关默认关 |
| `FSM.c/.h` | 通用有限状态机框架（早期，当前状态机是手写 switch） | 遗留 |
| `field_navigation.c/.h` | 节点地图 + 障碍边 + BFS 非阻塞导航 | 框架，地图为示例数据 |
| `localization_record.c/.h` | 底盘/Action/陀螺数据记录 | 调试工具 |
| `Ch_Ctrl.c`、`R2_CombCtrl.c`、`R1_UpCtrl_Motion.c` | 早期/比赛模板遗留代码（`R2_CombCtrl.c` 107KB，未参与主流程） | 遗留 |
| `Tester.c` | 2006 电机测试（`MOTOR_TEST_2006=1` 时使用） | 调试工具 |
| `GpsTask.c`、`GPS_DSP.c`、`ax_sbus.c`、`NEC_IR_*.c`、`DM_MOTOR.c`、`ZDT_X57_V2.c`、`stp23.c`、`42motor.c` | 外设/遥控/电机扩展驱动，多数未接入当前流程 | 备用 |

### 3.5 与 RCSLIB 的耦合点（改动过的地方）

| 位置 | 改动 |
|---|---|
| `RCSLIB/RCS_Actor_Upctrl.c` | `eva_angle()` 里引入 `servo_step_scale`（外部变量），实现舵机步进倍率 1.0/1.5 |
| `RCSLIB/RCS_BaseMove.c` | `base_speed_pid[4]` 暴露给上层（码垛时临时替换 4 轮速度环 PID） |
| `RCSLIB/RCS_Motor_Upctrl.c` / `RCS_MOTOR.c` | `RMESC_Current[][]` 电流快照、`Motor_Send_ADD()` 电流帧补发 |
| `RCSLIB/Gyro.c` | 增加 `Gyro_Set_Z_Reference()`（把原始 Yaw 校准到给定参考角） |

### 3.6 数据流

**视觉数据流**

```
USART6 中断 → vision_comm.c 收帧/XOR/定长 → vision_cmd.c 解析
    ├─ 0x31 → ring_off / ring_id / ring_yaw   (圆环偏差)
    ├─ 0x33 → obj_cam.x/y/z、obj_target_index、obj_yaw、obj_us、obj_cnt
    ├─ 0x42 → cmd42_seen / cmd42_mid（选环位 / 触发抓回）
    └─ 0x44 → action=0 放置触发 / action=1 抓取锁
                        ↓
               UpctrlTask.c 4 套状态机
                        ↓
     action_localization.c（底盘） + mechanism_control.c（机构）
                        ↓
     响应：0x39 移动完成 / 0x40 旋转完成 / 0x43 机构完成
```

**底盘数据流**：`Action 定位 X/Y + 陀螺 Yaw` → `action_localization.c` → `BaseMove_P2P(vx, vy, wz)` → `RCS_BaseMove/RCS_AGV_BaseMove` → CAN → 4 轮。

**调试数据流**：`dbg_link.c` ←USART1→ `dbg_panel.py`：上行 JustFloat 多通道波形，下行 `W id value` 写参数、`Q` 导出参数表。

### 3.7 视觉串口协议（当前版本）

**帧格式**（`vision_comm.c:118-180`）

```
普通帧:  0x39 | 功能码 | 载荷(N) | XOR | 0xFF        N=6 → 整帧 10 字节
                                                      N=10 → 整帧 14 字节（0x31/0x33）
二维码帧: 0x3A | 0x81 | 长度 | 字符串 | XOR | 0xFF
响应(4字节): [响应码][0xFF][0xFF][响应码]
```

- 帧头固定 `0x39`（**注意：与"移动完成"响应码 0x39 同值**，靠帧长/结构区分）。
- XOR 覆盖 `功能码 + 载荷`；帧尾固定 `0xFF`。
- **float32 载荷里可能出现 0xFF，绝对不能"见 0xFF 就截帧"**，只能按长度收（新人最容易踩的坑）。
- 编译开关：`VISION_31_LEN13=1`、`VISION_33_LEN13=1` → 0x31/0x33 都是 **14 字节**帧；关掉则退回 10 字节帧。

**载荷定义**

| 功能码 | 方向 | 载荷（10 字节） | 说明 |
|---|---|---|---|
| `0x31` | 上位机→MCU | `ox int16, oy int16, ring_id uint16, yaw float32` | 圆环偏差 + 环号 + 偏航角；替代旧的 `[x][y][0][0]` |
| `0x33` | 上位机→MCU | `x int16, y int16, 第三字段, yaw float32` | 第三字段**双语义**：码垛脚本=目标槽位 1..3；圆环脚本=Z 深度。固件同时写入 `obj_cam.z` 与 `obj_target_index`(仅 1..3 时生效) |
| `0x42` | 上位机→MCU | 环位 id | 选环位并转料盘；`cmd42_target` 决定后续走抓取还是抓回 |
| `0x44` | 上位机→MCU | `action` | `action=1` 抓取锁 / `action=0` 放置触发 |
| `0x39` | MCU→上位机 | — | 移动（逼近）完成 |
| `0x40` | MCU→上位机 | — | 旋转完成（仅 `ENABLE_ROT061` 时发送） |
| `0x43` | MCU→上位机 | — | 机构动作完成（抓取/放置/码垛/抓回各发一次） |
| `0x81` | 上位机→MCU | 二维码字符串 | 已接收保存，未解析任务 |

只解析、未执行的：`0x21`（导航到区域）、`0x22`（相对移动）、`0x32`（位置校准）、`0x41`（舵机）、`0x51`（双环航向校准，早期实现）、`0x71`（LED）。

### 3.8 调试链路协议（`dbg_link.c/.h`，`pid_tuner/dbg_panel.py`）

**上行（MCU→PC）**：VOFA+ JustFloat —— 每周期发送选中的 N 个 float（小端）+ 帧尾 `00 00 80 7F`。

**下行（PC→MCU）**：ASCII，`\n` 结尾。

| 命令 | 作用 |
|---|---|
| `R id,id,...` | 选择要上传的通道（≤44 个）；`R` 单独发送=恢复默认 |
| `Q` | dump 完整参数表：每行 `#id,name,type,unit,min,max,rw,scope,desc` |
| `Q id` | 查询单个参数值 → `V <id> <value>` |
| `W id value` | 写参数（只读/超范围返回 `ERR`） |
| `T/U <deg>` | 相对/绝对 目标角（转子角，机械臂标定用） |
| `H` | 急停/保持（停止底盘 + 保持机构当前位置） |
| `Z` | 清零四个 PID 的积分/微分 |
| `P` / `K` | 武装 / 解除（解武装后每 200ms 回一次 `K`） |
| `JE/JL/JG/JT/JC <rel>` | 相对动：伸缩/升降/云台/料盘/夹爪（度） |
| `JD/JK <mm>` | 相对动：伸缩/升降（mm） |
| `AE/AL/AG/AT/AC <abs>` | 绝对动：伸缩/升降(转子度)/云台/料盘/夹爪(绝对角) |
| `S <on> <amp_mm> <period_ms>` | 正弦扫频（合目标，用于整定底盘速度环） |

**安全机制**：参数表每项都有 `min/max` 写范围；链路失联看门狗**当前关闭**（`DBG_TIMEOUT_CYCLES 0`）。
波特率 `DBG_BAUD 460800`，上报降频 `DBG_TX_DIV 2`（5ms×2 = 100Hz）。

**参数表**：`dbg_link.h` 的 `DbgItem` 枚举，**id 只增不改**（面板/存档靠 id 兼容），scope 分 `G`抓取 `P`放置 `B`抓回 `V`视觉 `M`机构 `S`系统，`rw=1` 可写、`0` 只读。

### 3.9 编译期开关（`UpctrlTask.c:196-201` 等）

| 宏 | 当前值 | 作用 |
|---|---|---|
| `ENABLE_GRAB` | **0** | 抓取状态机（grab_test 1..15 + auto_grab 微调） |
| `ENABLE_PLACE` | **1** | 放置状态机（p_st 1..12） |
| `ENABLE_STACK` | **1** | 码垛状态机（st_st 1..11） |
| `ENABLE_ROT061` | **0** | 0x61 陀螺闭环旋转 |
| `ENABLE_BACK` | **1** | 抓回状态机（back_st 1..15） |
| `MOTOR_TEST_2006` | 0 | 1=只跑 2006 电机测试 |
| `VISION_31_LEN13` / `VISION_33_LEN13` | 1 / 1 | 0x31 / 0x33 是否 14 字节帧 |
| `PID_TUNE_ENABLE` | 关 | 是否启用 `pid_tune.c`（占视觉串口） |

> **只有 `#if 1` 的状态机会被编译进去**。曾经出现"给 `st_st` 写值没反应"，根因就是 `ENABLE_STACK=0`——**改宏必须重新编译+烧录**。

---

## 4. 已实现功能

### 4.1 四套状态机（`UpctrlTask.c`）

#### ① 码垛 `st_st` 1..11（`ENABLE_STACK=1`）

| 步 | 动作 |
|---|---|
| 1 | 等 **0x33**（>500ms 无新帧 → `BaseMove_P2P(0,0,0)` 原地停车等，**不超时前进**）→ `Action_Stack_Align()` 到位后发 **0x39**；并按 0x33 的 `target_index` 转料盘槽位 |
| 2 | 直接进 3（料盘已在步 1 转好） |
| 3 | 升降到最高 + 夹爪 100° + 伸出 + 云台取料位（**同时动**） |
| 4 | 等全部到位 → 伸 + 降（取料） |
| 5 | 等到位 → 闭爪 0° |
| 6 | 爪闭 → 只升升降 |
| 7 | 等到位 → 云台到放置位 |
| 8 | 云台到 → 伸缩绝对伸出 + 下降（**第 2 层减 `stack_dz_mm`**） |
| 9 | 等到位 → 等 `stack_open_delay_ms`(50ms) → 张爪 40° |
| 10 | 爪张 → 发 **0x43** + 伸缩回原点 0 + 升降回最高 |
| 11 | 等伸缩到原点 → 空闲 |

入口：面板 `stack_test=1`（单次，用 `stack_slot_sel` 指定槽位）/ `stack_auto=1`（连续，需 500ms 内新鲜 0x33）。

#### ② 放置 `p_st` 1..12（`ENABLE_PLACE=1`）

与码垛同构，差别：逼近用 **0x31**（`Vision_Ring_Align`），贴圆环放置，料盘按 p_cnt 轮转 0/118/240。

| 步 | 动作 |
|---|---|
| 1 | 等 0x31 新鲜帧 → `Vision_Ring_Align()` 到位 → 发 **0x39** |
| 2 | 首轮料盘归 1 号位 |
| 3 | 升降最高 + 爪 100° + 伸出 + 云台取料位 |
| 4 | 等齐 → 伸 + 降（取料） |
| 5 | 等到位 → 闭爪 |
| 6 | 爪闭 → 只升升降 |
| 7 | 等到位 → 云台放置位 |
| 8 | 云台到 → 伸缩绝对伸出 + `Lift_Move_Dist(-place_down_mm)` |
| 9 | 等到位 → 等 50ms → 张爪 40° |
| 10 | 爪张 → 发 **0x43** + 料盘下一档 + 伸缩回原点 + 升降回最高 |
| 11 | 等伸缩回原点 → 结束 / 转 12 |
| 12 | 循环：等下一个圆环新帧（`ring_cnt` 变化）→ 回步 1 |

入口：面板 `place_test=1`（单次）/ `place_loop_test=1`（连续）。

#### ③ 抓回 `back_st` 1..15（`ENABLE_BACK=1`，步 11 未使用）

| 步 | 动作 |
|---|---|
| 入口 | `back_en=1` 且 (`back_test` 或 `back_loop`) → 张爪 20° → `back_st=2` |
| 1 | 张爪 20° → 2 |
| 2 | 等 **0x33** 新鲜帧 → `Action_Back_Align()` 底盘逼近到位 → 发 **0x39** |
| 3 | 伸出 `back_ext_mm` + 下降 `back_down_mm` |
| 4 | 等到位 → 5 |
| 5 | 闭爪 0°（抓） |
| 6 | 爪到位 → 记软延时起点 |
| 7 | 软延时到 → 伸缩回 `grab_ext_pos_mm` 绝对位 + 升降到最高 |
| 8 | 等到位 → 云台到 `grab_place_gim` |
| 9 | 云台到 → 升降到 `grab_lift_pos_mm` 绝对位 |
| 10 | 等到位 → 12 |
| 12 | 爪到位 → 张爪 100° + 记延时 |
| 13 | 爪 100° + 50ms → 伸缩/升降回原点 0 |
| 14 | 云台转回 `grab_home_gim`（边转边收） |
| 15 | 云台到位 → 发 **0x43**；`back_loop` 则回步 2，否则空闲 |

> `back_st` 在参数表里是 **U8RO（只读）**，面板写不进去；调试器里也建议用 `back_test`/`back_loop` 触发。

#### ④ 抓取 `grab_test` 1..15（`ENABLE_GRAB=0`，当前未编译）

视觉微调 + 固定值抓取流程；由 `grab3_test`（手动单轮）、`auto_grab`（收到 0x33 新帧即一轮，`0x42` 兜底触发）驱动；一轮结束连发 ×10 个 `0x43` 防丢包，并把 `obj_cnt` 清零 + `post_hold_ms` 强制停车，避免底盘拿旧坐标乱走。

#### ⑤ 0x61 旋转（`ENABLE_ROT061=0`）

陀螺闭环旋转，到位连续 3 次确认后发 **0x40**；带超时保护。

### 4.2 底盘运动与视觉伺服（`action_localization.c`）

- **P2P**：`BaseMove_P2P(vx, vy, wz)`，带速度上限 `ACTION_MOVE_VMAX=200mm/s`、加速度限幅 `ACTION_MOVE_ACCEL=600`、梯形速度系数 `ACTION_TRAP_CRUISE=0.8`。
- **航向源**：Action 全场定位（`Get_GPS_Action_*`）与陀螺仪（`Get_Gyro_Z`）可切换；抓取逼近用陀螺锁航向。
- **视觉伺服**（底盘对准）：`servo_mode = 0`纯P / `1`开方 / `2`位置式PID（`servo_kp/k_sqrt/ki/kd/isum/vmax/dead/stable`）。
- **三套"逼近到位"判据**：
  - `Vision_Ring_Align()`：0x31 圆环偏差，一帧进死区即到位；
  - `Action_Stack_Align()`：0x33 码垛逼近，死区 `stack_dead`，增益/上限 `stack_gain/stack_vmax`；
  - `Action_Back_Align()`：0x33 抓回逼近，死区 `back_dead` + `back_yaw_dead`。
- 到位去抖：`ACTION_ARRIVE_CNT=10` 周期确认。

### 4.3 机构控制（`mechanism_control.c`）

- 舵机：`Gimbal_Move_Abs/Rel`、`Claw_Move_Abs`（夹紧 0° / 张开 40°~100° / 待命 20°）、`Tray_Move_Abs/Rel`。
- RM2006：`Ext_Move_Rel/Dist`、`Lift_Move_Rel/Dist`（角度环 + 速度环 + 机械 PID 混合，`dbg_err` 为到位误差）。
- 坐标换算：`Mech_Calc_XYZ(Vec3)` 把云台系目标换算成云台角/伸缩/升降；`Ring_Save_3()` 保存三环目标。
- **舵机步进倍率**：`servo_step_scale` 当前固定 `servo_scale_stack = 1.5`（所有流程 1.5× 快动作），可切回 `servo_scale_norm = 1.0`。

### 4.4 参数与调试体系（本工程最有价值的部分之一）

- `dbg_link.c` 参数表覆盖：视觉伺服、抓取/放置/码垛/抓回全部可调参数、机构角度/限位、系统状态（只读量如 `st_st`/`p_st`/`back_st`/`obj_cnt`/`stk_err`/`vis_bad_*`）。
- `pid_tuner/dbg_panel.py`：串口连接、通道勾选、实时波形、参数读写、**一键触发状态机**（入口页）、**冻结到第 N 步**（`dbg_hold_case`）、四轮曲线、CSV 导出、面板参数写回源码。
- `DBG_TARGET_MIN/MAX` 目标角合法范围放宽到 ±50000 转子度。

### 4.5 构建状态

- 最近一次全量编译（含码垛/放置/抓回 + 0x33 双语义）：**0 Error / 0 Warning**，
  `Code=59568, RO-data=16376, RW-data=380, ZI-data=22772`（ARMCLANG V6.24，O1）。

---

## 5. 关键参数速查（源码初值，可在面板在线改）

| 分类 | 参数 | 值 |
|---|---|---|
| 舵机倍率 | `servo_scale_norm` / `servo_scale_stack` | 1.0 / 1.5 |
| 视觉伺服 | `servo_mode/kp/k_sqrt/ki/kd/isum/vmax/dead/stable` | 2 / 4 / 12 / 0.001 / 0.4 / 8 / 100 / 5 / 5 |
| 抓取 | `grab_ext_mm / grab_down_mm / grab_pick_gim / grab_place_gim / grab_home_gim` | 90 / 60 / 29 / 30 / 185 |
| 抓取后 | `grab_ext_pos_mm / grab_lift_top / grab_lift_pos_mm` | 17 / 0 / -10 |
| 放置 | `place_lift_top / place_pick_ext_mm / place_pick_down_mm / place_ext_mm / place_down_mm / place_pick_gim / place_place_gim` | 0 / 10 / 10 / 95 / 140 / 30 / 185 |
| 码垛 | `stack_layer / stack_dz_mm / stack_tx / stack_ty / stack_dead / stack_gain / stack_vmax` | 1 / 66 / 0 / -50 / 2 / 2 / 100 |
| 码垛速度环 PID | `stack_sp_P/I/D` | 8.3 / 0.25 / 0.38 |
| 抓回 | `back_en / back_dead / back_yaw_dead / back_tx / back_ty / back_ext_mm / back_down_mm` | 1 / 2 / 0.3 / 12 / -50 / 95 / 140 |
| 软延时 | `claw_open_delay_ms` / `stack_open_delay_ms` | 50 / 50 |
| 料盘槽位角 | `tray_id1_deg / tray_id2_deg / tray_id3_deg` | 0 / 118 / 240 |
| 到位误差 | `dbg_err`（RM2006） | 10 转子度 |
| 视觉新鲜度 | `RING_FRESH_MS` / 0x33 判定 | 500ms / 500ms |

---

## 6. 未实现 / 已知问题 / 风险

### 6.1 功能空缺

- **整套比赛流程未串起来**：区域导航（`0x21`）、相对移动（`0x22`）、位置校准（`0x32`）、舵机命令（`0x41`）、LED（`0x71`）都只解析未执行。
- **二维码任务解析**未做（`0x81` 只存字符串）。
- 抓取状态机当前**编译关闭**（`ENABLE_GRAB=0`），改由"放置/码垛/抓回"三套独立流程承担。
- 失败处理不完整：有 `cmd_err/fail_code/fail_step/fail_cnt` 记录，但没有统一的超时/重试/回零策略（码垛/放置的逼近步被刻意改成"无限等新帧"）。
- 第二层码垛只做了"少降 `stack_dz_mm`"的参数化，层高与料盘分层的实测标定未完成。

### 6.2 已知问题 / 坑

| 问题 | 说明 |
|---|---|
| **两份工作副本漂移** | git 仓库 vs `agv_stm32_v1.0_0x42grab`（实编）。已多次出现"改了同名文件但烧的是另一份"。 |
| **上下位机协议版本不一致** | 固件已按新版 **14 字节** 解析 0x31/0x33；但视觉侧 `serial_protocol.py` 仍是旧 **10 字节**（`struct.pack('<hhBB')` / `'<hhh'`）→ 不同步则**每帧都被丢**（`vis_bad_len` 上涨）。`ring_serial_protocol.py` 在桌面**找不到**，而 `test_ring_place_grab.py` 依赖它导入。 |
| **文件编码混杂** | `USER/UpctrlTask.c`、`vision_*.c`、`dbg_link.c` 为 UTF-8（无 BOM）；`RCSLIB/*`、部分旧 USER 文件为 GBK。批量改文件必须显式指定编码，否则中文注释变乱码。 |
| **仓库重复文件** | 到处都是 `xxx (2).c/h` 副本（`RCSLIB/`、`CORE/`），不参与编译但污染搜索。 |
| **0x39 撞码** | 普通帧头 = 0x39，"移动完成"响应码也是 0x39，容易误判。 |
| **float32 与 0xFF 截帧** | 0x31/0x33 的 yaw 是 float32，字节流里可能含 0xFF，只能按长度收帧。 |
| **只读参数写不进** | 如 `back_st`/`st_st`/`p_st` 在参数表是 `rw=0`，面板 `W` 会返回 `ERR`；触发要用 `back_test`/`stack_test`/`place_test`。 |
| **宏开关决定是否存在** | 状态机被 `#if ENABLE_*` 包着；关掉后写任何步号都无反应（曾因此排查很久）。 |
| **调试串口与视觉串口争抢** | `PID_TUNE_ENABLE` 打开时 `pid_tune` 占用视觉串口 USART6；`vision_uart_sel` 可在运行时切换视觉串口 1~6。 |
| **上位机连不上** | 桌面存在多份 `dbg_panel.py`（其中一份波特率写成 5000000）；须用与 `DBG_BAUD`(460800) 一致的那份。 |
| **Keil 优化等级** | 只能用 O0/O1，AC6 下其他等级会报 inline 相关错误。 |

### 6.3 待标定项（实车）

- 相机外参：`c2g_t[]`、`cam_yaw`、`grip_org[]`、`gim_pos[]`。
- 机构比例：`ext_k`、`lift_k`（mm/转子度，当前约 0.008242）、`gim_zero`、回差。
- 底盘：轮距/轮径/减速比、四轮方向、速度环与航向环 PID、`ACTION_COORD_ROT_DIR`。
- 赛事定位（Action）原点与轴向、陀螺 Yaw 正方向。
- 料盘三个槽位绝对角、两层放置高度。

---

## 7. 版本整理

### 7.1 分支（远程 = GitHub 已核对）

| 分支 | 指向 | 状态 |
|---|---|---|
| `origin/main` | `dc4db73`（2026-09-01）「视觉伺服航向源区分…」 | 远程主线 |
| `origin/backup_before_589` | `2b78f24`（2026-10-17）「stack: 0x33 = 14B…」 | 远程备份分支 |
| `main`（本地） | `589fde0`（2026-09-19）「抓取版完整状态机…」 | **领先 origin/main 6 个提交、落后 1 个**（与远程 `dc4db73` 分叉） |
| `backup_before_589`（本地） | `95c96da`（2026-10-18，HEAD） | **领先 origin 2 个提交**（`a141ad2`、`95c96da` 未推送） |
| `pallet_wip`（本地） | `a1a2f37`（2026-10-11）码垛初版 | 本地实验分支，未推送 |
| `debug-serial-2006`（本地） | `d7362b0`（2026-10-03）串口调试实验 | 本地实验分支，未推送 |
| `refs/stash` | `6c94a58` | `stash@{0}: On backup_before_589: IDE files WIP` |

无 tag。

### 7.2 提交全表（按时间，共 42 个提交，2026-07-26 ~ 2026-10-18）

| 日期 | commit | 分支 | 简介 |
|---|---|---|---|
| 2026-07-26 | `6e5928e` | — | 仓库初始提交（模板导入） |
| 2026-07-26 | `3164afe` | — | 上传 AGV2027 模板 |
| 2026-08-20 | `6afc3f1` | — | **本工程起点**：AGV STM32 + 机械抓取调试 |
| 2026-08-21 | `371ae48` | — | 新增 `field_task`：启停区两个状态机（各 8 个 case），点位 Watch 可调 |
| 2026-08-21 | `033036e` | — | 撤回 `field_task`，状态机直接写在 `upctrl_task` 主循环 |
| 2026-08-21 | `e5cfba5` | — | 走形状态机 21 步调参、坐标标定、航向保持 Kp、空闲停车保护、串口改 USART1 |
| 2026-08-22 | `7c80c97` | — | 底盘控制优化：场地→车体坐标旋转、边走边转 MoveTo、到位去抖、加速度限幅 |
| 2026-08-23 | `f72be7a` | — | 8.23 调试记录 + MoveTo/坐标旋转测试 case + `self_adjust` 死区 + 修 startup 脏数据 |
| 2026-08-28 | `870f10b` | — | 视觉抓取标定：填 `c2g_t/grip_org/gim_zero`、加 `Gimbal_Move_Abs`、主循环接视觉串口 |
| 2026-08-29 | `24ef0e1` | — | 梯形速度曲线（硬上限 200）、云台标定、机构限位保护 |
| 2026-08-30 | `203d61d` | — | 抓取标定：`c2g_r` 符号修正、回差补偿、升降固定下降 280mm、去重 `Motor_Init` |
| 2026-08-30 | `b14188a` | — | 底盘视觉精定位 + 固定值抓取：`Action_Vision_Servo`、`Cam_To_Base`、二维码测试（0x81） |
| 2026-08-31 | `b5beb46` | — | 手动视觉坐标伺服测试（`vis_move_test`） |
| 2026-08-31 | `3bcf6ef` | — | 视觉伺服目标偏差 + `servo_test` 夹爪流程、合并 OLED、SSD1309 新增缓冲区接口 |
| 2026-09-01 | `dc4db73` | **origin/main** | 视觉伺服航向源区分（全场定位/陀螺仪）、陀螺方向取反、抓取流程改伸出 42 / 下降 145 / 抬升 145 |
| 2026-09-04 | `a7c7842` | — | 精简主循环：删除走形/旋转/OLED/二维码/手动底盘测试状态机 |
| 2026-09-09 | `ffe5bd8` | — | 底盘视觉伺服位置式 PID（`servo_mode=2`）、伸缩升降 PID 暴露 Watch、`grab_test` 改完整抓取+放置 |
| 2026-09-09 | `1aadff0` | — | 抓取逼近锁航向改陀螺仪（不依赖全场定位） |
| 2026-09-16 | `1e91cad` | — | **新增放置状态机**（0x31 逼近 + 取料/放置 + 料盘 0/118/240 + 0x43）、连抓三 `grab3`、`0x42` 选环位转料盘 |
| 2026-09-18 | `edbde64` | — | 抓取状态机细化（抓到后升降回位→云台 29°→伸缩 +8/升降 -8）、`auto_grab` 视觉驱动、`0x42` 只转料盘 |
| 2026-09-19 | `589fde0` | **main** | **抓取版完整状态机**：0x33 驱动微调 + MCU 自判到位即抓，0x42 兜底，0x43 连发 ×10，`g3_gate/g3_micro_ret/servo_dbg_*` 诊断 |
| 2026-09-28 | `3e49730` | — | 本地调试进度存档（提交前未提交的改动） |
| 2026-10-02 | `2569f65` | — | 新增 `pid_tune` 上位机 PID 调参（`PID_TUNE_ENABLE`）、视觉串口空指针保护、修 `Mech_PID_Ctrl` 重复签名、`Mech_Init` 上电锁角等 5ms |
| 2026-10-03 | `d7362b0` | `debug-serial-2006` | 串口调试实验分支：视觉串口运行时可切换（`vision_uart_sel` 1~6）+ 上电横幅、`MOTOR_TEST_2006`、注释 `BleTask_Init` 释放 USART3 |
| 2026-10-03 | `53df143` / `31650d9` / `6c94a58` | `refs/stash` | stash 的三个引用提交（IDE 文件 WIP） |
| 2026-10-11 | `06cd8d6` | — | 新增 `dbg_link` 上位机调试链路 + 参数表 + 0x39 到位反馈 + 面板（提交信息为乱码，按内容推断） |
| 2026-10-11 | `006848c` | — | 状态机 case 序号统一整理为 1..15（跳号补齐） |
| 2026-10-11 | `c73ae2a` | — | chore：删除误提交的临时消息文件 |
| 2026-10-11 | `98a251e` | — | 调试：`hold_case` 冻结到第 N 步 + 参数写回源码 |
| 2026-10-11 | `c708828` | — | 杂项修复（提交信息乱码） |
| 2026-10-11 | `f8e7e8e` | — | chore：删除临时文件 |
| 2026-10-11 | `a82e58a` | — | `DBG_TARGET_MIN/MAX` 扩到 ±50000（原 ±3000..9500 会截断 36400/48500）、放宽 `Max_UPos/Max_LPos` 软限位 |
| 2026-10-11 | `a49dd17` | — | 修面板数值精度 bug：`%.4g/%.6g` 在 ≥10000 时输出 `1e+04`，`ParseF` 解析 'e' 失败被当 1；改用精确格式 |
| 2026-10-11 | `1d052e7` | — | `ParseF` 加固：非数字/空行/制表/CR/LF 一律返回 0，不再误判为 1 |
| 2026-10-11 | `1e3db0e` | — | 面板完善：状态机步号显示、抓取 1..15 / 放置 1..12 标注、机构参数、CSV 导出 |
| 2026-10-11 | `a1a2f37` | `pallet_wip` | 码垛状态机初版（第 1 层 / 层高 65mm）接入 `UpctrlTask.c` + 参数表 |
| 2026-10-11 | `3d171b9` | — | 抓取/放置调参：修轮速上行（`s_wh_t/s_wh_a` int16 镜像）、固化舵机默认值、`POST_HOLD_MS=0`、放宽 0x33 新鲜帧门限、放置 case5 不收回/case7 绝对伸出、面板四轮曲线与一键触发 |
| 2026-10-17 | `2b78f24` | **origin/backup_before_589** | **0x33 改 14 字节**（xy + target_index + yaw）、自动/手动入口、软触发延时、每层目标/死区、按 Yaw 的圆环与码垛逼近、0x61 停用、解析器支持 13/14 字节、面板参数写回源码 |
| 2026-10-18 | `a141ad2` | — | 抓回状态机（`back_*`）初版 + 调试串口（`vision_uart_sel`/`MOTOR_TEST_2006`）【revert 前安全点】 |
| 2026-10-18 | **`95c96da`** | **HEAD（本地 backup_before_589）** | 码垛重构为 **0x33 驱动 11 步状态机** + 抓回 v2（舵机 1.5×、软延时 50ms、固定回原点）+ 面板参数（码垛专用 PID / 速度环增益） |

### 7.3 阶段小结

| 阶段 | 时间 | 主题 |
|---|---|---|
| ① 底盘基础 | 08-20 ~ 08-23 | 坐标旋转、MoveTo、梯形速度、航向保持 |
| ② 视觉标定 | 08-28 ~ 08-31 | 相机外参、`Gimbal_Move_Abs`、`Cam_To_Base`、视觉精定位 |
| ③ 抓取/放置状态机 | 09-04 ~ 09-19 | `servo_mode=2`、放置状态机、`grab3`、0x42/0x43 协议 |
| ④ 调试链路与源码化 | 10-02 ~ 10-11 | `pid_tune`、`dbg_link` 参数表、`dbg_panel.py`、参数写回源码 |
| ⑤ 码垛与抓回 | 10-11 ~ 10-18 | 码垛状态机、0x33 改 14 字节、抓回状态机、舵机 1.5× |

### 7.4 工作区未提交改动（交接时必须知道）

`git status`（相对 `95c96da`）：

```
 M USER/UpctrlTask.c         放置状态机重写为与码垛同构（11 步 + case12 循环）
 M USER/action_localization.c Vision_Ring_Align / Action_Back_Align 改为"一帧进死区即到位"；
                             Action_Stack_Align 立即返回；mode 死区清理
 M USER/vision_cmd.c         0x31 改 14 字节新偏移（ring_id 变 uint16、yaw 在 6..9）
 M USER/vision_cmd.h         ring_id 改 uint16_t
 M USER/vision_comm.c        0x31/0x33 body 长度 12→13（14 字节帧）
```

> 这些改动**已编译通过（0 Error / 0 Warning）并同步到实机副本**，但**尚未 commit**。

---

## 8. 接手第一步

### 8.1 环境准备

1. 用 Keil 打开 `<实机副本>\USER\F407Practice.uvprojx`（优化等级 O1）。
2. 确认编译通过：`UV4.exe -b ...\F407Practice.uvprojx -j0 -o build.log` → 期望 `0 Error(s), 0 Warning(s)`。
3. 确认两个副本一致（改动同步），再烧录。

### 8.2 通电前检查

1. 断开机构负载，先只确认串口/CAN/PWM 通道：视觉 USART6、调试 USART1(460800)、陀螺 USART3、定位 USART2、CAN1。
2. 确认 4 轮方向（正 X / 正 Y / 正旋转）与 C610 ID。
3. 单独测机构：`AE/AL/AG/AT/AC`、`JD/JK` 逐项动，确认方向与限位。

### 8.3 调试顺序建议

1. 面板连上（`dbg_panel.py`，460800）→ 看遥测是否在跳 → `Q` 导参数表。
2. **不依赖视觉**先跑机构：置 `dbg_skip_align = 1`，再 `back_test=1` / `place_test=1` / `stack_test=1`，逐步看 `back_st`/`p_st`/`st_st` 走完一遍。
3. 关掉 `dbg_skip_align`，发 0x31 / 0x33 真实帧，确认 `ring_cnt`/`obj_cnt` 在涨、`vis_bad_*` 为 0。
4. 确认逼近（`Vision_Ring_Align`/`Action_Stack_Align`/`Action_Back_Align`）能到位并发 0x39。
5. 最后再接整条流程与视觉上位机。
6. 调参规则：**一次只改一个参数**，改完写回源码（面板支持"写回源码"）。

### 8.4 务必注意

- 改宏（`ENABLE_*`）后**必须重新编译+烧录**。
- 只读参数（`*_st`、`obj_cnt` 等）不能写；触发入口是 `*_test`/`*_loop`/`*_auto`。
- 视觉侧 `serial_protocol.py` 若未同步成 14 字节，固件会**丢掉所有帧**。
- 未推送提交：本地 `backup_before_589` 领先远程 2 个（`a141ad2`、`95c96da`），另有未提交改动；`main` 与 `origin/main` 已分叉（不要直接强推 `main`）。

---

## 9. 参考文件索引

| 文件 | 内容 |
|---|---|
| `README.md`（仓库根） | 上一位开发者写的模块/协议说明（**部分已过时**：如云台 TIMER2、0x31 载荷格式、模块未入工程等） |
| `DEBUG_LOG.md` | 底盘调试记录（2026-08-23） |
| `USER/readme.md` | 踩坑记录（AC6 inline、DAPLink 下载、状态机事件锁死、宏跨头文件、Git 笔记） |
| `USER/dbg_link.h` | 调试链路协议 + **参数表 id 定义（最权威的参数目录）** |
| `USER/vision_comm.c/.h` | 视觉串口帧格式与响应码 |
| `USER/vision_cmd.c/.h` | 各功能码解析结果（`obj_*`/`ring_*`/`cmd_*`） |
| `USER/UpctrlTask.c` | 4 套状态机、入口触发、参数默认值（1199 行） |
| `USER/action_localization.h` | 底盘运动与视觉伺服参数 |
| `USER/mechanism_control.c/.h` | 机构初始化与动作接口 |
| `pid_tuner/dbg_panel.py` | 调参/触发上位机 |
| `../project-main/README.md` | 视觉上位机（ROS2/YOLO）说明（另在 `Downloads\project-main (1)\project-main`） |
| `../README (2).md` | 视觉侧最新协议说明（0x31/0x33 统一 14 字节的依据，2026-10-18） |

---

### 附：本工程"最容易被误解的三件事"

1. **状态机是否存在于固件里，由宏决定**（`ENABLE_*`）——不是写了就一定跑。
2. **参数既能在线改、又能被状态机覆盖**——`st_st`/`p_st`/`back_st` 是内部步号，不能用面板写；入口是 `*_test`/`*_loop`。
3. **一样的变量名、两份不同的代码**——`Downloads` 仓库与 `Desktop\..._0x42grab` 实机副本必须同步。
