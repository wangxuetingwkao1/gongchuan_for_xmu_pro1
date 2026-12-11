> 后续已取消面板预开放步骤：屏幕／面板45先准备MCU再通知NX。最新入口与UML见[FULL_FLOW_UML_20261120.md](FULL_FLOW_UML_20261120.md)。

# 2026-11-20 新版合并与视觉对接核查

本轮输入：Downloads/gongchuang_for_xmu (1)/gongchuang_for_xmu；视觉为Desktop/project-main (1).zip（07:34版本）。
实际编译：Desktop/agv_stm32_v1.0_0x42grab/USER/F407Practice.uvprojx。

## 合并了什么

新版与桌面源码只有5个文件不同：

- agv_actions.c：正常动作首次通知0x43后，同步屏幕计数。抓取加n1，放置/码垛加n2，抓回不计；重复0x43不重复加计数。
- screen_hmi.c/.h：新增上述计数接口，启动时清零。屏幕工程必须有n1、n2数字控件。
- vision_cmd.c：保留新版SCREEN_COUNTER_TEST=1的接收测试分支。测试帧是39 43 + 6字节载荷 + XOR FF；载荷首字节1加抓取，2/3加放置。不属于正常MCU→NX的43 FF FF 43反馈。调试结束可把宏改为0。
- F407Practice.uvprojx：未照搬新版IROM的0x80000，仍保留0x40000程序区，后256KB供启动编号日志使用。

这次新增的屏幕计数是“软件动作通知次数”，不能证明夹爪实际抓住物料。按输入版本的定义，它也不是等所有机构尾段完成才增加。

另外修正一处对接错误：拒绝0x23时，0x24的zone按本次请求轴确定为3或4。否则在启停区拒绝时zone=0，视觉解码器会丢帧，显示成无ACK。已接纳请求的运动限制、状态和目标锁定逻辑保持原来规则。

## 新命令在哪里

| 命令 | 方向与入口 | 主要代码 |
|---|---|---|
| 0x23 | NX→MCU，环间场地相对粗移 | vision_comm.c收帧 → vision_cmd.c/VisCmd_Process → agv_mission.c/AgvMission_OnCommand → Ring_Shift_Command、Ring_Shift_Update |
| 0x24 | MCU→NX，粗移状态 | agv_mission.c/Ring_Shift_Reply、AgvMission_ResendShiftStatus |
| 0x25 | MCU→NX，每500ms状态心跳 | mcu_heartbeat.c/McuHeartbeat_Update；UpctrlTask.c主循环调用；状态取agv_mission.c/AgvMission_HeartbeatState |
| 0x45 | MCU→NX，屏幕启动通知 | UART4屏幕事件A5 01 5A → screen_hmi.c事件队列 → UpctrlTask.c/Screen_HandleButtons → 45 FF FF 45 |
| 面板发命令 | 通过调试链路请求MCU发正常视觉帧 | pid_tuner/vision_command_panel.py；UpctrlTask.c/Manual_Response_Update；dbg_link.c参数表 |

vision_comm.c统一发送队列负责把0x24/25与39/43/45整帧排队，避免字节交错。
视觉串口：USART3，PD8=TX、PD9=RX，115200、8N1；屏幕：UART4，PC10=TX、PC11=RX，115200。

面板“视觉命令”页：发39、43、45、立即发真实25、重发当前24，以及软件注入23。24无历史时不伪造完成，25不伪造READY。

## 与本次视觉ZIP核对结果

| 项目 | 核对结论 |
|---|---|
| 0x23 | 双方10字节；dx/dy为int16小端场地毫米，time_ds为0.1秒，request_id为1～255；XOR相同。粗加工只Y，暂存/码垛只X。 |
| 0x24 | 双方10字节；request_id/state/reason/zone/00/00一致，状态1～6和原因0～10一致。修复了错区域拒绝帧zone不被视觉接纳的问题。 |
| 0x25 | 双方10字节；版本1、状态0～3、boot_id/sequence均为uint16小端，字段及XOR一致。 |
| 0x45 | 视觉解析45 FF FF 45，并发布screen_start；与屏幕按钮、面板按钮发送相同。 |
| 0x31/0x33 | 双方14字节：39 func int16X int16Y uint16槽号 float32相对yaw XOR FF。第三字段是车上槽号，已经不是深度。 |
| 放置/抓回/码垛槽号 | 本次实际流程发送槽位；地面环号由视觉另行选择。公共serial_protocol.py的0x31注释仍写物理环号，注释过时，不能据此改变下位机。 |
| 0x42/0x44 | 当前自动动作路径不依赖这些触发；库保留了旧接口/手动分支，固件不会据此启动四动作。 |

注意：task_manager_node_tested实际load的是test/test_ring_place_grab.py，并非agv_vision/ring_process_task.py。后者的YOLO抓回改进不能当作当前tested入口已经启用。

## 联调前必须设置

1. 不需要先在面板开放视觉。屏幕启动或面板“启动全流程并发0x45”会调用同一板端入口，先设置mis_skip_vision=0、mis_auto_nav=1、dbg_skip_align=0，清暂停及旧调试入口，再通知NX。
2. 启动视觉串口桥与tested任务，等程序/模型准备完成，再点实体屏幕启动，或面板“视觉命令→发0x45”。本次视觉默认require_screen_start=True，require_mcu_heartbeat=False：没45会等，不是串口没连上；单发25不能代替45。
3. 0x23必须在真实粗加工/暂存站的视觉作业阶段测试。四动作独立三件调试入口debug_batch不接纳23。定位需新鲜，地图及整段路径必须通过；23始终严格查路径，普通跑点warn-only不能绕过。
4. 视觉参数process_3_to_1_dy_mm、storage_3_to_1_dx_mm默认都是0，表示未标定。填现场全场定位实测的“1号减3号”有符号差值；场地为上-X、右+Y。默认shift_ratio=0.7，只走约70%，看到目标后再用31/33闭环。相邻环粗移还需确认等距参数。
5. 第一个目标环到站就需要可见；粗移控制器必须先有一个已完成参考环，才知道从哪个环移动，不能凭空搜索首个完全看不见的目标。

屏幕启动现已包含下位机模式准备；不要求连接PC面板。运行中重复按键不重置，H后需人工复位。

## 仍需视觉方处理/确认的隐患（本轮未擅改其代码）

- 导航超时：tested的_check_nav_arrived()在超时后return True，会在未收到39时开始区域视觉任务。应改成超时停车/报错等待，不能把超时当到站。
- 粗移恢复：RING_SHIFT_RECOVER只清视觉及桥的本地状态，没有下发MCU解锁命令。MCU发生FAILED后需面板mis_reset并重新对齐双方站点/动作进度；只发ROS恢复指令不能解除板端失败锁。未执行的普通REJECTED不等于板端失败锁。
- 原料窗口：本次tested设置args.order，会启用seq_mode，仍按当前任务颜色筛选，再选同色最下方；并非所有颜色中选全局最下方。当前脚本也明确取消了自动前后搜索，TUNE期间仍持续跟随坐标，不能据此认为已经解决远端物块抵盘/转盘重新运动的问题。
- 视觉抓取到位与动作资格：固件收到有效33后就能启动逼近，不等视觉本地dz_frames完成，也没有单独的“静止/可抓”字段。因此可抓窗口必须在视觉发送33之前生效；只让视觉内部等待阶段变了、却继续发33，不能阻止下位机抓取。
- 视野粗移不是机构精定位：填的是场地XY差值，不是画面像素，也不是相机坐标。0x31/33仍按现有相机毫米坐标使用，不要混填。

## 本轮验证与边界

- Keil最终编译结果见同目录保存的日志；HEX位于OBJ/F407Practice.hex。
- 真实视觉编码 → 真实下位机C收帧/分派 → 真实视觉解码，31/33槽号与yaw、23请求、24状态、45通知通过。
- 视觉原有纯协议/心跳/粗移控制测试39项通过；未在Windows运行完整ROS2与相机模型。
- 下位机命令回归87项、任务动作628项、导航/几何13203项、心跳日志32项、屏幕收发与计数20项、500次机构周期检查通过。
- 实际Qt命令页及生产C仿真的20类完整流程/故障场景通过。
- 没有连接物理串口、没有烧录、没有提交或推送；离线通过不能代替现场轴向、视野和机构验证。
