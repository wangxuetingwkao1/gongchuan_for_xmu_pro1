# 0x45统一启动与全流程UML（2026-11-20）

按本次修改完成并通过检查的桌面实编代码绘制。当前视觉程序和模型准备好后，屏幕或面板按一次0x45即可启动；不再要求提前点另一个面板开放视觉。

可直接离线查看：[状态图SVG](flow_diagrams/full_flow.svg)、[时序图SVG](flow_diagrams/command_sequence.svg)。

## 全流程状态图

```mermaid
stateDiagram-v2
    direction TB
    [*] --> Idle
    state "上电待命／只跑点" as Idle
    state "开放视觉命令，自动跑点\n等待NX的0x21区域1" as Ready
    Idle --> Ready: 屏幕或面板启动，先准备MCU再发45
    state "完整任务：站点由0x21推进" as Run {
        [*] --> QR
        state "扫码区：点1\n当前视觉使用固定任务码" as QR
        state "原料第一次：点3\n抓取三件：0x33" as Raw1
        state "粗加工第一次：点4\n放置三件31，再抓回三件33" as Process1
        state "暂存第一次：点6\n放置三件：0x31" as Store1
        state "原料第二次：点8\n抓取三件：0x33" as Raw2
        state "粗加工第二次：点9\n放置三件31，再抓回三件33" as Process2
        state "暂存第二次：点11\n码垛三件：0x33" as Store2
        state "返程：点12过渡，再到点13\n点13到位后才发送39" as Return
        QR --> Raw1: 0x21区域2
        Raw1 --> Process1: 三件完整收尾后，0x21区域3
        Process1 --> Store1: 六件完整收尾后，0x21区域4
        Store1 --> Raw2: 三件完整收尾后，0x21区域2
        Raw2 --> Process2: 三件完整收尾后，0x21区域3
        Process2 --> Store2: 六件完整收尾后，0x21区域4
        Store2 --> Return: 三件完整收尾后，0x21区域0
        Return --> [*]
    }
    Ready --> Run: 收到0x21区域1，开始跑点
    Run --> Done: 返程到位，0x39
    state "结束停车：mis_phase=3" as Done
    state "H停止：mis_stop=1\n0x45不解除停止" as Stopped
    Ready --> Stopped: H
    Run --> Stopped: H
    Stopped --> Idle: 人工复位进度
    Done --> Ready: 新一轮视觉准备好后按0x45
    note right of Run
        运行中重复45：忽略，不重置、不再发45。
        运行中重复45：忽略，不重置、不再发45。
        每站先跑点，到站才回39并开放动作。
        XY按本点XY/YX顺序，航向可边走边转。
        单件沿用原43时刻，完整收尾后才计件。
        下一站请求可缓存，不能抢占本站收尾。
    end note
```

## 上下位机与四动作调用时序

```mermaid
sequenceDiagram
    autonumber
    participant B as 屏幕／面板
    participant M as STM32主循环
    participant N as NX视觉
    participant G as 全场定位
    participant A as 四动作状态机
    B->>M: 屏幕A5 01 5A，或test_send_resp=4
    alt 空闲且未停止
        M->>M: Reset_Mission，清旧调试入口与暂停
        M->>M: mis_skip_vision=0，mis_auto_nav=1
        M-->>N: 45 FF FF 45（准备好之后发送）
    else 正在跑任务／机构／粗移，或H停止
        M->>M: 保持进度，不发送45
        Note over B,M: 面板manual_send_state=6；H后先人工复位
    end
    loop 按区域1→2→3→4→2→3→4→0
        N->>M: 0x21 区域编号
        M->>M: 按站序接纳／缓存；上一站完整收尾才执行
        G-->>M: 车体中心X、Y、yaw
        M->>M: 目标点按XY或YX跑点，航向同时收敛
        M-->>N: 39 FF FF 39（本站到位）
        opt 原料／粗加工／暂存作业站
            loop 每站3件；粗加工为放3件再抓回3件
                N->>M: 0x31放置，或0x33抓取／抓回／码垛
                Note over N,M: 14字节：相机毫米XY＋车载槽ID＋相对yaw
                M->>M: 检查本站动作、新鲜帧、槽ID和重复槽
                M->>A: AgvAction_Start(kind, slot)
                loop 每5ms非阻塞更新
                    M->>A: AgvAction_Update，转入Grab／Place／Stack／Back
                    A->>A: 底盘逼近、机构执行、条件等待
                end
                A-->>N: 43 FF FF 43（单件通知，沿用原反馈时刻）
                A->>M: 机构全部收尾，act_done_count增加
                M->>M: 本站计件；粗加工第3件后切抓回
                opt 下一目标看不见且已有完成参考环
                    N->>M: 0x23 场地相对粗移＋请求号
                    M-->>N: 0x24 WAIT_TAIL／RUNNING
                    M->>M: 等尾段，检查定位、地图及整段路径
                    M-->>N: 0x24 DONE；失败则FAILED并锁住后续动作
                    N->>N: 丢弃旧图像，重新识别目标
                    Note over N,M: DONE后恢复31／33；23本身不发39或43、不计件
                end
            end
        end
    end
    Note over M,N: 0x25每500ms持续发送真实INIT／READY／BUSY／FAULT
    Note over M,N: 定位过期不会确认到位；H保持停止；不会由45跳过地图/定位检查
```

## 四动作和当前站点的对应

- `AgvAction_Start(kind, slot)`统一启动，`AgvAction_Update()`每5ms分派到`AgvAction_Grab / Place / Stack / Back`；同一时刻只运行一套。
- 抓取：原料区两次到访，各3件，接收0x33，ID为要放入的车槽1～3。
- 放置：两次粗加工及第一次暂存，各3件，接收0x31，ID为取料车槽。
- 抓回：每次粗加工放置3件且收尾完成后，自动切换抓回3件，接收0x33，ID为存料车槽。
- 码垛：第二次暂存3件，接收0x33，ID为取料车槽。
- 正常全流程共8站、24次单件动作。返程的点12只是过渡，到点13才回0x39。
- 0x43的通知时刻仍沿用各动作原逻辑；部分通知早于最终回收。`mis_count`只在完整收尾后增加。

## 新入口和调试按钮

- `AgvMission_StartVisionFlow()`先准备完整任务状态，返回成功后`Screen_HandleButtons()`或`Manual_Response_Update()`才发送45。
- 准备会清任务进度、旧调试入口、跳过逼近和Case暂停，开放视觉与自动跑点；不改实测点、边界、轴向、速度或PID。
- 开放后只是等NX的21；收到33不能跨过导航直接抓取。
- 空闲/已结束可准备新流程；运行中的重复45不重置、不发新45。H、粗移失败锁需要先人工复位。新一轮还需把视觉任务恢复到初始等待状态。
- 四状态机面板顶部有抓取/放置/抓回/码垛三件按钮，按视觉ID选槽；仍复用原三件入口。默认不勾选“到所选Case先暂停”，需要调某一步时自行勾选。
- “复位进度”不启动；“返回只跑点模式”复位后设置`mis_skip_vision=1, mis_auto_nav=0`。执行中先H，再复位。
- 39/43是通知，不改板端进度；25发送真实心跳；24重发真实粗移状态。另有“视觉命令”页填写23测试参数。
- 手动发送结果`manual_send_state`：1已入队，2无粗移记录，3无效命令，4无启动编号，5队列忙，6启动被运行/停止状态拒绝。

## 仍然存在的现场条件

图中的正常到站路径依赖板端39。视觉现版还有导航超时后当作到站的分支，本轮未修改视觉代码；不能拿超时作为底盘已到位的证明。环间距离仍需现场标定；首次目标不可见时也不会凭空知道参考环。其余视觉隐患见`INTEGRATION_VISION_CHECK_20261120.md`。

## 验证

- 桌面Keil编译：0错误、0警告。
- 102项命令/动作/启动检查：覆盖真实屏幕处理器、真实面板处理器、无需面板预开放、运行中重复启动、停止锁、无定位时只开放接收而不跑动。
- 原任务/动作628项、心跳32项、500个机构周期通过。
- Qt四状态机快捷键、0x24/25/45按钮、参数ACK回读及轮询限额通过。
- 生产C闭环：从默认只跑点经45启动，完成8站24件；其余19类运行/故障场景通过。
- 未烧录、未连接真车串口、未提交或推送。
