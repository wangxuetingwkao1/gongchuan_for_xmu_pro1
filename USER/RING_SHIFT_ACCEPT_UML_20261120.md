# 0x23接纳条件与视觉修改顺序（2026-11-20）

依据桌面实际编译目录 USER/agv_mission.c 的 Ring_Shift_Command / Ring_Shift_Update，以及 USER/agv_actions.c 的 AgvAction_TailPending。本文解释当前代码并提出视觉修改方案，没有改变固件或视觉执行逻辑。

## 当前下位机何时接纳新0x23

0x25的READY/BUSY不是本函数的判定输入。本站等待视觉时也可能上报BUSY，所以不能用“必须READY”作粗移门槛。

1. 处于本站视觉作业：mis_skip_vision=0、debug_batch=0、mis_phase=2；mis_station是3/6（两次粗加工）或4/7（两次暂存）。本站尚未全部完成：粗加工mis_count<6，暂存mis_count<3。
2. 没有停止、复位、粗移失败锁定或待执行的调试启动请求。对应REJECTED reason=10。
3. 没有另一条粗移等待/运行；没有相对移动、手动相对移动请求、本站导航或待进入下一站。对应REJECTED reason=2。
4. 机构空闲（act_kind=0），或者本件已经调用Action_Done_Notify发过0x43，仅剩收尾。仍在逼近、取料、下降、放料主体时拒绝reason=2。TailPending依赖本件实际反馈标记，不依赖面板是否手动发过43。
5. request_id非0；距离>0且不超过ring_shift_max_mm（当前默认600mm）；粗加工dx=0、dy非0，暂存dy=0、dx非0；相关上限/等待参数合法。无效则REJECTED reason=3。区域/阶段不符则reason=1。

相同当前或上一请求号、相同参数只回旧状态，不重走新请求接纳检查或累计移动；同号不同参数拒绝reason=7。

四状态机“独立三件调试”属于debug_batch，当前不接纳0x23。需要从对应站点跑点或“原地启动本站视觉”进入本站模式。

## 当前固件UML状态图

```mermaid
stateDiagram-v2
    [*] --> Check
    state "收到新0x23：检查区域、阶段、占用、参数" as Check
    state "REJECTED：0x24 state=4，未接纳" as Rejected
    state "WAIT_TAIL：0x24 state=1，已登记" as Waiting
    state "RUNNING：0x24 state=2" as Running
    state "DONE：0x24 state=3，底盘已停" as Done
    state "FAILED：0x24 state=5，锁住后续视觉动作" as Failed
    state "CANCELLED：0x24 state=6" as Cancelled
    Check --> Rejected: 新请求接纳条件不满足
    Check --> Waiting: 条件满足，清除旧视觉启动门槛
    Waiting --> Waiting: 等本件收尾和机构全部到位
    Waiting --> Running: 机构空闲到位、定位新鲜、整段路径合法
    Waiting --> Failed: 超过等待时间或定位、路径、参数异常
    Running --> Done: 距离和航向达标，稳定100ms且至少3次新定位
    Running --> Failed: 定位失效、路径不安全或运动超时
    Waiting --> Cancelled: 急停或复位
    Running --> Cancelled: 急停或复位
    Rejected --> [*]
    Done --> [*]
    Cancelled --> [*]
    Failed --> [*]
```

接纳不等于立即开车。全部新请求先回WAIT_TAIL，即使没有尾段，也由下一次调度统一检查。默认收尾等待最多5秒。实际开车前还要求：机构全部到位、全场定位不超过500ms、数值和速度参数有效、场地保护启用、场地配置有效、整段路径安全且无场地故障。粗移执行严格检查路径，不因field_warn_only而放行。

当前默认平移到位误差10mm、航向误差1°，至少稳定100ms且至少收到3次新定位才发DONE。已登记粗移期间不启动下一件视觉动作。

## 建议视觉修改：先决定粗移，再启动本件

新增每件的command_started标记，与连续5帧到位计数分开。首个有效0x31成功提交发送后立即锁定本件；普通误差坐标仍持续发。丢环时停止坐标并等待同一目标重现，不再在本件中申请粗移。收到本件有效43后，停止旧坐标、计件、切到下一目标，再清除command_started。完成确认不得以“视觉先连续到位5帧”为前置条件。

```mermaid
sequenceDiagram
    participant V as 视觉
    participant M as STM32
    M-->>V: 周期0x25：在线状态，可为BUSY
    M-->>V: 上一件0x43（机构可能仍在收尾）
    V->>V: 停旧坐标，选下一目标，清本件开始标记
    alt 下一目标不可见，且有有效参考环和标定
        V->>M: 先发0x23，不发本件0x31
        M-->>V: 0x24 WAIT_TAIL
        M->>M: 正常完成上一件收尾，检查定位和路径
        M-->>V: 0x24 RUNNING
        M->>M: 粗移并停车
        M-->>V: 0x24 DONE
        V->>V: 丢弃旧图像，重新识别目标；仍不可见则停车等待
    else 下一目标已经可见
        V->>V: 直接准备本件逼近
    end
    V->>M: 发送本件首个0x31
    V->>V: command_started=true，不再申请本件粗移
    loop 本件等待0x43期间
        alt 同一目标有效可见
            V->>M: 持续0x31，保持同一槽位ID
        else 目标丢失
            V->>V: 暂停坐标，等同一目标重新出现
            M->>M: 坐标超时后按现有保护停车
        end
    end
    M-->>V: 本件0x43
    V->>V: 完成本件，进入下一目标
```

图中的成功粗移分支以收到对应请求DONE为前提；REJECTED/FAILED/CANCELLED均不能进入后续发送分支，不能自动增加完成计数。协议的同号重试只查询/重传同一请求，不发新位移。

0x25仍用于在线、超时、重启和故障检测；运行中BUSY不一刀切禁止命令。具体粗移许可由下位机实时检查并用0x24反馈。

如果需要“已经逼近时丢环，也可主动切换粗移”，必须另行设计仅限逼近步的暂停/取消确认与恢复流程，保存本件槽位和进度，禁止进入机构主体后切换；当前协议和固件没有这条切换路径，不应直接放开reason=2。
