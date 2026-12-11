> 2026-11-22更新：抓取Case9软件角度到位后新增300ms软等待；参数grab_gimbal_wait_ms在抓取Case8～11调参组，详见GRAB_GIMBAL_WAIT_20261122.md。

# 四状态机调参面板使用UML与参数手册

基准：2026-11-20，桌面grab实编源码。所有初值来自当前源文件，不代表已连接板子的实时值。

[离线交互手册](action_tuning_guide_20261120/index.html)｜[面板操作图](action_tuning_guide_20261120/panel_usage.svg)｜[公共入口图](action_tuning_guide_20261120/common_entry.svg)

## 先读这几条

- 所有表中数字是这次源码初值，不是板上实时值；现场以面板“板上”及更新时间为准。
- 独立三件与完整流程是两种入口；三件按钮不切NX脚本、不发45。正常视觉ID是车载槽号1～3。
- 每个箭头表示条件满足后推进；条件不满足就留在该Case。步号0也可能仍在公共收尾。
- 夹爪的40/20/0/100°是动作代码里的固定角；③手动夹爪点动只改当前目标，不会修改下次状态机固定角。
- 抓取固定全场定位0°；放置/抓回/码垛使用视觉相对yaw纠到0。当前没有根据它更新全场定位偏置。
- 暂停不等于机构断电或取消已下发目标。等实际结构稳定，再用③点动；未冻结的运行状态不允许点动。

## 面板使用顺序

![面板使用UML](action_tuning_guide_20261120/panel_usage.png)

| 步骤 | 操作 |
| --- | --- |
| 1. 打开专用面板并连接 | pid_tuner/启动四状态机调参面板.bat；等参数表加载；确认“板上”数值及更新时间，不把源码初值当实测值 |
| 2. 选择调试方式 | 独立三件：视觉切对应区域／独立脚本，选抓取、放置、抓回或码垛；全流程：NX准备好后按屏幕或“启动全流程并发0x45”，不用预开放 |
| 3. 决定本次是否跳过逼近／暂停 | 正常调试：不勾“只调机构，跳过逼近”；默认不勾“到所选Case先暂停”；只调机构可跳过逼近，但仍需新的31／33及槽ID；要停某步就先选Case并勾暂停 |
| 4. 发起一次，不反复重启 | 独立三件：点对应三件按钮 → 复位完成 → 选动作 → 等视觉新帧/ID；全流程：45 → NX发21 → 跑点回39 → 进入本站状态机；不要再按独立三件 |
| 5. 看顶部Case、等待原因和视觉记录 | ①看动作、Case、完成数；⑤看原始视觉HEX、ID、帧龄、卡步原因；act_wait=1表示取/回盘前等料盘；先核查误差和等待条件 |
| 6. 需要调机械位置时，先确认暂停 | 请求当前Case暂停，或选下一步“到所选Case暂停”；确认act_step=hold_case且act_wait=0后，再到③点动／测距离；H后也可点动 |
| 7. 调整一组参数并应用回读 | ①调机构；②调底盘逼近；④调伸缩/升降PID；不要混用底盘vmax与机构转速；输入只改变草稿；点“应用并回读”后核查板上值。距离已下发不会自动重发 |
| 8. 继续原流程，或停止后重来 | 暂停中点“继续”仅取消Case冻结；要看新距离，让下次进入对应下发Case；需要重来：H → 复位 → 对应三件／45；运行中重复45不重置 |
| 9. 保存并确认是否真正固化 | 应用只改RAM；保存JSON可留档，加载JSON仍只是填输入框；源码按钮只保存本窗口已确认修改；看保存日志，再重编/烧录/回读。部分参数有限制 |


## 按钮与入口


| 按钮／选项 | 实际作用 | 条件／注意 |
| --- | --- | --- |
| 抓取／放置／抓回／码垛三件 | 先确认复位，再写mis_debug_action=1/2/4/3，最后mis_debug_visual_start=1。每件等新视觉帧与槽号；完成三槽停车。 | 对应视觉区域或独立脚本已准备好；这个按钮不替NX切脚本。 |
| 启动全流程并发0x45 | 板端统一入口准备完整视觉流程，清旧调试暂停，开放视觉与自动跑点，再通知NX。 | NX程序/模型准备好后按一次。运行中重复点击不重置；H后先人工复位。 |
| 本次只调机构，跳过逼近 | 仅在独立三件启动时写dbg_skip_align=1；绕过底盘视觉逼近。 | 仍需要有效新31/33与槽ID，不会凭空造坐标；全流程启动会清此标志。 |
| 到所选Case先暂停 | 启动时把所选步号写入hold_case；默认不勾。 | Case步号是四动作共享的；先选对动作和Case。 |
| 请求暂停当前Case／到所选Case暂停 | 仅请求冻结Case，不重启任务。 | 确认act_step=hold_case且act_wait=0；已下发目标仍会继续收敛。 |
| 继续（取消Case暂停） | hold_case=0，继续当前动作。 | 不重置件数；不会把已下发的机构距离自动重发。 |
| 停止H | 底盘停车、取消任务与状态机；机构闭环目标保留。 | H不是电机断电，也不保证机构立即停在按键瞬间的位置；看实际反馈。 |
| 复位进度（不启动） | 等待mis_reset清零并清Case暂停。 | 保留采点、边界和RAM调参；不等于重新标定机械零位。运行中先H。 |
| 返回只跑点模式 | 复位后设置mis_skip_vision=1、mis_auto_nav=0。 | 返回跑点专用面板选站、逐点放行；不启动机械动作。 |
| 应用并回读／应用本页改动 | 写入板上RAM，ACK后查询，核查回读值。 | 输入框不等于板上值；本页只应用当前页已改项。 |
| ③记录起点／将测量填入参数 | 用已回传的实际位置算差值或绝对位置，仅填草稿。 | 先在对应Case确认稳定，再记录、点动；随后到参数页应用。 |
| 保存已回读参数JSON／加载参数到输入框 | 保存已经回读的值；加载只放入草稿。 | JSON不写Flash，加载后仍需核对、应用并回读。 |
| 将本窗口已确认改动写回源码 | 仅保存此窗口成功应用且回读一致的白名单参数，自动备份原文件。 | 看下方保存限制；需重新编译烧录并回读。 |
| 手动0x39／0x43 | 只通知NX到站／本件完成。 | 不增加板端件数，不推进实际Case；不作为卡步的常规跳过按钮。 |
| 真实0x25／重发0x24 | 发送真实心跳／当前已接纳粗移的状态。 | 没有粗移记录时24不发；不能伪造READY或DONE。 |
| 视觉命令页0x23 | 软件注入一次真实粗移业务请求，参数填完再触发。 | 实际会动底盘；仅真实粗加工/暂存站视觉阶段接纳，独立三件不接纳。 |


## 公共调用与完整完成

![公共入口UML](action_tuning_guide_20261120/common_entry.png)

## 共享参数


| 共享范围 | 参数 | 说明 |
| --- | --- | --- |
| 抓取＋抓回 | grab_ext_pos_mm、grab_lift_top、grab_place_gim、grab_lift_pos_mm、grab_home_gim、claw_open_delay_ms | 改抓回回盘位置后，要复查抓取回盘。 |
| 放置＋码垛 | place_lift_top、place_pick_ext_mm、place_pick_down_mm、place_pick_gim、place_place_gim、place_ext_mm、place_down_mm、stack_open_delay_ms | 码垛独立部分主要是层高、终点和底盘逼近；取盘机构并非完全独立。 |
| 四动作共用 | tray_id1/2/3_deg、dbg_err、伸缩/升降PID与标定 | dbg_err单位是转子度数；不等于mm。 |
| 抓取＋抓回＋码垛 | servo_dir_x/y | 放置方向另用ring_dir_x/y。 |
| 放置＋抓回＋码垛 | servo_scale_stack | 抓取舵机倍率独立用grab_servo_scale。 |


## 抓取状态机

- 入口：抓取三件（0x33）；动作编号1。独立调试不需要采跑点，但正常逼近锁全场定位0°需要新鲜有效定位。
- 先调Case3伸出/下降能否抓住，再调Case7～11回盘位置，最后调Case2逼近速度。
- 抓取Case11直接张100°，直接跳Case13；没有执行Case12。
- 抓取平移PID按主循环离散累加；放置/抓回外环按dt积分/微分，同名I/D数值不能直接照抄。

![抓取UML](action_tuning_guide_20261120/grab_flow.png)

| Case | 实际动作／条件 | 直接相关参数 | 说明 |
| --- | --- | --- | --- |
| 1 记录原位，准备抓取 | 记录伸缩、升降当前转子角；夹爪张至40° | 无独立可调参数 | 原位只读：grab_ext_origin / grab_lift_origin |
| 2 视觉逼近＋全场定位锁0° | 0x33坐标对准相机目标，槽号须与本件一致；XY及全场定位航向到位，累计连续新帧 | servo_target_x、servo_target_y、servo_dead、servo_stable | 完整XY、轮速及航向参数见②；抓取不采用视觉yaw |
| 3 伸出并下降 | 相对伸出grab_ext_mm；同时相对下降grab_down_mm | grab_ext_mm、grab_down_mm |  |
| 4 等待伸缩与升降到位 | 两路转子角误差都小于dbg_err | dbg_err |  |
| 5 闭爪抓物 | 夹爪目标0°，转到Case6等闭爪 | 无独立可调参数 | 夹爪角为代码常量，不是本页可调参数 |
| 6 等待闭爪，再开始计时 | 软件夹爪角到位后记录延时起点 | claw_open_delay_ms | 延时在Case7判断 |
| 7 闭爪延时后，收回并抬升 | 等待claw_open_delay_ms；伸缩/升降分别到绝对回盘准备位置 | claw_open_delay_ms、grab_ext_pos_mm、grab_lift_top |  |
| 8 等料盘、收回与抬升，再转云台 | 公共入口先确认料盘软件角到位；伸缩/升降到位后，云台转向料盘 | grab_place_gim | 抓取／抓回共用；料盘槽角见tray_id1/2/3_deg |
| 9 等待云台，再降到料盘放料高度 | 云台软件角到位后，下发升降绝对高度 | grab_lift_pos_mm |  |
| 10 等待升降到位 | 升降到目标后进入Case11 | dbg_err |  |
| 11 直接张爪100°，开始计时 | 直接下发100°；不经过旧20°步骤；下一步直接是Case13 | claw_open_delay_ms | Case12已跳过，不是卡步 |
| 13 张爪及延时到位，回本轮原位 | 爪到100°且距下发命令已过延时；伸缩/升降回Case1记录的原位 | claw_open_delay_ms | 这里回grab_*_origin，不是固定绝对0 |
| 14 等待机构回原位，再回云台 | 伸缩/升降到位后，下发云台回位角 | grab_home_gim |  |
| 15 等待云台，进入公共完成确认 | 云台软件角到位后，grab_test=0；全机构到位后才发43并完整计件 | g3_resp_repeat | 抓取43在公共收尾后发送；默认只发1次 |


### ①机构步骤／回盘放料


伸出抓物 · Case3


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_ext_mm | 90 mm | 抓取Case3：从当时位置向外伸出这么多mm。 | 抓取 |
| grab_down_mm | 60 mm | 抓取Case3：实际执行升降相对位移=-本值。 | 抓取 |


抓到后收回并抬升 · Case7


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_ext_pos_mm | 17 mm | 抓取/抓回Case7。相对机构零位；收回后才允许云台转到料盘。 | 抓取、抓回 |
| grab_lift_top | 0 mm | 抓取/抓回Case7共用。相对升降零位，0mm为当前标定的顶部。 | 抓取、抓回 |
| claw_open_delay_ms | 50 ms | 抓取/抓回共用。闭爪后的等待和回盘张爪延时都用它；减小可能夹不稳。 | 抓取、抓回 |


先调这里：转向料盘并放料 · Case8～11


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_place_gim | 30 deg | 抓取/抓回共用。Case8下发，Case9等软件角到位；不是料盘槽角。 | 抓取、抓回 |
| grab_lift_pos_mm | -10 mm | 抓取/抓回Case9。填写相对机构零位的高度，例如-10mm；不是再下降10mm。 | 抓取、抓回 |


收尾回位 · Case13～15


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_home_gim | 185 deg | 抓取Case14、抓回Case14共用。软件命令角，不是底盘yaw。 | 抓取、抓回 |
| grab_servo_scale | 1.5  | 只在抓取动作生效；云台、料盘、夹爪的软件角度推进速度，不能保证舵机物理到位。 | 抓取 |


### ②逼近终点／响应


轮速内环：仅抓取逼近生效


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_sp_P | 8.3  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 抓取 |
| grab_sp_I | 0.25  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 抓取 |
| grab_sp_D | 0.38  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 抓取 |


XY视觉外环：控制逼近速度


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| servo_kp | 4  | servo_mode=0或2使用。增大后同样的位置误差会给出更大的速度。 | 抓取 |
| servo_ki | 0.001  | 只在servo_mode=2使用。过大会积累，先保持小值。 | 抓取 |
| servo_kd | 0.4  | 只在servo_mode=2使用。与P配合观察逼近抖动和响应。 | 抓取 |


XY目标与限速


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| servo_vmax | 100 mm/s | 最高速度 | 抓取 |
| servo_dead | 5 mm | 误差进入本值内才算到位。过小会长期停在逼近。单位mm。 | 抓取 |
| servo_stable | 5 帧 | 抓取要收到这么多个新的到位0x33帧才进入Case3；30帧/秒时5帧约0.17秒。 | 抓取 |
| servo_target_x | 12 mm | 抓取Case2，0x33相机系毫米值；误差=收到的X-本值。不是全场定位X。 | 抓取 |
| servo_target_y | -50 mm | 抓取Case2，0x33相机系毫米值；误差=收到的Y-本值。不是场地跑点Y。 | 抓取 |
| servo_mode | 2  | 0=纯P；1=开方；2=位置式PID。不同模式使用的增益不同。 | 抓取 |
| servo_ksqrt | 12  | 仅servo_mode=1使用；越大，远距离逼近越快。 | 抓取 |
| servo_isum | 8 mm | 抓取平移误差小于本值才累加积分，误差较大时清积分；当前抓取I/D按循环计算。 | 抓取 |
| servo_dir_x | 1  | X方向符号(反了改-1) | 抓取、抓回、码垛 |
| servo_dir_y | 1  | Y方向符号(反了改-1) | 抓取、抓回、码垛 |


全场定位航向：固定0度


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_yaw_P | 6  | 抓取全场定位锁0度航向P | 抓取 |
| grab_yaw_I | 0  | 抓取全场定位锁0度航向I | 抓取 |
| grab_yaw_D | 0  | 抓取全场定位锁0度航向D | 抓取 |
| grab_yaw_dead | 0.1  | 抓取航向死区度 | 抓取 |
| grab_yaw_max | 2  | 抓取转速上限rad每秒 | 抓取 |


<details><summary>可复制的Mermaid状态图源码</summary>

```mermaid
stateDiagram-v2
    direction TB
    [*] --> GrabStart
    state "等待有效视觉与槽ID" as GrabStart
    state "Case1 记录原位，准备抓取" as Grab1
    GrabStart --> Grab1
    state "Case2 视觉逼近＋全场定位锁0°" as Grab2
    Grab1 --> Grab2
    state "Case3 伸出并下降" as Grab3
    Grab2 --> Grab3
    state "Case4 等待伸缩与升降到位" as Grab4
    Grab3 --> Grab4
    state "Case5 闭爪抓物" as Grab5
    Grab4 --> Grab5
    state "Case6 等待闭爪，再开始计时" as Grab6
    Grab5 --> Grab6
    state "Case7 闭爪延时后，收回并抬升" as Grab7
    Grab6 --> Grab7
    state "Case8 等料盘、收回与抬升，再转云台" as Grab8
    Grab7 --> Grab8
    state "Case9 等待云台，再降到料盘放料高度" as Grab9
    Grab8 --> Grab9
    state "Case10 等待升降到位" as Grab10
    Grab9 --> Grab10
    state "Case11 直接张爪100°，开始计时" as Grab11
    Grab10 --> Grab11
    state "Case13 张爪及延时到位，回本轮原位" as Grab13
    Grab11 --> Grab13
    state "Case14 等待机构回原位，再回云台" as Grab14
    Grab13 --> Grab14
    state "Case15 等待云台，进入公共完成确认" as Grab15
    Grab14 --> Grab15
    Grab15 --> GrabTail
    state "公共完整收尾，再计件" as GrabTail
    GrabTail --> [*]
```
</details>


## 放置状态机

- 入口：放置三件（0x31）；动作编号2。ID是从车上取料的槽，不是地面环号。
- Case3与Case4各相对伸出place_pick_ext_mm一次；默认10+10=20mm。
- Case8伸缩到绝对place_ext_mm，升降则相对下降place_down_mm，两者含义不同。
- Case9机构连续到位满stack_open_delay_ms才张爪；Case10先发43，再回收。

![放置UML](action_tuning_guide_20261120/place_flow.png)

| Case | 实际动作／条件 | 直接相关参数 | 说明 |
| --- | --- | --- | --- |
| 1 视觉逼近地面圆环 | 0x31圆环误差坐标；相对视觉yaw纠偏；新鲜帧＋XY/yaw进入死区后放行 | place_tx、place_ty、ring_sv_dead | 完整轮速／XY／航向参数见②；视觉相对0°不等于场地0° |
| 2 正常选槽已完成；保留归位兜底 | 料盘在动作启动时已按视觉ID转动；进入Case3前由公共入口确认料盘到位 | 无独立可调参数 | 放置仅在未归位标志时才兜底回1槽；正常按视觉ID |
| 3 等料盘后，同时做取盘准备 | 升至最高、张爪100°；第一次相对伸出，云台转到料盘 | place_lift_top、place_pick_ext_mm、place_pick_gim | Case3的伸出量之后还会再执行一次 |
| 4 等四项到位，再伸出并下降 | 等伸缩、升降、夹爪和云台；第二次相对伸出，并相对下降取料 | place_pick_ext_mm、place_pick_down_mm | 10mm默认执行两次，共相对伸出20mm |
| 5 等待取料位置，再闭爪 | 伸缩/升降到位后，夹爪目标0° | dbg_err |  |
| 6 等待闭爪，再抬升 | 爪到位后升降升到绝对最高位置；这里没有另外增加50ms延时 | place_lift_top |  |
| 7 等待抬升，再转向地面 | 等伸缩/升降到位，再转云台 | place_place_gim |  |
| 8 等待云台，伸出并下降 | 伸缩到place_ext_mm绝对位置；相对下降place_down_mm | place_ext_mm、place_down_mm | 伸缩为绝对位置，下降为相对位移，不能混填 |
| 9 连续机构到位满延时，再张爪 | 伸缩/升降连续到位后计时；满stack_open_delay_ms才张爪40° | stack_open_delay_ms、dbg_err | 机构离开到位范围则重计时；与放置／码垛共用 |
| 10 张爪到位发43，同时回收 | 伸缩回绝对0，升降回place_lift_top；放置还会预转下一槽；下件仍按视觉ID选槽 | place_lift_top、tray_id1_deg、tray_id2_deg、tray_id3_deg | 43在机构回收完成之前发送 |
| 11 等待伸缩回0，再做公共收尾 | 伸缩到0后本状态机步号置0；公共入口继续等升降、云台、夹爪等到位 | dbg_err | 放置的下一槽预转不阻塞本件收尾 |


### ①机构步骤／回盘放料


从料盘取料 · Case3～6


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_pick_gim | 30 deg | 放置/码垛Case3共用；与抓取回盘角grab_place_gim是两个独立参数。 | 放置、码垛 |
| place_lift_top | 0 mm | 放置/码垛共用。Case3/6及收尾使用，单位mm。 | 放置、码垛 |
| place_pick_ext_mm | 10 mm | 放置/码垛Case3和Case4各执行一次！例如10mm会累计伸出两次，共20mm。 | 放置、码垛 |
| place_pick_down_mm | 10 mm | 放置/码垛Case4，填正数，实际执行相对下降。 | 放置、码垛 |


转向地面并放料 · Case7～10


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_place_gim | 185 deg | 放置/码垛Case7共用；Case8等软件角到位后才伸出下降。 | 放置、码垛 |
| place_ext_mm | 95 mm | 放置/码垛Case8共用。相对机构零位，不是从取盘位置再伸出本值。 | 放置、码垛 |
| place_down_mm | 140 mm | 放置Case8相对下降本值；码垛下降=max(0,本值-层高×层数)。 | 放置、码垛 |
| stack_open_delay_ms | 50 ms | 放置/码垛Case9共用，需伸缩/升降连续到位满本毫秒数才张爪。 | 放置、码垛 |


### ②逼近终点／响应


先调这里：放置逼近终点


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_tx | 0 mm | 放置Case1。视觉0x31已经是偏移误差；默认0mm保持原行为，底盘逼近到收到X≈本值。 | 放置 |
| place_ty | 0 mm | 放置Case1。默认0mm；偏前/偏后先小幅改这一项观察，不要同时改伸出量和视觉代码。 | 放置 |


轮速内环：仅放置逼近生效


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_sp_P | 8.3  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 放置 |
| place_sp_I | 0.25  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 放置 |
| place_sp_D | 0.38  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 放置 |


XY视觉外环：默认P=2，I=D=0


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_xy_P | 2  | 圆环逼近增益 | 放置 |
| place_xy_I | 0  | 放置XY外环I，默认0 | 放置 |
| place_xy_D | 0  | 放置XY外环D，默认0 | 放置 |


XY限速与到位条件


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_vmax | 100 mm/s | 圆环逼近限速 | 放置 |
| ring_sv_dead | 3 mm | 放置XY及有效yaw都进死区后立即放行；旧ring_sv_stable目前不用。 | 放置 |
| ring_dir_x | 1  | 只影响放置，取+1或-1；抓取/抓回/码垛的方向是servo_dir_x。 | 放置 |
| ring_dir_y | 1  | 只影响放置，取+1或-1；抓取/抓回/码垛的方向是servo_dir_y。 | 放置 |


视觉相对yaw外环


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_yaw_P | 5  | 放置视觉相对yaw外环P | 放置 |
| place_yaw_I | 0  | 放置视觉相对yaw外环I | 放置 |
| place_yaw_D | 0  | 放置视觉相对yaw外环D | 放置 |
| place_yaw_dead | 0.3 deg | 放置视觉相对yaw到位死区 | 放置 |
| place_yaw_max | 0.8 rad/s | 放置视觉yaw转速上限 | 放置 |
| place_yaw_limit | 45 deg | 放置视觉yaw有效范围，超出用全场定位锁航向 | 放置 |
| place_yaw_dir | -1  | 放置视觉yaw方向，反向改符号 | 放置 |


<details><summary>可复制的Mermaid状态图源码</summary>

```mermaid
stateDiagram-v2
    direction TB
    [*] --> PlaceStart
    state "等待有效视觉与槽ID" as PlaceStart
    state "Case1 视觉逼近地面圆环" as Place1
    PlaceStart --> Place1
    state "Case2 正常选槽已完成；保留归位兜底" as Place2
    Place1 --> Place2
    state "Case3 等料盘后，同时做取盘准备" as Place3
    Place2 --> Place3
    state "Case4 等四项到位，再伸出并下降" as Place4
    Place3 --> Place4
    state "Case5 等待取料位置，再闭爪" as Place5
    Place4 --> Place5
    state "Case6 等待闭爪，再抬升" as Place6
    Place5 --> Place6
    state "Case7 等待抬升，再转向地面" as Place7
    Place6 --> Place7
    state "Case8 等待云台，伸出并下降" as Place8
    Place7 --> Place8
    state "Case9 连续机构到位满延时，再张爪" as Place9
    Place8 --> Place9
    state "Case10 张爪到位发43，同时回收" as Place10
    Place9 --> Place10
    state "Case11 等待伸缩回0，再做公共收尾" as Place11
    Place10 --> Place11
    Place11 --> PlaceTail
    state "公共完整收尾，再计件" as PlaceTail
    PlaceTail --> [*]
```
</details>


## 抓回状态机

- 入口：抓回三件（0x33）；动作编号4。视觉ID1～3指定存料槽；ID0仅保留按空槽顺序兼容。
- Case3伸出/下降是抓回独立参数，Case7～9/14与抓取共用一批回盘参数。
- Case10直接跳12，没有Case11；Case13伸缩、升降固定回绝对0，不回抓取的记录原位。
- Case14不再等伸缩/升降，立即转云台，与回收并行；Case15发43后公共入口仍等完整尾段。

![抓回UML](action_tuning_guide_20261120/back_flow.png)

| Case | 实际动作／条件 | 直接相关参数 | 说明 |
| --- | --- | --- | --- |
| 1 准备抓回：张爪20° | 夹爪目标20°，进入Case2 | 无独立可调参数 |  |
| 2 视觉逼近待抓回物块 | 用0x33相机坐标逼近back_tx/ty；采用有效视觉相对yaw；无效时保持启动航向 | back_tx、back_ty、back_dead、back_yaw_dead | 完整XY、轮速与航向参数见②；不固定全场0° |
| 3 伸出并下降 | 相对伸出back_ext_mm；同时相对下降back_down_mm | back_ext_mm、back_down_mm |  |
| 4 等待伸缩与升降到位 | 两路转子角误差都小于dbg_err | dbg_err |  |
| 5 闭爪抓回物块 | 夹爪目标0°，转到Case6等闭爪 | 无独立可调参数 |  |
| 6 等待闭爪，再开始计时 | 软件夹爪角到位后记录延时起点 | claw_open_delay_ms | 延时在Case7判断 |
| 7 闭爪延时后，收回并抬升 | 使用抓取共用的回盘准备绝对位置 | claw_open_delay_ms、grab_ext_pos_mm、grab_lift_top |  |
| 8 等料盘、收回与抬升，再转云台 | 先确认料盘角到位，伸缩/升降到位；云台转向车上料盘 | grab_place_gim | 抓取／抓回共用 |
| 9 等待云台，再降到料盘放料高度 | 云台软件角到位后，下发升降绝对高度 | grab_lift_pos_mm |  |
| 10 等待升降，直接跳到Case12 | 升降到位后，back_st=12 | 无独立可调参数 | 抓回没有Case11，是实际步号设计 |
| 12 确认夹爪后直接张100°，开始计时 | 确认原闭爪目标软件到位；直接张爪100°，进入Case13 | claw_open_delay_ms |  |
| 13 张爪及延时到位，回绝对0 | 伸缩Out_Angle=0，升降Out_Angle=0 | claw_open_delay_ms | 抓回这里固定绝对0；与抓取回原位不同 |
| 14 立即让云台回位，动作并行 | 不再等伸缩/升降，立即下发云台角；云台回位与Case13机构回收重叠 | grab_home_gim |  |
| 15 云台到位先发43，再等公共收尾 | 云台到位：发送一次43，back_st=0；公共入口继续等伸缩/升降等机构到位 | 无独立可调参数 | 收到43不代表所有回收动作已经结束 |


### ①机构步骤／回盘放料


伸出抓回 · Case3


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| back_ext_mm | 95 mm | 抓回Case3：从当时位置相对伸出；回盘部分共用抓取的参数。 | 抓回 |
| back_down_mm | 140 mm | 抓回Case3实际执行负位移，即相对下降。 | 抓回 |


抓到后收回并抬升 · Case7


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_ext_pos_mm | 17 mm | 抓取/抓回Case7。相对机构零位；收回后才允许云台转到料盘。 | 抓取、抓回 |
| grab_lift_top | 0 mm | 抓取/抓回Case7共用。相对升降零位，0mm为当前标定的顶部。 | 抓取、抓回 |
| claw_open_delay_ms | 50 ms | 抓取/抓回共用。闭爪后的等待和回盘张爪延时都用它；减小可能夹不稳。 | 抓取、抓回 |


先调这里：转向料盘并放料 · Case8～11


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_place_gim | 30 deg | 抓取/抓回共用。Case8下发，Case9等软件角到位；不是料盘槽角。 | 抓取、抓回 |
| grab_lift_pos_mm | -10 mm | 抓取/抓回Case9。填写相对机构零位的高度，例如-10mm；不是再下降10mm。 | 抓取、抓回 |


收尾回位 · Case13～15


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| grab_home_gim | 185 deg | 抓取Case14、抓回Case14共用。软件命令角，不是底盘yaw。 | 抓取、抓回 |


### ②逼近终点／响应


轮速内环：仅抓回逼近生效


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| back_sp_P | 8.3  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 抓回 |
| back_sp_I | 0.25  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 抓回 |
| back_sp_D | 0.38  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 抓回 |


XY视觉外环：默认P=2，I=D=0


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| back_xy_P | 2 1/s | 抓回XY外环P：毫米误差转速度 | 抓回 |
| back_xy_I | 0  | 抓回XY外环I，默认0 | 抓回 |
| back_xy_D | 0  | 抓回XY外环D，默认0 | 抓回 |


XY目标、限速与到位条件


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| back_vmax | 100 mm/s | 抓回XY每轴速度上限 | 抓回 |
| back_dead | 2 mm | 抓回专用，单位mm；不要与抓取servo_dead混淆。 | 抓回 |
| back_tx | 12 mm | 抓回Case2，0x33相机系mm；误差=收到X-本值。 | 抓回 |
| back_ty | -50 mm | 抓回Case2，0x33相机系mm；误差=收到Y-本值。 | 抓回 |
| servo_dir_x | 1  | X方向符号(反了改-1) | 抓取、抓回、码垛 |
| servo_dir_y | 1  | Y方向符号(反了改-1) | 抓取、抓回、码垛 |


视觉相对yaw外环


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| back_yaw_P | 5  | 抓回视觉相对yaw外环P | 抓回 |
| back_yaw_I | 0  | 抓回视觉相对yaw外环I | 抓回 |
| back_yaw_D | 0  | 抓回视觉相对yaw外环D | 抓回 |
| back_yaw_dead | 0.3 deg | 抓回相对yaw死区(度) | 抓回 |
| back_yaw_max | 0.8 rad/s | 抓回视觉yaw转速上限 | 抓回 |
| back_yaw_limit | 45 deg | 抓回视觉yaw有效范围，超出用全场定位锁航向 | 抓回 |
| back_yaw_dir | -1  | 抓回视觉yaw方向，反向改符号 | 抓回 |


<details><summary>可复制的Mermaid状态图源码</summary>

```mermaid
stateDiagram-v2
    direction TB
    [*] --> BackStart
    state "等待有效视觉与槽ID" as BackStart
    state "Case1 准备抓回：张爪20°" as Back1
    BackStart --> Back1
    state "Case2 视觉逼近待抓回物块" as Back2
    Back1 --> Back2
    state "Case3 伸出并下降" as Back3
    Back2 --> Back3
    state "Case4 等待伸缩与升降到位" as Back4
    Back3 --> Back4
    state "Case5 闭爪抓回物块" as Back5
    Back4 --> Back5
    state "Case6 等待闭爪，再开始计时" as Back6
    Back5 --> Back6
    state "Case7 闭爪延时后，收回并抬升" as Back7
    Back6 --> Back7
    state "Case8 等料盘、收回与抬升，再转云台" as Back8
    Back7 --> Back8
    state "Case9 等待云台，再降到料盘放料高度" as Back9
    Back8 --> Back9
    state "Case10 等待升降，直接跳到Case12" as Back10
    Back9 --> Back10
    state "Case12 确认夹爪后直接张100°，开始计时" as Back12
    Back10 --> Back12
    state "Case13 张爪及延时到位，回绝对0" as Back13
    Back12 --> Back13
    state "Case14 立即让云台回位，动作并行" as Back14
    Back13 --> Back14
    state "Case15 云台到位先发43，再等公共收尾" as Back15
    Back14 --> Back15
    Back15 --> BackTail
    state "公共完整收尾，再计件" as BackTail
    BackTail --> [*]
```
</details>


## 码垛状态机

- 入口：码垛三件（0x33）；动作编号3。ID是本次取料车槽，目标底块由视觉选择。
- 取盘和转向地面部分与放置共用；单改码垛页上的place_*会同时改放置。
- stack_layer=0是地面高度，1才是第二层；下降=max(0,place_down_mm-stack_dz_mm×stack_layer)。当前140−66×1=74mm。
- 码垛的XY外环是stack_gain的P控制，未提供stack_xy_I/D；yaw用yaw_kp/dead/max/limit/dir。
- servo_dir_x/y也影响码垛，但此专用码垛页没有方向卡片；需要改时切到抓取或抓回的②页面。

![码垛UML](action_tuning_guide_20261120/stack_flow.png)

| Case | 实际动作／条件 | 直接相关参数 | 说明 |
| --- | --- | --- | --- |
| 1 视觉逼近码垛底块 | 0x33相机物块坐标；相对视觉yaw纠偏；新鲜帧＋XY/yaw进入死区后放行 | stack_tx、stack_ty、stack_dead | 完整轮速／XY／航向参数见②；视觉相对0°不等于场地0° |
| 2 料盘选槽已下发 | 料盘在动作启动时已按视觉ID转动；进入Case3前由公共入口确认料盘到位 | 无独立可调参数 | 放置仅在未归位标志时才兜底回1槽；正常按视觉ID |
| 3 等料盘后，同时做取盘准备 | 升至最高、张爪100°；第一次相对伸出，云台转到料盘 | place_lift_top、place_pick_ext_mm、place_pick_gim | Case3的伸出量之后还会再执行一次 |
| 4 等四项到位，再伸出并下降 | 等伸缩、升降、夹爪和云台；第二次相对伸出，并相对下降取料 | place_pick_ext_mm、place_pick_down_mm | 10mm默认执行两次，共相对伸出20mm |
| 5 等待取料位置，再闭爪 | 伸缩/升降到位后，夹爪目标0° | dbg_err |  |
| 6 等待闭爪，再抬升 | 爪到位后升降升到绝对最高位置；这里没有另外增加50ms延时 | place_lift_top |  |
| 7 等待抬升，再转向地面 | 等伸缩/升降到位，再转云台 | place_place_gim |  |
| 8 等待云台，伸出并下降 | 伸缩到place_ext_mm绝对位置；相对下降max(0,地面下降量−层高×层偏移) | place_ext_mm、place_down_mm、stack_dz_mm、stack_layer | 默认140−66×1=74mm；stack_layer=1是第二层 |
| 9 连续机构到位满延时，再张爪 | 伸缩/升降连续到位后计时；满stack_open_delay_ms才张爪40° | stack_open_delay_ms、dbg_err | 机构离开到位范围则重计时；与放置／码垛共用 |
| 10 张爪到位发43，同时回收 | 伸缩回绝对0，升降回place_lift_top；码垛此处不预转下一槽 | place_lift_top | 43在机构回收完成之前发送 |
| 11 等待伸缩回0，再做公共收尾 | 伸缩到0后本状态机步号置0；公共入口继续等升降、云台、夹爪等到位 | dbg_err | 全机构完整收尾后才释放本件并计件 |


### ①机构步骤／回盘放料


从料盘取料 · Case3～6


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_pick_gim | 30 deg | 放置/码垛Case3共用；与抓取回盘角grab_place_gim是两个独立参数。 | 放置、码垛 |
| place_lift_top | 0 mm | 放置/码垛共用。Case3/6及收尾使用，单位mm。 | 放置、码垛 |
| place_pick_ext_mm | 10 mm | 放置/码垛Case3和Case4各执行一次！例如10mm会累计伸出两次，共20mm。 | 放置、码垛 |
| place_pick_down_mm | 10 mm | 放置/码垛Case4，填正数，实际执行相对下降。 | 放置、码垛 |


转向地面并放料 · Case7～10


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| place_place_gim | 185 deg | 放置/码垛Case7共用；Case8等软件角到位后才伸出下降。 | 放置、码垛 |
| place_ext_mm | 95 mm | 放置/码垛Case8共用。相对机构零位，不是从取盘位置再伸出本值。 | 放置、码垛 |
| place_down_mm | 140 mm | 放置Case8相对下降本值；码垛下降=max(0,本值-层高×层数)。 | 放置、码垛 |
| stack_open_delay_ms | 50 ms | 放置/码垛Case9共用，需伸缩/升降连续到位满本毫秒数才张爪。 | 放置、码垛 |


码垛层高 · Case8


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| stack_layer | 1  | 0=按地面高度；1=第二层，下降量会减去stack_dz_mm。 | 码垛 |
| stack_dz_mm | 66 mm | 只影响码垛Case8，实际下降=max(0,place_down_mm-stack_dz_mm×stack_layer)。 | 码垛 |


### ②逼近终点／响应


轮速内环：沿用原整轮生效范围


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| stack_sp_P | 8.3  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 码垛 |
| stack_sp_I | 0.25  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 码垛 |
| stack_sp_D | 0.38  | 对应动作的四轮轮速内环。抓取/放置/抓回仅逼近步骤生效；码垛沿用整轮动作生效范围。 | 码垛 |


XY视觉外环：沿用原P控制


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| stack_gain | 2  | 码垛Case1专用，误差mm乘本值后成为平移速度。 | 码垛 |
| stack_vmax | 100 mm/s | 码垛逼近限速(专用) | 码垛 |
| stack_dead | 2 mm | 码垛专用，单位mm。 | 码垛 |
| stack_tx | 0 mm | 码垛Case1，0x33相机系mm；误差=收到X-本值。 | 码垛 |
| stack_ty | -50 mm | 码垛Case1，0x33相机系mm；误差=收到Y-本值。 | 码垛 |


视觉相对yaw：原共用参数现供码垛使用


| 参数名 | 源码初值 | 作用 | 影响动作 |
| --- | --- | --- | --- |
| yaw_kp | 5  | 0x31视觉yaw纠航向P(度->rad/s) | 码垛 |
| yaw_dead | 0.3 deg | yaw死区(度) | 码垛 |
| yaw_max | 0.8 rad/s | yaw旋转限幅 | 码垛 |
| yaw_limit | 45 deg | ／yaw／超过此值视为无效 | 码垛 |
| yaw_dir | -1  | yaw方向(转反了改-1) | 码垛 |


<details><summary>可复制的Mermaid状态图源码</summary>

```mermaid
stateDiagram-v2
    direction TB
    [*] --> StackStart
    state "等待有效视觉与槽ID" as StackStart
    state "Case1 视觉逼近码垛底块" as Stack1
    StackStart --> Stack1
    state "Case2 料盘选槽已下发" as Stack2
    Stack1 --> Stack2
    state "Case3 等料盘后，同时做取盘准备" as Stack3
    Stack2 --> Stack3
    state "Case4 等四项到位，再伸出并下降" as Stack4
    Stack3 --> Stack4
    state "Case5 等待取料位置，再闭爪" as Stack5
    Stack4 --> Stack5
    state "Case6 等待闭爪，再抬升" as Stack6
    Stack5 --> Stack6
    state "Case7 等待抬升，再转向地面" as Stack7
    Stack6 --> Stack7
    state "Case8 等待云台，伸出并下降" as Stack8
    Stack7 --> Stack8
    state "Case9 连续机构到位满延时，再张爪" as Stack9
    Stack8 --> Stack9
    state "Case10 张爪到位发43，同时回收" as Stack10
    Stack9 --> Stack10
    state "Case11 等待伸缩回0，再做公共收尾" as Stack11
    Stack10 --> Stack11
    Stack11 --> StackTail
    state "公共完整收尾，再计件" as StackTail
    StackTail --> [*]
```
</details>


## 四动作共用参数／机构PID


### 料盘选槽（四动作共享）


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| tray_id1_deg | 0 deg | 四动作共用。视觉ID是车载槽号，按此角度转盘；不是云台角。 |
| tray_id2_deg | 118 deg | 四动作共用。视觉ID是车载槽号，按此角度转盘；不是云台角。 |
| tray_id3_deg | 240 deg | 四动作共用。视觉ID是车载槽号，按此角度转盘；不是云台角。 |


### 到位误差与舵机响应


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| dbg_err | 20 转子度 | 四状态机共用，单位为电机转子度，不是mm。毫米容差≈本值×对应k的绝对值。 |
| servo_scale_stack | 1.5 x | 这三个动作共用；抓取单独用grab_servo_scale。不是电机转速上限。 |


### 伸缩速度环（输出电流指令）


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| ext_spd_P | 4  | 伸缩速度环P |
| ext_spd_I | 0.25  | 伸缩速度环I |
| ext_spd_D | 0.2  | 伸缩速度环D |
| ext_spd_LimitOut | 10000  | 伸缩速度环电流上限 |


### 伸缩位置环（输出转速）


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| ext_ang_P | 12  | 伸缩角度环P |
| ext_ang_I | 0.001  | 伸缩角度环I |
| ext_ang_D | 0.2  | 伸缩角度环D |
| ext_ang_LimitOut | 5000 rpm | 伸缩角度环速度上限 |


### 升降速度环（输出电流指令）


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| lift_spd_P | 4  | 升降速度环P |
| lift_spd_I | 0.25  | 升降速度环I |
| lift_spd_D | 0.3  | 升降速度环D |
| lift_spd_LimitOut | 12000  | 升降速度环电流上限 |


### 升降位置环（输出转速）


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| lift_ang_P | 18  | 升降角度环P |
| lift_ang_I | 0.001  | 升降角度环I |
| lift_ang_D | 0.2  | 升降角度环D |
| lift_ang_LimitOut | 2000 rpm | 升降角度环速度上限 |


### 机构标定


| 参数 | 源码初值 | 说明 |
| --- | --- | --- |
| ext_k | 0.0082418326 mm/deg | 每个电机转子度对应多少mm。修改会同时改变全部伸缩距离的换算。 |
| ext_dir | 1  | 只填+1或-1，与ext_k一起用于毫米换算。 |
| lift_k | 0.0082418326 mm/deg | 每个电机转子度对应多少mm。修改会同时改变全部升降距离的换算。 |
| lift_dir | 1  | 只填+1或-1；本面板升降正位移=上升，负位移=下降，仍需实车核查标定。 |
| dbg_err | 20 转子度 | 四状态机共用，单位为电机转子度，不是mm。毫米容差≈本值×对应k的绝对值。 |


## 卡步与调试顺序


| 表现 | 先看什么 | 判断要点 |
| --- | --- | --- |
| 按钮按了但动作没开始 | 看act_kind、mis_allowed、mis_wait，核查新的31/33、槽ID、帧龄。 | mis_debug_action=4只选择抓回；真正启动还要mis_debug_visual_start=1，按钮已代填。 |
| 在逼近阶段一直等 | 看收到XY与目标差、视觉帧龄、yaw、槽ID。抓取还看全场定位yaw与稳定新帧。 | servo_stable=5是5张新的到位视觉帧，不是5个5ms周期；0x33断流>500ms会停车。 |
| act_wait=1／等料盘 | 看tray_tar与tray_servo.Servo_angle、tray_err_now。 | 放置/码垛Case3前、抓取/抓回Case8前才等待；料盘角是软件命令角。 |
| 卡Case4／9／13等 | 对照该Case的伸缩、升降、云台、夹爪误差和剩余延时。 | ⑤视觉HEX/卡步记录比只盯act_step更完整；短暂Case可能在常规采样间跳过。 |
| 改了伸出距离，等待步里没有变化 | 看ext.Out_Angle/lift.Out_Angle目标是否已在前一步下发。 | 参数在下发Case读取；暂停在下一次下发前改，或H后重新开始，不要以为回读成功就会重发目标。 |
| 机构速度慢 | 看④位置环LimitOut（rpm）、实际转速与目标转速，再核对速度环输出/限流。 | servo_vmax/place_vmax/back_vmax/stack_vmax是底盘逼近速度，不是伸缩/升降转速。 |
| 怀疑升降失力 | 记录lift.Out_Current、lift.can_current、实际角度/目标角度、act_kind/Case、mis_stop。 | lift.Current发送后会清零，不能单凭它断言没有电流；Out_Current和CAN组帧值也不是电调实测电流。 |
| 收到43但车还不去下一站 | 看act_kind、机构误差、完整件数mis_count和下一站请求是否已缓存。 | 放置/码垛/抓回可先43后尾段，任务层完整收尾才计件、放行下一站。 |
| 断电后值变回去了 | 先确认是否只应用RAM、只保存JSON，或保存日志提示未唯一定位/未写入。 | 轮速初始化覆盖及源码按钮文件范围限制见保存章节。 |


## 参数保存的实际限制

- 应用并回读只改RAM。保存JSON是记录，加载JSON只是草稿，均不直接写板内Flash。
- 源码按钮搜索范围只有agv_actions.c、action_localization.c、mechanism_control.c；只处理本窗口成功应用并回读一致的调参项。
- servo_scale_stack在UpctrlTask.c，ext_k/lift_k/ext_dir/lift_dir在coord_tf.c，不在上述范围；需到对应源文件固化。日志提示未写入时不能当作成功。
- 四组*_sp_P/I/D在UpCtrlTask_Init会从PID_Get_RM2006_Speed_Pid重新赋值。即使声明初值被保存，开机仍可能被覆盖；真正固化需同时处理初始化赋值，不能只改声明。当前读取值8.3/0.25/0.38来自默认轮速PID。
- 本手册不替你修改这些初始化或保存逻辑；此处如实说明当前行为。重新编译烧录后务必以板端回读值核查。
- 旧的grab_retract_mm、grab_place_down_mm、p_loop、back_loop、g3_gate等不控制本版四动作；ring_sv_stable也不参与当前放置到位判定。不要拿它们调现流程。

## 推荐的现场调试起点


| 调什么 | 做法 |
| --- | --- |
| 先调抓回 | 视觉先运行抓回输出33。选抓回，Case3前暂停，③测伸出/下降量→①应用back_ext_mm/back_down_mm。再在Case8/9前暂停，调grab_place_gim/grab_lift_pos_mm。回盘参数与抓取共用。正常流程验证时取消跳过逼近及Case暂停。 |
| 再调抓取 | 先用①确认grab_ext_mm/grab_down_mm能夹住；调Case7～11回盘。②先校准servo_target_x/y和方向，再看servo_dead/stable、XY增益及servo_vmax；轮速PID与全场0°航向独立调。 |
| 放置取盘不准 | 先看Case3是否在等料盘，再核对place_pick_gim、place_lift_top和两次place_pick_ext_mm。Case4下降用place_pick_down_mm；别直接拿地面place_down_mm调取盘。 |
| 码垛高度不准 | 先核对层偏移stack_layer=1，再量stack_dz_mm。下降由place_down_mm−stack_dz_mm×stack_layer决定。不要只改层高而忘记place_down_mm与放置共用。 |


## 源码对照


| 文件 | SHA256 |
| --- | --- |
| USER/agv_actions.c | 2665fe35a51f2acb8c77fe7454e029fb1bb7f6984485228779c31b4b095235da |
| USER/action_localization.c | c5cf4f2fceefadd75ee6e82f368a00ec6919e9b28061aee7b10c37b8e0b819b4 |
| USER/UpctrlTask.c | 560d06d196ad0c87cc8f54e99bbf2bfb0edad9f00bb050a219afff398a6f2490 |
| USER/mechanism_control.c | 18f0aee0e6e19ffa7237202e80b66e06ee4d34c10785a987f118a65a7893437d |
| USER/coord_tf.c | f986a857efe810b1622f0371fbd6fbf700fd4be3e9bea041e33267d092331332 |
| USER/agv_mission.c | 514649bda4cdaf419643fdbe47d8fe384d7fe5d80f2175876c7f0f4a6f733c64 |
| USER/dbg_link.c | 79c082eb5d2e6658827bd00363a6ab600caf440b92f68941afcdf44ab59e52fc |
| pid_tuner/action_tuner.py | 6f00147c3f04a2a8f3dd3b97b748266b7cdc2ada4bac6f42fa8be6e11694f801 |
| pid_tuner/action_tuning_data.py | 0ba3b940e93a700a397aa7f4922755bb607819a67603266fd6d164ee4e792f58 |
| pid_tuner/agv_tuning_panel.py | be7533c96b8269b6a998af5c3b045ca47c82e3ff8e839c707a6195f34af9b137 |
