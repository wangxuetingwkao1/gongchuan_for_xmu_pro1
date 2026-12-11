# 眼在手上：最终代码逻辑与全部参数 UML

快照日期：2026-12-07。源码：桌面 `agv_stm32_eye_hand_v1`。代码先完成和验证，再生成本文件。

上位机负责路径规划；下位机不增加规划器。到站默认自动作业，`route_auto_work=0`切只跑点。旧通讯字段与帧长度保留，23粗移继续使用24反馈。

本索引覆盖实际参数表 **639项**，包含新功能及保留兼容项。源码初值不是板端实时值；原有表项可能受启停区配置覆盖。

[离线可视化与搜索](index.html) · [全部参数CSV](parameters.csv) · [全部参数JSON](parameters.json)

## 固定阈值（当前不能在面板独立调）

- 主循环5ms；视觉解析最多8帧/周期；定位失效500ms；机构反馈100ms、至少3帧。
- 机构到位：云台误差<0.6°，伸缩/升降<1.5mm，各轴转子速度<80rpm。
- 公共机构转移收缩17mm；原料底盘位置P=2、航向P=2、航向死区0.5°、限速0.7rad/s。
- 空爪毫米精定位拒绝|相对yaw|>30°；码垛偏航漂移阈值0.5°。
- 新路径终点至少5帧新定位；粗移≥3帧新定位并保持100ms；运动超时max(3s,距离/实际限速+2s)。
- 26重发500ms、28位姿40ms、29状态200ms、2B节点间隔10ms、25心跳500ms。
- 视觉控制时1秒无完整帧停车；面板持有控制权的只跑点可不依赖视觉心跳。

## 上下位机与功能层



```mermaid
flowchart TD
  nx["视觉上位机<br/>维护边表、障碍和规划；下发路径，不发送底层速度"]
  wire["USART3协议层<br/>vision_comm中断收帧 → 队列 → vision_cmd限额解析"]
  route["RouteExec路径/粗移调度<br/>0x21旧路线；0x36新路径；0x22搜索；0x23排队粗移"]
  eye["EyeStation四函数<br/>Grab / Place / Back / Stack；一个周期只有一方控制底盘"]
  loc["Loc统一定位<br/>Action或G431，互斥USART2；统一Loc_Get位姿"]
  arm["机构执行层<br/>CAN1升降5、伸缩6、云台7；夹爪和料盘PWM"]
  ui["USART1调试面板<br/>本地元数据；按ID回读，不请求完整Q表"]
  screen["UART4串口屏<br/>启动按钮沿用原4字节0x45；先准备视觉控制权"]
  nx -->|"观测/路径/请求"| wire
  wire -->|"导航与粗移"| route
  wire -->|"31/33/35缓存"| eye
  route -->|"空闲时运行 / 到站启动"| eye
  loc -->|"位姿"| route
  loc -->|"位姿"| eye
  eye -->|"反馈闭环"| arm
  ui -->|"参数/入口"| route
  ui -->|"参数/入口"| eye
  screen -->|"启动"| route
```

## 5ms主循环与唯一底盘控制权

Mech_Update在状态机前，因此新目标通常于下一周期执行。导航占用时拒绝排入手动动作，H/0x38急停不受控制权限制。

```mermaid
flowchart TD
  l1["应用底盘PID / 启停区配置<br/>AgvAction_ApplyBasePid；AgvRouteProfiles_Update"]
  l2["刷新定位和视觉<br/>Loc_Update；每周期最多解析8帧；处理串口屏按钮"]
  l3["机构闭环与调试链路<br/>Mech_Update先发送上周期目标；DbgLink_Update处理本轮输入"]
  l4["RouteExec_Update<br/>发布28/2A/2B、地图编辑、停机、粗移、路径执行"]
  l5["本周期是否占用底盘?<br/>路径/搜索/运行粗移占用；粗移仅排队时让机构继续收尾"]
  l6["EyeStation_Update<br/>仅上一步返回0才调用；解析eye_cmd并执行当前Case"]
  l7["回传与等待<br/>0x29状态、观察记录、原0x25心跳；delay_ms(5)"]
  l1 --> l2
  l2 --> l3
  l3 --> l4
  l4 --> l5
  l5 -->|"未占用"| l6
  l5 -->|"占用：跳过Eye"| l7
  l6 --> l7
  l7 -->|"下一周期"| l1
```

## 站内启动与停止条件



```mermaid
flowchart TD
  e0["eye_cmd=1<br/>eye_station=1~5；eye_batch=1~2；每次三件"]
  e1["准备和任务码<br/>setup_ready=1；task_valid=1；min_frames≥1；合法两轮数组"]
  e2["资源与定位<br/>无旧动作/跑点/相对运动；定位已清零并新鲜"]
  e3["三轴反馈<br/>5/6/7各至少3帧，帧龄≤100ms；云台机械零已建立"]
  e4["Begin初始化<br/>锁站号轮次；记录home位姿；清件数欠件；分槽；新job"]
  e5["逐周期执行<br/>停机/定位失效/机构离线/本步超时均检查"]
  e6["正常结束<br/>本组3件后active=0；放置可自动接抓回"]
  stop["停止与故障<br/>eye_cmd=2→250；故障→251；保持机构；复位eye_cmd=3"]
  e0 --> e1
  e1 -->|"通过"| e2
  e2 -->|"通过"| e3
  e3 -->|"通过"| e4
  e4 --> e5
  e5 -->|"三件结束"| e6
  e5 -->|"异常/停止"| stop
  stop -->|"人工复位后重启"| e0
```

## 原料抓取：动态直接跟随

无预测。新帧一次只修正一次；闭爪等待结束后不再跟随手中物块。眼在手上的爪心像点需实测，不保证是160/120。

```mermaid
flowchart TD
  G0["G0 高位准备<br/>净空转移到观察姿态；到位后张到100°并计时；料盘可预转"]
  G1["G1 首件记录圆心<br/>type6圆心有效→记录homeXY，计算向前限位；后两件跳过"]
  G2["G2 锁任务颜色<br/>新job/type1/当前色；连续min_frames个新帧可见"]
  G3["G3 边降边跟随<br/>到approach_lift；底盘横向+伸缩径向+限幅纵向"]
  G4["G4 窗口稳定<br/>有效新图像du/dv连续达标；不是要求物块静止"]
  G5["G5 下探继续跟随<br/>到contact_lift后清一次计数，再累计新帧窗口才闭爪"]
  G6["G6 闭爪仍跟随→抬起<br/>5°命令后等待close_ms与软件角；然后退出跟随并抬净空"]
  G7["G7 回盘放料+底盘回位<br/>公共取放流程张80°；与BaseAt(home)并行"]
  G8["G8 本件完成<br/>完成数+1；发一次43；未满3件回G0，否则结束"]
  G9["G9 丢失后回高位<br/>G3~5短丢停止修正和下探，长丢仅Z回高位换job重试"]
  GF["G6丢视觉 / 故障<br/>闭爪计时内失效报35停车；定位/机构错误同样保持"]
  GDONE["本站结束<br/>三件处理完成；退出本站，交回调度控制"]
  G0 -->|"第一件"| G1
  G0 -->|"圆心已记"| G2
  G1 -->|"圆心有效"| G2
  G2 -->|"连续可见"| G3
  G3 -->|"升降到位"| G4
  G4 -->|"窗口新帧达标"| G5
  G5 -->|"接触到位后新帧达标"| G6
  G6 -->|"闭爪等待+抬起完成"| G7
  G7 -->|"机构放料及底盘回位均结束"| G8
  G8 -->|"下一件"| G0
  G3 -->|"长丢失"| G9
  G5 -->|"长丢失"| G9
  G9 -->|"回高位"| G0
  G6 -->|"目标失效"| GF
  G8 -->|"第三件完成"| GDONE
```

## 放置 / 暂存平放：一次精定位后三次预设放置

station2用eye_place；station4用eye_temp。两套独立参数。其像素窗口/gain等结构槽位当前未读，精定位用eye_align_*，不会因改eye_place.gain_u而变化。

```mermaid
flowchart TD
  P0["P0 空爪精定位环2<br/>转移到观察姿态再张爪；新31经毫米误差闭环、相对yaw纠偏"]
  P1["P1 可选低位复对<br/>second_align=1才进；approach_lift，重新累计新31"]
  P2["P2 料盘取本件<br/>按任务码槽位；安全转移→伸/降到位→闭5°等待→抬起"]
  P3["P3 目标环放置<br/>按ring_yaw/ext[环号-1]；接触到位张80°等待→抬起"]
  P4["P4 完成 / 换件<br/>发一次43；未满3件回P2；第三件后可自动转抓回"]
  PDONE["放置结束 / 自动抓回<br/>三件完成，auto_back开启且station2才自动进入抓回"]
  P0 -->|"启用二次定位"| P1
  P0 -->|"一次定位达标"| P2
  P1 -->|"二次达标"| P2
  P2 -->|"取料与抬起完成"| P3
  P3 -->|"放料与抬起完成"| P4
  P4 -->|"下一件"| P2
  P4 -->|"第三件完成"| PDONE
```

## 抓回：横向转云台、径向伸缩，再仅Z取物



```mermaid
flowchart TD
  B0["B0 粗到当前环<br/>ring_yaw/ext和approach_lift；安全转移到位后张爪"]
  B1["B1 横向正对<br/>type3目标颜色；gain_u×du修云台，每新帧限max_step_deg"]
  B2["B2 径向对准<br/>gain_v×dv修伸缩；限max_step_mm与ext_min/max"]
  B3["B3 两轴复核<br/>横向出窗回B1，纵向出窗回B2；新帧稳定且机构静稳"]
  B4["B4 仅Z下探 / 闭爪 / 抬起<br/>锁已对准云台伸缩；实际接触到位才闭爪；等待后抬净空"]
  B5["B5 公共流程放回槽<br/>抬起、收缩、转云台、伸降到位、张爪等待、抬起"]
  B6["B6 完成 / 下一件<br/>成功发一次43；未满3件回B0"]
  BM["欠件分支<br/>B0~3超时且空爪：记missing位，跳件，不伪造43"]
  BDONE["本站结束<br/>三件处理完成；退出本站，交回调度控制"]
  B0 -->|"到位"| B1
  B1 -->|"u在窗"| B2
  B2 -->|"v在窗"| B3
  B3 -->|"u出窗"| B1
  B3 -->|"v出窗"| B2
  B3 -->|"连续新帧+三轴静稳"| B4
  B4 -->|"闭爪等待+抬起"| B5
  B5 -->|"放回完成"| B6
  B6 -->|"下一件"| B0
  B3 -->|"找料超时"| BM
  BM -->|"下一件"| B0
  B6 -->|"第三件完成"| BDONE
  BM -->|"第三件欠件"| BDONE
```

## 码垛：空爪示教与回放



```mermaid
flowchart TD
  S0["S0 空爪精对2号底块<br/>33毫米误差与相对yaw；观察高度实际用approach_lift"]
  S1["S1 三个底块逐个示教<br/>35 type4：先云台后伸缩复核；记实际yaw/ext与接触高度"]
  S2["S2 同色料盘取料<br/>根据首轮底块颜色找本轮槽；公共取料流程"]
  S3["S3 回放并完成放料<br/>公共流程包含回放、下降、张80°、等待和抬起"]
  S4["S4 完成过渡<br/>本Case仅切S5；物理张爪实际发生在S3公共流程"]
  S5["S5 本件完成<br/>发一次43；下件回S2；三件后退出"]
  SD["底盘偏移检测<br/>S2~S4：XY>teach_drift或yaw>0.5°，示教作废"]
  SR["尚未开始张爪<br/>若持料先放回原槽；随后S0重新精定位与示教"]
  SF["已经开始张爪<br/>报34并保持；不自动重放可能已放下的同一件"]
  SDONE["本站结束<br/>三件处理完成；退出本站，交回调度控制"]
  S0 -->|"精对达标"| S1
  S1 -->|"三组读数齐"| S2
  S2 -->|"抓牢抬起"| S3
  S3 -->|"放料抬起"| S4
  S4 --> S5
  S5 -->|"下一件"| S2
  S2 -->|"偏移"| SD
  S3 -->|"偏移"| SD
  SD -->|"release_started=0"| SR
  SD -->|"release_started=1"| SF
  SR -->|"空爪后"| S0
  S5 -->|"第三件完成"| SDONE
```

## 公共盘槽取放子状态机

料盘等待从ArmPreset_Start计时，并检查软件角。升降/伸缩/云台用真实编码器；夹爪和料盘没有真实角度反馈。空爪观察姿态转移沿用前四段顺序，不自动开合夹爪。

```mermaid
flowchart TD
  A0["子步0 抬至safe_lift<br/>三轴反馈有效；升降先到净空，低速判据80转子rpm"]
  A1["子步1 收缩至17mm<br/>升降已净空；实际伸缩到位才继续"]
  A2["子步2 转云台至目标yaw<br/>实际角误差<0.6°；不看PWM软件角；可同时等料盘"]
  A3["子步3 伸至目标ext<br/>云台已到位；伸缩误差<1.5mm且低速"]
  A4["子步4 降至目标lift<br/>三轴实际位置和速度均达标才发夹爪命令"]
  A5["子步5 夹爪行程等待<br/>取料闭5°/放料张80°；软件角到位且close/open_ms到时"]
  A6["子步6 抬净空并结束<br/>返回完成后上层才能43/换件；holding是软件判断"]
  A0 -->|"反馈到位"| A1
  A1 -->|"反馈到位"| A2
  A2 -->|"反馈到位/料盘等待"| A3
  A3 -->|"反馈到位"| A4
  A4 -->|"发开/合命令"| A5
  A5 -->|"等待完成"| A6
```

## 0x35像素闭环与新帧去重



```mermaid
flowchart TD
  V0["完整14B帧校验<br/>39 35 +10载荷+XOR+FF；相同图像可有物块和圆心两种帧"]
  V1["job / type / label匹配<br/>当前站已运行；物块匹配当前任务；圆心单独分流"]
  V2["seq与可见性<br/>各流独立去重；差值1~127；visible且未截边/未歧义；年龄≤frame_ms"]
  V3["计算高度对应爪心<br/>f=clamp((lift-approach)/(contact-approach),0,1)"]
  V4["计算du / dv<br/>目标像点按target→contact插值，再减当前u/v"]
  V5["每新帧修正一次<br/>抓取：底盘横向+伸缩；抓回/示教：云台横向+伸缩"]
  V6["新帧窗口累计<br/>du/dv都在窗口才累计；主循环重复同一帧不增加"]
  VL["不可用或丢失<br/>不拿旧坐标追目标；抓取短丢停车保持、长丢回高位"]
  V0 -->|"校验通过"| V1
  V1 -->|"任务匹配"| V2
  V2 -->|"有效可见"| V3
  V3 --> V4
  V4 --> V5
  V5 --> V6
  V2 -->|"重复/旧/无效"| VL
```

## 新增0x36路径执行，不在MCU规划

节点1~13是道路，14/15启停，16原料，17粗加工，18暂存。18节点初值全部未实测，不会盲跑。中间节点不启动状态机；最终16/17/18才按轮次启动。

```mermaid
flowchart TD
  N0["接收路径并检查<br/>path_id非0；count1~8；节点1~18且实测；控制权/停机/站内忙"]
  N1["快照路径 / 幂等<br/>同id同内容只回状态；同id不同内容拒绝；新id可替换旧路径"]
  N2["stage0 收纳机构<br/>净空→收缩→云台收纳→目标姿态；反馈就绪才走"]
  N3["stage1 先原地转路向<br/>由当前位置到下一节点算heading；不边规划边猜路"]
  N4["stage2 平移锁航向<br/>route_accel加速、末端减速；同向中间节点可半径通过"]
  N5["转弯 / 下一段<br/>转弯节点停准再转；同向节点保持行驶并回报2A经过"]
  N6["stage3 最终复核<br/>终点XY与规定yaw达标；至少5帧新定位；R点保留路向"]
  N7["到站通知与作业<br/>39+2A到达；auto_work=1进对应站，否则只停车"]
  NF["暂停 / 故障<br/>视觉控制时1s无完整帧、500ms定位失效、机构离线或超时停车"]
  N0 -->|"通过"| N1
  N1 -->|"新路径"| N2
  N2 -->|"收纳完成"| N3
  N3 -->|"角度达标"| N4
  N4 -->|"中间点"| N5
  N5 -->|"需转弯"| N3
  N5 -->|"同向直行"| N4
  N4 -->|"终点范围内"| N6
  N6 -->|"5新定位帧"| N7
  N4 -->|"异常/暂停"| NF
```

## 保留0x21旧区域路线与原过渡点

旧点XY顺序、启停区1/2实测表保留。新18节点表不自动覆盖旧表。下一站请求可提前排一条，机构未收尾不会进入下一站。

```mermaid
flowchart TD
  L0["0x45 启动视觉流程<br/>原43/45等4字节响应不改；交给视觉，清旧序列，等待21"]
  L1["扫码区 zone1<br/>旧点1；到站39；扫码点是否必须独立仍待讨论"]
  L2["第一轮原料 zone2<br/>旧点2；到站39，自动抓取三件"]
  L3["第一轮粗加工 zone3<br/>旧点3过渡→点4；39后放三件，再自动抓回"]
  L4["第一轮暂存 zone4<br/>旧点5；39后平放三件；轮次转2"]
  L5["第二轮原料 zone2<br/>旧点6；39后抓取三件"]
  L6["第二轮粗加工 zone3<br/>旧点7过渡→点8；39后放三件、抓回"]
  L7["第二轮暂存 zone4<br/>旧点9；39后示教并码垛三件"]
  L8["返回 zone0<br/>旧点10过渡→点11；仅终点发39"]
  LS["0x22 搜索<br/>仍是场地dx/dy、time_ds与保留字节；扫码或原料高位小步；完成39"]
  L0 -->|"21请求"| L1
  L1 -->|"21请求"| L2
  L2 -->|"作业完整结束后"| L3
  L3 -->|"完整结束后"| L4
  L4 --> L5
  L5 --> L6
  L6 --> L7
  L7 --> L8
  L1 -->|"找码"| LS
  L2 -->|"找料"| LS
```

## 原0x23/0x24：忙时排队，空窗执行

23只回24，不发39，不发43。排队等待不因忙超时直接FAILED。最多一条待执行请求；已有请求时不同新请求仍拒绝reason2。

```mermaid
flowchart TD
  C0["接收原0x23<br/>场地dx/dy int16、time_ds、request_id；字段全部不改"]
  C1["合法性 / 幂等<br/>粗加工只Y，暂存只X；同id重发状态，不叠加位移"]
  C2["24 WAIT_TAIL=1<br/>允许在取放主体忙时登记一条；继续原动作，等待空爪窗口"]
  C3["空爪收纳与定位等待<br/>无holding/preset；允许的等待Case；抬净空、收缩、保持云台"]
  C4["锁定一次场地目标<br/>target=开始时LocXY+dx/dy；按time_ds算速并受vmax限制"]
  C5["24 RUNNING=2<br/>本周期只粗移占底盘；站内状态机暂停，不覆盖速度"]
  C6["连续新定位确认<br/>误差≤dead、yaw达标、≥3新帧且保持100ms"]
  C7["24 DONE=3 / 重入视觉<br/>停车；刷新home、清示教和旧缓存、换job，从本件Case0恢复"]
  CX["其他终态<br/>4拒绝/5执行失败/6取消；换站或作业结束不执行残留请求"]
  C0 --> C1
  C1 -->|"接受"| C2
  C1 -->|"非法/冲突"| CX
  C2 -->|"空爪窗口"| C3
  C3 -->|"机构就绪+新定位"| C4
  C4 -->|"锁目标"| C5
  C5 -->|"进入死区"| C6
  C6 -->|"确认完成"| C7
  C2 -->|"换站/停止"| CX
  C5 -->|"定位失效/超时"| CX
```

## Action / G431统一定位与清零

软件清零不向Action/G431写内部零点。17B协议只是F407新增接收选择，尚未修改G431板端固件。

```mermaid
flowchart TD
  O0["停车切源<br/>loc_request=1 Action / 2 G431；两者同USART2且不共存"]
  O1["只初始化选中模块<br/>切换后清有效标志和零点；等待该源新完整帧"]
  O2["源解析与新鲜度<br/>Action后台原恢复逻辑；G431旧14B或新17B；帧龄≤500ms"]
  O3["软件清零 / 启停区对齐<br/>zero_cmd1当前为0；2按zone2_x/y/yaw建立软件变换"]
  O4["统一输出<br/>Loc_Get / Loc_GetYaw；镜像loc_x/y/yaw；各控制同一位姿"]
  O5["有效 / 无效回传<br/>0x28 25Hz；无效位清0；不把坏数据当有效障碍投影基准"]
  OF["定位失效处理<br/>新36停当前路径等上位机重发；旧21的Action接续仍等恢复续原段"]
  O0 -->|"允许切源"| O1
  O1 --> O2
  O2 -->|"收到数据后人工清零"| O3
  O3 --> O4
  O4 --> O5
  O4 -->|"失效"| OF
  O2 -->|"已清零后持续更新"| O4
```

## 面板操作和串口响应

参数和地图写入RAM；JSON导出用于跨电脑和重启后恢复，不等于Flash保存。夹爪软件角不是实测角；断开面板不自动让视觉丢线策略失效。

```mermaid
flowchart TD
  U0["打开新面板<br/>start.bat；读本地元数据；USART1 460800"]
  U1["连接 / 按ID读数<br/>P用于双向诊断；Q id仅回读当前页/监控，不拉完整参数表"]
  U2["校准 / 任务码<br/>定位源与零点；三轴反馈；像点/姿态；setup_ready/task_valid"]
  U3["选择作业 / 轮次<br/>按钮写station/batch/cmd=1；每次三件；H停止，复位再重启"]
  U4["跑点副面板<br/>切控制权、编辑/采点、复制旧点、JSON导入导出"]
  U5["先只跑点再自动作业<br/>取消auto_work只跑点；确认线路后再开启到站自动作业"]
  U6["实时核对<br/>Case/子步/时间/视觉seq与job/机构反馈/夹爪命令与软件角"]
  U0 --> U1
  U1 --> U2
  U2 -->|"独立动作"| U3
  U2 -->|"导航联调"| U4
  U4 --> U5
  U3 --> U6
  U5 --> U6
```

## 全量参数索引

预留字段已明确标为“预留未读”。特别是放置/平放的像素gain/window字段，目前实际精定位使用eye_align_*。

| ID | 参数 / 表达式 | 源码初值 | 权限 / 范围 | 关联Case | 说明 |
|---|---|---|---|---|---|
| 2000 | `mis_next` / `mis_next` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 下一跑点:写1执行,到点停下 |
| 2001 | `mis_reset` / `mis_reset` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 从头重置流程,不清物理定位 |
| 2002 | `mis_stop` / `mis_stop` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 停止流程:解除请用重置或重新选择站 |
| 2003 | `mis_auto_nav` / `mis_auto_nav` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 0手动逐点,1自动串点 |
| 2004 | `mis_debug_station` / `mis_debug_station` | 见源码或启停区配置 | RW 0…8 | 旧路线 / 原接口；并非全部用于新四状态机 | 调试站:1扫码2原料1 3粗1 4暂1 5原料2 6粗2 7码垛 8起点 |
| 2005 | `mis_debug_enter` / `mis_debug_enter` | 见源码或启停区配置 | RW 0…2 | 旧路线 / 原接口；并非全部用于新四状态机 | 1按路线进入所选站,2原地开放该站视觉 |
| 2006 | `mis_debug_action` / `mis_debug_action` | 见源码或启停区配置 | RW 0…4 | 旧路线 / 原接口；并非全部用于新四状态机 | 三件调试:1抓取2放置3码垛4抓回 |
| 2007 | `mis_debug_slot` / `mis_debug_slot` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 旧选槽项已停用，统一使用视觉ID |
| 2008 | `mis_debug_start` / `mis_debug_start` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 旧启动入口:写1同样启动视觉三件调试 |
| 2009 | `nav_edit_point` / `nav_edit_point` | 见源码或启停区配置 | RW 1…11 | 旧路线 / 原接口；并非全部用于新四状态机 | 1～11按行驶顺序；点3和7为原料过渡 |
| 2010 | `nav_edit_cmd` / `nav_edit_cmd` | 见源码或启停区配置 | RW 0…5 | 旧路线 / 原接口；并非全部用于新四状态机 | 1读2应用3采当前定位4取消实测确认 |
| 2011 | `nav_edit_x` / `nav_edit_x` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 编辑跑点X |
| 2012 | `nav_edit_y` / `nav_edit_y` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 编辑跑点Y |
| 2013 | `nav_edit_yaw` / `nav_edit_yaw` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 编辑跑点航向 |
| 2014 | `mis_nav_speed` / `mis_nav_speed` | 见源码或启停区配置 | RW 0.1f…3.402823466e38f | 旧路线 / 原接口；并非全部用于新四状态机 | 跑点平移限速，默认200 |
| 2015 | `mis_nav_turn_speed` / `mis_nav_turn_speed` | 见源码或启停区配置 | RW 0…3.402823466e38f | 旧路线 / 原接口；并非全部用于新四状态机 | 跑点转向限速，默认2.0（约115度/秒），0使用航向P输出 |
| 2016 | `mis_station` / `mis_station` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本站1..8 |
| 2017 | `mis_batch` / `mis_batch` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 批次1/2 |
| 2018 | `mis_phase` / `mis_phase` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 0等导航1跑点2视觉3结束4停止 |
| 2019 | `mis_zone` / `mis_zone` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本站区域号0..4 |
| 2020 | `mis_allowed` / `mis_allowed` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本站动作1抓2放3码4回 |
| 2021 | `mis_count` / `mis_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本站已完成单件数 |
| 2022 | `mis_wait` / `mis_wait` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 等待原因:见调试说明 |
| 2023 | `mis_pending_station` / `mis_pending_station` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 收到但待收尾的下一站 |
| 2024 | `mis_rx_code` / `mis_rx_code` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 最近收到的功能码(十进制) |
| 2025 | `mis_rx_zone` / `mis_rx_zone` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 最近收到的区域号 |
| 2026 | `mis_rx_slot` / `mis_rx_slot` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 最近视觉帧ID |
| 2027 | `mis_nav_point` / `mis_nav_point` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 正在或等待的跑点1～11 |
| 2028 | `mis_nav_running` / `mis_nav_running` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前点执行中 |
| 2029 | `act_kind` / `act_kind` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前动作1抓2放3码4回 |
| 2030 | `act_slot` / `act_slot` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本轮锁定车上槽位 |
| 2031 | `act_step` / `act_step` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本轮步骤 |
| 2032 | `act_wait` / `act_wait` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 逼近后取料/回盘前等待料盘，不阻止初始逼近 |
| 2033 | `mis_rx_count` / `mis_rx_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 已处理视觉/命令帧数 |
| 2034 | `mis_nav_rx_count` / `mis_nav_rx_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 收到导航帧数 |
| 2035 | `mis_nav_accept_count` / `mis_nav_accept_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 接受不同站导航数 |
| 2036 | `mis_duplicate_count` / `mis_duplicate_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 忽略重复导航数 |
| 2037 | `mis_reject_count` / `mis_reject_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 忽略或拒绝请求数 |
| 2038 | `mis_tx39_count` / `mis_tx39_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 已发送导航到位次数 |
| 2039 | `mis_vision_age_ms` / `mis_vision_age_ms` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 视觉帧龄ms |
| 2040 | `mis_loc_age_ms` / `mis_loc_age_ms` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 全场定位帧龄ms |
| 2041 | `act_done_count` / `act_done_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 机构收尾完成次数 |
| 2042 | `act_tx43_count` / `act_tx43_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 实际发送43次数 |
| 2043 | `vision_rx_queue_drops` / `vision_rx_queue_drops` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 视觉接收队列满丢帧数 |
| 2044 | `mis_rx_x` / `mis_rx_x` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 最近视觉X |
| 2045 | `mis_rx_y` / `mis_rx_y` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 最近视觉Y |
| 2046 | `mis_rx_yaw` / `mis_rx_yaw` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 最近视觉偏航 |
| 2047 | `mis_target_x` / `mis_target_x` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前跑点目标X |
| 2048 | `mis_target_y` / `mis_target_y` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前跑点目标Y |
| 2049 | `mis_target_yaw` / `mis_target_yaw` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前跑点目标航向 |
| 2100 | `mis_qr_valid` / `mis_qr_valid` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 任务码已解析且有效 |
| 2101 | `mis_qr_rx_count` / `mis_qr_rx_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 有效任务码接收次数 |
| 2102 | `dbg_skip_align` / `dbg_skip_align` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 仅台架:1跳过视觉逼近,0正常视觉 |
| 2200 | `test_send_resp` / `test_send_resp` | 见源码或启停区配置 | RW 0…6 | 旧路线 / 原接口；并非全部用于新四状态机 | 1发39，3发43，4启动全流程并发45，5发真实25，6重发24；自动清0 |
| 2201 | `manual_tx39_count` / `manual_tx39_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 手动39次数 |
| 2202 | `manual_tx43_count` / `manual_tx43_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 手动43次数 |
| 2203 | `nav_edit_kind` / `nav_edit_kind` | 见源码或启停区配置 | RW 0…0 | 旧路线 / 原接口；并非全部用于新四状态机 | 仅0目标，旧转向点已取消 |
| 2204 | `nav_edit_order` / `nav_edit_order` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 0先X后Y，1先Y后X |
| 2205 | `nav_edit_ready` / `nav_edit_ready` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 0目标停用，1目标启用 |
| 2206 | `nav_edit_result` / `nav_edit_result` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1成功2忙3参数错误4定位过期 |
| 2207 | `nav_edit_seq` / `nav_edit_seq` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 跑点编辑命令完成序号 |
| 2208 | `field_edit_index` / `field_edit_index` | 见源码或启停区配置 | RW 1…5 | 旧路线 / 原接口；并非全部用于新四状态机 | 1外边界2左上3右上4左下5右下 |
| 2209 | `field_edit_cmd` / `field_edit_cmd` | 见源码或启停区配置 | RW 0…3 | 旧路线 / 原接口；并非全部用于新四状态机 | 1读取2应用实测边界 |
| 2210 | `field_edit_ready` / `field_edit_ready` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 1中心安全线启用；默认是规则估算 |
| 2211 | `field_edit_x_min` / `field_edit_x_min` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 实测边界X最小mm |
| 2212 | `field_edit_x_max` / `field_edit_x_max` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 实测边界X最大mm |
| 2213 | `field_edit_y_min` / `field_edit_y_min` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 实测边界Y最小mm |
| 2214 | `field_edit_y_max` / `field_edit_y_max` | 见源码或启停区配置 | RW -50000…50000 | 旧路线 / 原接口；并非全部用于新四状态机 | 实测边界Y最大mm |
| 2215 | `field_edit_result` / `field_edit_result` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 地图编辑1成功2忙3参数错误 |
| 2216 | `field_edit_seq` / `field_edit_seq` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 地图编辑命令完成序号 |
| 2217 | `field_body_length_mm` / `field_body_length_mm` | 见源码或启停区配置 | RW 1…1000 | 旧路线 / 原接口；并非全部用于新四状态机 | 旧文件兼容，中心线算法不读取车长 |
| 2218 | `field_body_width_mm` / `field_body_width_mm` | 见源码或启停区配置 | RW 1…1000 | 旧路线 / 原接口；并非全部用于新四状态机 | 旧文件兼容，中心线算法不读取车宽 |
| 2219 | `field_margin_mm` / `field_margin_mm` | 见源码或启停区配置 | RW 0…200 | 旧路线 / 原接口；并非全部用于新四状态机 | 旧文件兼容，中心线算法不再次扩禁区 |
| 2220 | `field_edge_margin_mm` / `field_edge_margin_mm` | 见源码或启停区配置 | RW 0…200 | 旧路线 / 原接口；并非全部用于新四状态机 | 旧文件兼容，中心线算法不再扣外框 |
| 2221 | `field_lookahead_s` / `field_lookahead_s` | 见源码或启停区配置 | RW 0.05…2 | 旧路线 / 原接口；并非全部用于新四状态机 | 运动前瞻秒，包含控制与停车余量 |
| 2222 | `field_axes_confirmed` / `field_axes_confirmed` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 实测向上X减、向右Y增后确认 |
| 2223 | `field_guard_enabled` / `field_guard_enabled` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 1中心安全线保护（默认）；0调试关闭 |
| 2224 | `field_fault` / `field_fault` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1未标定2参数3场外4禁区5定位断流6轴改变重采 |
| 2225 | `field_hit` / `field_hit` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1场外2到5四禁区6定位参数 |
| 2226 | `field_clear_fault` / `field_clear_fault` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 清场地故障，不会自动启动运动 |
| 2227 | `nav_phase` / `nav_phase` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1第一轴2第二轴3复核XY和航向4到位 |
| 2228 | `nav_axis` / `nav_axis` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 0第一轴1第二轴 |
| 2229 | `nav_fault` / `nav_fault` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1点未启用2地图未就绪3路线穿界4参数错误 |
| 2230 | `grab_sp_P` / `grab_sp_P` | 见源码或启停区配置 | RW 0…2000 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取逼近四轮速度环P |
| 2231 | `grab_sp_I` / `grab_sp_I` | 见源码或启停区配置 | RW 0…200 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取逼近四轮速度环I |
| 2232 | `grab_sp_D` / `grab_sp_D` | 见源码或启停区配置 | RW 0…500 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取逼近四轮速度环D |
| 2233 | `grab_yaw_P` / `grab_yaw_P` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取全场定位锁0度航向P |
| 2234 | `grab_yaw_I` / `grab_yaw_I` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取全场定位锁0度航向I |
| 2235 | `grab_yaw_D` / `grab_yaw_D` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取全场定位锁0度航向D |
| 2236 | `grab_yaw_dead` / `grab_yaw_dead` | 见源码或启停区配置 | RW 0…10 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取航向死区度 |
| 2237 | `grab_yaw_max` / `grab_yaw_max` | 见源码或启停区配置 | RW 0.01…3 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取转速上限rad每秒 |
| 2238 | `grab_servo_scale` / `grab_servo_scale` | 见源码或启停区配置 | RW 0.1…5 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取料盘倍率，默认1.5 |
| 2239 | `act_elapsed_ms` / `act_elapsed_ms` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前或最近单件动作耗时ms |
| 2240 | `mis_debug_grabback` / `mis_debug_grabback` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 粗加工调试直接从抓回阶段开始 |
| 2241 | `mis_debug_visual_start` / `mis_debug_visual_start` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 写1启动所选动作三件，每件等视觉ID，完成三槽后停止 |
| 2242 | `field_local_debug` / `field_local_debug` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 原地视觉调试允许未采地图；跑点仍检查地图 |
| 2250 | `field_reverse_x` / `field_reverse_x` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 反转X显示与运动；改后旧采点全部失效 |
| 2251 | `field_reverse_y` / `field_reverse_y` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 反转Y显示与运动；改后旧采点全部失效 |
| 2300 | `place_sp_P` / `place_sp_P` | 见源码或启停区配置 | RW 0…2000 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置逼近专用四轮速度环P |
| 2301 | `place_sp_I` / `place_sp_I` | 见源码或启停区配置 | RW 0…200 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置逼近专用四轮速度环I |
| 2302 | `place_sp_D` / `place_sp_D` | 见源码或启停区配置 | RW 0…500 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置逼近专用四轮速度环D |
| 2303 | `place_xy_I` / `place_xy_I` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置XY外环I，默认0 |
| 2304 | `place_xy_D` / `place_xy_D` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置XY外环D，默认0 |
| 2305 | `place_yaw_P` / `place_yaw_P` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉相对yaw外环P |
| 2306 | `place_yaw_I` / `place_yaw_I` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉相对yaw外环I |
| 2307 | `place_yaw_D` / `place_yaw_D` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉相对yaw外环D |
| 2308 | `place_yaw_dead` / `place_yaw_dead` | 见源码或启停区配置 | RW 0…10 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉相对yaw到位死区 |
| 2309 | `place_yaw_max` / `place_yaw_max` | 见源码或启停区配置 | RW 0.01…3 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉yaw转速上限 |
| 2310 | `place_yaw_limit` / `place_yaw_limit` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉yaw有效范围，超出用全场定位锁航向 |
| 2311 | `place_yaw_dir` / `place_yaw_dir` | 见源码或启停区配置 | RW -1…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置视觉yaw方向，反向改符号 |
| 2312 | `back_sp_P` / `back_sp_P` | 见源码或启停区配置 | RW 0…2000 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回逼近专用四轮速度环P |
| 2313 | `back_sp_I` / `back_sp_I` | 见源码或启停区配置 | RW 0…200 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回逼近专用四轮速度环I |
| 2314 | `back_sp_D` / `back_sp_D` | 见源码或启停区配置 | RW 0…500 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回逼近专用四轮速度环D |
| 2315 | `back_xy_P` / `back_xy_P` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回XY外环P：毫米误差转速度 |
| 2316 | `back_xy_I` / `back_xy_I` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回XY外环I，默认0 |
| 2317 | `back_xy_D` / `back_xy_D` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回XY外环D，默认0 |
| 2318 | `back_vmax` / `back_vmax` | 见源码或启停区配置 | RW 0…300 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回XY每轴速度上限 |
| 2319 | `back_yaw_P` / `back_yaw_P` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回视觉相对yaw外环P |
| 2320 | `back_yaw_I` / `back_yaw_I` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回视觉相对yaw外环I |
| 2321 | `back_yaw_D` / `back_yaw_D` | 见源码或启停区配置 | RW 0…100 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回视觉相对yaw外环D |
| 2322 | `back_yaw_max` / `back_yaw_max` | 见源码或启停区配置 | RW 0.01…3 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回视觉yaw转速上限 |
| 2323 | `back_yaw_limit` / `back_yaw_limit` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回视觉yaw有效范围，超出用全场定位锁航向 |
| 2324 | `back_yaw_dir` / `back_yaw_dir` | 见源码或启停区配置 | RW -1…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回视觉yaw方向，反向改符号 |
| 2350 | `dbg_rx_bytes` / `dbg_rx_bytes` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 调试口实际收到的字节数，发送P时应增加 |
| 2351 | `dbg_rx_lines` / `dbg_rx_lines` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 调试口收到的完整命令行数 |
| 2352 | `dbg_rx_drops` / `dbg_rx_drops` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 接收队列满或命令行超长丢弃数 |
| 2353 | `dbg_rx_errors` / `dbg_rx_errors` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 调试口溢出/帧/噪声错误次数 |
| 2354 | `dbg_loop_count` / `dbg_loop_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 主循环累计次数，未握手也在DL诊断行回传 |
| 2355 | `dbg_ping_count` / `dbg_ping_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 主循环已处理的P次数，每次均发送ACK |
| 2362 | `agv_stop_cnt` / `agv_stop_cnt` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | AgvMission_Stop????(??:???????+1) |
| 2370 | `ext.can_current` / `s_ext_can_cur` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 伸缩CAN组帧电流指令，非电调实测 |
| 2371 | `lift.can_current` / `s_lift_can_cur` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 升降CAN组帧电流指令，非电调实测 |
| 2380 | `base_rel_dx` / `base_rel_dx` | 见源码或启停区配置 | RW -5000…5000 | 旧路线 / 原接口；并非全部用于新四状态机 | 底盘单测：场地X相对位移，向上正 |
| 2381 | `base_rel_dy` / `base_rel_dy` | 见源码或启停区配置 | RW -5000…5000 | 旧路线 / 原接口；并非全部用于新四状态机 | 底盘单测：场地Y相对位移，向左正 |
| 2382 | `base_rel_dyaw` / `base_rel_dyaw` | 见源码或启停区配置 | RW -180…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 底盘单测：相对转角，沿定位yaw正方向 |
| 2383 | `base_rel_speed` / `base_rel_speed` | 见源码或启停区配置 | RW 0.1f…3.402823466e38f | 旧路线 / 原接口；并非全部用于新四状态机 | 底盘单测平移限速，默认50 |
| 2384 | `base_rel_turn_speed` / `base_rel_turn_speed` | 见源码或启停区配置 | RW 0.01f…1.5f | 旧路线 / 原接口；并非全部用于新四状态机 | 底盘单测转向限速，默认0.4 |
| 2385 | `base_rel_timeout_s` / `base_rel_timeout_s` | 见源码或启停区配置 | RW 1…120 | 旧路线 / 原接口；并非全部用于新四状态机 | 底盘单测超时自动停车，默认20秒 |
| 2386 | `base_rel_unmapped` / `base_rel_unmapped` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 1允许未完成地图空地单测，限200mm/90度/50mm每秒 |
| 2387 | `base_rel_cmd` / `base_rel_cmd` | 见源码或启停区配置 | RW 0…2 | 旧路线 / 原接口；并非全部用于新四状态机 | 1锁定当前位姿加增量启动，2取消本单测；自动清0 |
| 2388 | `base_rel_state` / `base_rel_state` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 0待命1运行2完成3取消4任务占用5定位过期6地图7参数8超时9停止 |
| 2389 | `base_rel_active` / `base_rel_active` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 相对移动单测正在占用底盘 |
| 2390 | `base_rel_target_x` / `base_rel_target_x` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本次锁定的场地目标X |
| 2391 | `base_rel_target_y` / `base_rel_target_y` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本次锁定的场地目标Y |
| 2392 | `base_rel_target_yaw` / `base_rel_target_yaw` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本次锁定的目标航向 |
| 2393 | `route_snapshot_version` / `route_snapshot_version` | 运行量 / 见源码 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 整套路线快照N协议版本 |
| 2394 | `field_edge_tolerance_mm` / `field_edge_tolerance_mm` | 见源码或启停区配置 | RW 0…10 | 旧路线 / 原接口；并非全部用于新四状态机 | 仅外边界测量容差；禁区仍保留20mm余量 |
| 2395 | `route_config_estimated` / `route_config_estimated` | 运行量 / 见源码 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 1默认路线含估算值，仍需现场核对 |
| 2396 | `mis_skip_vision` / `mis_skip_vision` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 1跳过站点视觉/机械作业，手动逐点；0恢复视觉流程 |
| 2397 | `mis_search_state` / `mis_search_state` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 原料搜索0空闲1移动2到位3超时4拒绝5定位过期 |
| 2398 | `field_limit` / `field_limit` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 0正常1减速2拦截3仅提示冲突继续走 |
| 2399 | `nav_simple_version` / `nav_simple_version` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 2按实际顺序统一11个跑点 |
| 2400 | `field_center_mode` / `field_center_mode` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1外框和四禁区都使用中心安全线 |
| 2401 | `nav_yaw_P` / `nav_yaw_P` | 见源码或启停区配置 | RW 0.1…30 | 旧路线 / 原接口；并非全部用于新四状态机 | 跑点纠航向P，默认6；输出另转rad/s并限幅 |
| 2402 | `nav_yaw_error` / `nav_yaw_error` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 跑点目标减定位yaw，归一到正负180度 |
| 2403 | `field_warn_only` / `field_warn_only` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 1只提示冲突继续走（默认），0按边界拦截 |
| 2404 | `nav_stage` / `nav_stage` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1正在走原料过渡点3/7，其余0 |
| 2405 | `nav_conflict` / `nav_conflict` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前点整段几何冲突；提示模式不阻止行驶 |
| 2406 | `nav_conflict_hit` / `nav_conflict_hit` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 整段冲突1外框2至5四禁区 |
| 2407 | `nav_command_x` / `nav_command_x` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前实际执行的小段目标x |
| 2408 | `nav_command_y` / `nav_command_y` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前实际执行的小段目标y |
| 2409 | `nav_command_yaw` / `nav_command_yaw` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前实际执行的小段目标yaw |
| 2420 | `act_tray_next` / `act_tray_next` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1料盘正在为下一件预转，不阻塞本件收尾 |
| 2421 | `dbg_transport_bt04` / `dbg_transport_bt04` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1蓝牙115200，0USB460800；编译配置 |
| 2422 | `dbg_tx_bytes` / `dbg_tx_bytes` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 调试口实际发送字节数 |
| 2423 | `dbg_tx_skipped` / `dbg_tx_skipped` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 调试发送队满或记录过大跳过次数 |
| 2424 | `dbg_state_skipped` / `dbg_state_skipped` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 无线状态抽样合并条数 |
| 2425 | `dbg_event_skipped` / `dbg_event_skipped` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 无线视觉记录抽样合并条数，原视觉接收不受影响 |
| 2426 | `dbg_update_us` / `dbg_update_us` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本次调试任务CPU耗时，不等待UART |
| 2427 | `dbg_update_max_us` / `dbg_update_max_us` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 调试任务最大CPU耗时 |
| 2428 | `dbg_loop_gap_us` / `dbg_loop_gap_us` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 主任务两次进入调试入口的间隔 |
| 2429 | `dbg_loop_gap_max_us` / `dbg_loop_gap_max_us` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 主任务入口最大间隔，含其它控制及调度时间 |
| 2430 | `place_tx` / `place_tx` | 见源码或启停区配置 | RW -300…300 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置0x31目标X，相机系毫米；默认0保持原行为 |
| 2431 | `place_ty` / `place_ty` | 见源码或启停区配置 | RW -300…300 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置0x31目标Y，相机系毫米；默认0保持原行为 |
| 2480 | `mcu_heartbeat_state` / `mcu_heartbeat_state` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 0初始化1就绪2任务中3故障；不改变启动模式 |
| 2481 | `mcu_boot_id` / `mcu_boot_id` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本次启动编号，断电保存；任务复位不改变 |
| 2482 | `mcu_heartbeat_sequence` / `mcu_heartbeat_sequence` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 下一帧心跳序号，65535后回0 |
| 2483 | `mcu_boot_error` / `mcu_boot_error` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1启动编号Flash登记失败，不发送无效心跳 |
| 2484 | `mcu_heartbeat_tx_count` / `mcu_heartbeat_tx_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 本次上电心跳成功入发送队列次数 |
| 2485 | `vision_tx_queue_drops` / `vision_tx_queue_drops` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 视觉完整帧发送队满次数 |
| 2486 | `ring_shift_id` / `ring_shift_id` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 最近粗移请求号1至255，不是料盘槽号 |
| 2487 | `ring_shift_state` / `ring_shift_state` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 0无1已暂存等待2移动3完成5执行失败6取消；等待原因见2680 |
| 2488 | `ring_shift_reason` / `ring_shift_reason` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 粗移原因码，见VISION_RING_SHIFT_PROTOCOL.md |
| 2489 | `ring_shift_zone` / `ring_shift_zone` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 3粗加工4暂存；地面环号不在此字段 |
| 2490 | `ring_shift_target_x` / `ring_shift_target_x` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 接令后锁定的场地目标X，重复请求不累计 |
| 2491 | `ring_shift_target_y` / `ring_shift_target_y` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 接令后锁定的场地目标Y，重复请求不累计 |
| 2492 | `ring_shift_target_yaw` / `ring_shift_target_yaw` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 粗移开始时锁定的定位航向 |
| 2493 | `ring_shift_speed` / `ring_shift_speed` | 见源码或启停区配置 | RW 1…100 | C0 C1 C2 C3 C4 C5 C6 C7 CX | time_ds为0时的粗移速度，默认80 |
| 2494 | `ring_shift_vmax` / `ring_shift_vmax` | 见源码或启停区配置 | RW 1…200 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 粗移速度上限，默认100 |
| 2495 | `ring_shift_max_mm` / `ring_shift_max_mm` | 见源码或启停区配置 | RW 1…2000 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 单次粗移距离上限，默认600 |
| 2496 | `ring_shift_dead_mm` / `ring_shift_dead_mm` | 见源码或启停区配置 | RW 1…50 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 粗移到位误差，默认10；不改变视觉PID |
| 2497 | `ring_shift_queue_ms` / `ring_shift_queue_ms` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 旧参数兼容；忙时排队不再因等待超时失败 |
| 2498 | `ring_shift_reject_id` / `ring_shift_reject_id` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 最近被拒绝的粗移请求号，不覆盖正在执行请求 |
| 2499 | `ring_shift_reject_reason` / `ring_shift_reject_reason` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 最近拒绝原因；1区域2忙3参数7请求号冲突10未准备 |
| 2500 | `ring_shift_test_dx` / `ring_shift_test_dx` | 见源码或启停区配置 | RW -2000…2000 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 面板23测试：场地DeltaX，上负下正 |
| 2501 | `ring_shift_test_dy` / `ring_shift_test_dy` | 见源码或启停区配置 | RW -2000…2000 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 面板23测试：场地DeltaY，左负右正 |
| 2502 | `ring_shift_test_time` / `ring_shift_test_time` | 见源码或启停区配置 | RW 0…255 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 面板23测试：30为3秒，0使用默认速度 |
| 2503 | `ring_shift_test_id` / `ring_shift_test_id` | 见源码或启停区配置 | RW 1…255 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 面板23请求号，同号同参数重发不重复移动 |
| 2504 | `ring_shift_test_cmd` / `ring_shift_test_cmd` | 见源码或启停区配置 | RW 0…1 | C0 C1 C2 C3 C4 C5 C6 C7 CX | 写1注入一次23业务请求，自动清0；仍受站点/地图校验 |
| 2505 | `manual_send_state` / `manual_send_state` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 0无1入队2无粗移记录3无效命令4无启动编号5队列忙6启动被占用/停止拦截 |
| 2506 | `manual_tx45_count` / `manual_tx45_count` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 面板手动45通知发送次数，不含屏幕按键 |
| 2507 | `ring_shift_tx_count` / `ring_shift_tx_count` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 24粗移状态成功入发送队列次数 |
| 2630 | `grab_gimbal_wait_ms` / `gimbal_soft_wait_ms` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 旧参数名，统一修改gimbal_soft_wait_ms |
| 2631 | `stack_ext_mm` / `stack_ext_mm` | 见源码或启停区配置 | RW 0…450 | 旧路线 / 原接口；并非全部用于新四状态机 | 码垛Case8独立绝对伸出位置，按现场参数填写 |
| 2632 | `nav_turn_first` / `nav_turn_first` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 跑点1先转后走（默认），0边走边转；停车后切换 |
| 2633 | `nav_turning` / `nav_turning` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 1正在起步前原地转向，0平移或空闲 |
| 2640 | `nav_start_area` / `nav_start_area` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 当前启停区1或2，切换不清定位、不启动 |
| 2641 | `nav_area_request` / `nav_area_request` | 见源码或启停区配置 | RW 1…2 | 旧路线 / 原接口；并非全部用于新四状态机 | 选择待切换启停区，再写nav_area_cmd=1 |
| 2642 | `nav_area_cmd` / `nav_area_cmd` | 见源码或启停区配置 | RW 0…1 | 旧路线 / 原接口；并非全部用于新四状态机 | 写1申请停车切换，处理后自动清0 |
| 2643 | `nav_area_result` / `nav_area_result` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 切换结果1成功2任务占用3区域号错误 |
| 2644 | `nav_area_seq` / `nav_area_seq` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 启停区切换处理序号 |
| 2645 | `nav_start_area_boot` / `nav_start_area_boot` | 运行量 / 见源码 | RO | 旧路线 / 原接口；并非全部用于新四状态机 | 上电默认启停区，写回源码后重烧生效 |
| 2650 | `grab_claw_open` / `grab_claw_open` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取Case1准备张爪，默认30度 |
| 2651 | `grab_claw_close` / `grab_claw_close` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取：夹紧5度，独立参数 |
| 2652 | `grab_claw_release` / `grab_claw_release` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓取：放料张爪80度，独立参数 |
| 2653 | `place_claw_open` / `place_claw_open` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置Case3：空爪默认张80度，与云台转向料盘并行 |
| 2654 | `place_claw_close` / `place_claw_close` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置：夹紧5度，独立参数 |
| 2655 | `place_claw_release` / `place_claw_release` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 放置：放料张爪80度，独立参数 |
| 2656 | `stack_claw_open` / `stack_claw_open` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 码垛Case3：空爪默认张80度，与云台转向料盘并行 |
| 2657 | `stack_claw_close` / `stack_claw_close` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 码垛：夹紧5度，独立参数 |
| 2658 | `stack_claw_release` / `stack_claw_release` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 码垛：放料张爪80度，独立参数 |
| 2659 | `back_claw_open` / `back_claw_open` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回：取物前张爪30度，独立参数 |
| 2660 | `back_claw_close` / `back_claw_close` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回：夹紧5度，独立参数 |
| 2661 | `back_claw_release` / `back_claw_release` | 见源码或启停区配置 | RW 0…180 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回：放料张爪80度，独立参数 |
| 2662 | `gimbal_servo_scale` / `gimbal_servo_scale` | 见源码或启停区配置 | RW 0.1…3.402823466e38f | A0 A1 A2 A3 A4 A5 A6 | 云台独立响应倍率，默认5 |
| 2664 | `stack_pick_gim` / `stack_pick_gim` | 见源码或启停区配置 | RW 0…270 | 旧路线 / 原接口；并非全部用于新四状态机 | 码垛Case3独立云台取料角 |
| 2665 | `stack_place_gim` / `stack_place_gim` | 见源码或启停区配置 | RW 0…270 | 旧路线 / 原接口；并非全部用于新四状态机 | 码垛Case7独立云台放料角 |
| 2666 | `back_place_gim` / `back_place_gim` | 见源码或启停区配置 | RW 0…270 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回Case8独立云台回盘角 |
| 2667 | `back_home_gim` / `back_home_gim` | 见源码或启停区配置 | RW 0…270 | 旧路线 / 原接口；并非全部用于新四状态机 | 抓回Case14独立云台返回角 |
| 2680 | `ring_shift_wait_cause` / `ring_shift_wait_cause` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 0准备启动2等机构完成/收回4等新定位 |
| 2681 | `ring_shift_wait_ms` / `ring_shift_wait_ms` | 运行量 / 见源码 | RO | C0 C1 C2 C3 C4 C5 C6 C7 CX | 当前或最近一次粗移排队时长，等待不超时失败 |
| 2682 | `gimbal_soft_wait_ms` / `gimbal_soft_wait_ms` | 见源码或启停区配置 | RW 0…2000 | A0 A1 A2 A3 A4 A5 A6 | 四动作共用，云台软件角到位后补等，默认650ms |
| 2684 | `claw_servo_scale` / `claw_servo_scale` | 见源码或启停区配置 | RW 0.1…5 | 旧路线 / 原接口；并非全部用于新四状态机 | 夹爪独立倍率，默认1.5 |
| 2700 | `loc_recovery_state` / `action_recovery.state` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 0正常1等新定位2校验恢复帧3停车待核查 |
| 2701 | `loc_recovery_result` / `action_recovery.result` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 0等待1沿用原坐标2按归零对齐3位姿异常 |
| 2702 | `loc_recovery_count` / `action_recovery.count` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 普通跑点定位断流次数 |
| 2703 | `loc_lost_point` / `action_recovery.point` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流时跑点号 |
| 2704 | `loc_lost_phase` / `action_recovery.nav_phase` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流时导航阶段，5先转向，3到位复核 |
| 2705 | `loc_lost_axis` / `action_recovery.nav_axis` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流时路段：0第一轴1第二轴 |
| 2706 | `loc_lost_stage` / `action_recovery.nav_stage` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流时是否正在原料出发过渡点 |
| 2707 | `loc_gap_ms` / `action_recovery.gap_ms` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 最后有效帧至恢复确认序列第一帧的间隔 |
| 2708 | `loc_lost_x` / `action_recovery.lost.x` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流前的车体中心场地X |
| 2709 | `loc_lost_y` / `action_recovery.lost.y` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流前的车体中心场地Y |
| 2710 | `loc_lost_yaw` / `action_recovery.lost.yaw` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 断流前的场地航向 |
| 2711 | `loc_received_x` / `action_recovery.received.x` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 恢复帧车体中心X，续接前 |
| 2712 | `loc_received_y` / `action_recovery.received.y` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 恢复帧车体中心Y，续接前 |
| 2713 | `loc_received_yaw` / `action_recovery.received.yaw` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 恢复帧航向，续接前 |
| 2714 | `loc_resumed_x` / `action_recovery.resumed.x` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 放行续跑的车体中心场地X |
| 2715 | `loc_resumed_y` / `action_recovery.resumed.y` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 放行续跑的车体中心场地Y |
| 2716 | `loc_resumed_yaw` / `action_recovery.resumed.yaw` | 运行量 / 见源码 | RO | O0 O1 O2 O3 O4 O5 | 放行续跑的场地航向 |
| 2717 | `loc_recovery_clear` / `action_recovery_clear` | 见源码或启停区配置 | RW 0…1 | O0 O1 O2 O3 O4 O5 | H停住后重建Action原点，写1清续接变换和停车待核查状态 |
| 8000 | `eye_cmd` / `eye_cmd` | 0 | RW 0…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 入口：1启动本站三件，2停止，3复位 |
| 8001 | `eye_station` / `eye_station` | 1 | RW 1…5 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 1抓取2放置3抓回4平放5码垛；运行中锁定 |
| 8002 | `eye_batch` / `eye_batch` | 1 | RW 1…2 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 任务轮次1或2；运行中锁定 |
| 8003 | `eye_setup_ready` / `eye_setup_ready` | 0 | RW 0…1 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 已核对机械零位、方向与姿态后写1 |
| 8004 | `eye_task_valid` / `eye_task_valid` | 0 | RW 0…1 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 手填任务码后写1，扫码成功自动写1 |
| 8005 | `eye_auto_back` / `eye_auto_back` | 1 | RW 0…1 | P4 | 粗加工放三件完成后自动抓回 |
| 8006 | `eye_second_align` / `eye_second_align` | 0 | RW 0…1 | P0 P1 | 放置二次低位精定位 |
| 8007 | `eye_min_frames` / `eye_min_frames` | 3 | RW 1…20 | G2 G4 G5 P0 P1 B3 S0 S1 | 到位连续新图像帧数 |
| 8008 | `eye_active` / `eye_active` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_active |
| 8009 | `eye_step` / `eye_step` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_step |
| 8010 | `eye_substep` / `eye_substep` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_substep |
| 8011 | `eye_item` / `eye_item` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_item |
| 8012 | `eye_done` / `eye_done` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_done |
| 8013 | `eye_missing` / `eye_missing` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_missing |
| 8014 | `eye_error` / `eye_error` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_error |
| 8015 | `eye_wait` / `eye_wait` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_wait |
| 8016 | `eye_job` / `eye_job` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_job |
| 8017 | `eye_slot` / `eye_slot` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_slot |
| 8018 | `eye_label` / `eye_label` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_label |
| 8019 | `eye_ring` / `eye_ring` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_ring |
| 8020 | `eye_stable` / `eye_stable` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_stable |
| 8021 | `eye_teach_mask` / `eye_teach_mask` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_teach_mask |
| 8022 | `eye_state_ms` / `eye_state_ms` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_state_ms |
| 8023 | `eye_complete_count` / `eye_complete_count` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_complete_count |
| 8024 | `eye_rx_count` / `eye_rx_count` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rx_count |
| 8025 | `eye_rx_bad` / `eye_rx_bad` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rx_bad |
| 8026 | `eye_rx_old` / `eye_rx_old` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rx_old |
| 8027 | `eye_tx26_count` / `eye_tx26_count` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_tx26_count |
| 8028 | `eye_du` / `eye_du` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_du |
| 8029 | `eye_dv` / `eye_dv` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_dv |
| 8030 | `arm_yaw_now` / `arm_yaw_now` | 0 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_yaw_now |
| 8031 | `arm_ext_now` / `arm_ext_now` | 0 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_ext_now |
| 8032 | `arm_lift_now` / `arm_lift_now` | 0 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_lift_now |
| 8033 | `loc_request` / `loc_request` | 0 | RW 0…2 | O0 O1 O2 O3 O4 O5 | 1切Action，2切G431；两者同USART2 |
| 8034 | `loc_zero_cmd` / `loc_zero_cmd` | 0 | RW 0…2 | O0 O1 O2 O3 O4 O5 | 1启停区1清零，2启停区2坐标对齐 |
| 8035 | `loc_src` / `loc_src` | 0 | RO | O0 O1 O2 O3 O4 O5 | loc_src |
| 8036 | `loc_valid` / `loc_valid` | 0 | RO | O0 O1 O2 O3 O4 O5 | loc_valid |
| 8037 | `loc_zeroed` / `loc_zeroed` | 0 | RO | O0 O1 O2 O3 O4 O5 | loc_zeroed |
| 8038 | `loc_result` / `loc_result` | 0 | RO | O0 O1 O2 O3 O4 O5 | loc_result |
| 8039 | `arm_feedback_ok` / `arm_feedback_ok` | 0 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_feedback_ok |
| 8040 | `arm_zeroed` / `arm_zeroed` | 0 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_zeroed |
| 8041 | `g431_status` / `g431_status` | 0 | RO | O0 O1 O2 O3 O4 O5 | g431_status |
| 8042 | `g431_rx_format` / `g431_rx_format` | 0 | RW 0…1 | O0 O1 O2 O3 O4 O5 | 0旧14B大端弧度，1新17B小端度；切源前选 |
| 8043 | `loc_age_ms` / `loc_age_ms` | 0xffffffffU | RO | O0 O1 O2 O3 O4 O5 | loc_age_ms |
| 8044 | `g431_rx_count` / `g431_rx_count` | 0 | RO | O0 O1 O2 O3 O4 O5 | g431_rx_count |
| 8045 | `g431_bad_frames` / `g431_bad_frames` | 0 | RO | O0 O1 O2 O3 O4 O5 | g431_bad_frames |
| 8046 | `zone2_x` / `zone2_x` | 0 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | zone2_x |
| 8047 | `zone2_y` / `zone2_y` | 0 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | zone2_y |
| 8048 | `zone2_yaw` / `zone2_yaw` | 0 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | zone2_yaw |
| 8049 | `g431_dir_x` / `g431_dir_x` | 1 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | g431_dir_x |
| 8050 | `g431_dir_y` / `g431_dir_y` | 1 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | g431_dir_y |
| 8051 | `g431_yaw_dir` / `g431_yaw_dir` | 1 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | g431_yaw_dir |
| 8052 | `g431_yaw_off` / `g431_yaw_off` | 0 | RW -100000…100000 | O0 O1 O2 O3 O4 O5 | g431_yaw_off |
| 8053 | `eye_open_deg` / `eye_open_deg` | 100 | RW 0…100 | G0 P0 P1 B0 S0 | eye_open_deg |
| 8054 | `eye_close_deg` / `eye_close_deg` | 5 | RW 0…100 | G6 P2 B4 S2 | eye_close_deg |
| 8055 | `eye_release_deg` / `eye_release_deg` | 80 | RW 0…100 | G7 P3 B5 S3 | eye_release_deg |
| 8056 | `eye_claw_close_ms` / `eye_claw_close_ms` | 300 | RW 50…3000 | G6 P2 B4 S2 | eye_claw_close_ms |
| 8057 | `eye_claw_open_ms` / `eye_claw_open_ms` | 250 | RW 50…3000 | G0 G7 P0 P3 B0 B5 S0 S3 | eye_claw_open_ms |
| 8058 | `eye_tray_ms` / `eye_tray_ms` | 350 | RW 50…3000 | G7 P2 B5 S1 S2 S3 | eye_tray_ms |
| 8059 | `eye_timeout_ms` / `eye_timeout_ms` | 12000 | RW 500…60000 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_timeout_ms |
| 8060 | `eye_lost_ms` / `eye_lost_ms` | 500 | RW 50…3000 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_lost_ms |
| 8061 | `eye_frame_ms` / `eye_frame_ms` | 150 | RW 30…500 | V2 G2 G3 G4 G5 G6 B1 B2 B3 P0 P1 S0 S1 | eye_frame_ms |
| 8062 | `eye_grab_lateral_max` / `eye_grab_lateral_max` | 110 | RW 0…300 | G2 G3 G4 G5 G6 | eye_grab_lateral_max |
| 8063 | `eye_grab_back_max` / `eye_grab_back_max` | 130 | RW 0…300 | G2 G3 G4 G5 G6 | eye_grab_back_max |
| 8064 | `eye_grab_forward_max` / `eye_grab_forward_max` | 130 | RW 0…300 | G2 G3 G4 G5 G6 | eye_grab_forward_max |
| 8065 | `eye_ext_min` / `eye_ext_min` | 0 | RW 0…300 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_ext_min |
| 8066 | `eye_ext_max` / `eye_ext_max` | 200 | RW 1…300 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_ext_max |
| 8067 | `eye_ext_margin` / `eye_ext_margin` | 15 | RW 0…50 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_ext_margin |
| 8068 | `eye_base_feed_speed` / `eye_base_feed_speed` | 20 | RW 1…100 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_base_feed_speed |
| 8069 | `eye_circle_stop_v` / `eye_circle_stop_v` | 120 | RW 0…239 | G1 | eye_circle_stop_v |
| 8070 | `eye_circle_mm_px` / `eye_circle_mm_px` | 1 | RW 0.01…10 | G1 | eye_circle_mm_px |
| 8071 | `eye_circle_margin` / `eye_circle_margin` | 10 | RW 0…100 | G1 | eye_circle_margin |
| 8072 | `eye_base_hold_speed` / `eye_base_hold_speed` | 40 | RW 1…300 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_base_hold_speed |
| 8073 | `eye_base_dead` / `eye_base_dead` | 1.5f | RW 0.2…10 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_base_dead |
| 8074 | `eye_teach_drift` / `eye_teach_drift` | 3 | RW 1…30 | S2 S3 S4 | eye_teach_drift |
| 8075 | `eye_align_x` / `eye_align_x` | 0 | RW -300…300 | P0 P1 S0 | eye_align_x |
| 8076 | `eye_align_y` / `eye_align_y` | 0 | RW -300…300 | P0 P1 S0 | eye_align_y |
| 8077 | `eye_align_dead` / `eye_align_dead` | 3 | RW 0.5…20 | P0 P1 S0 | eye_align_dead |
| 8078 | `eye_align_yaw_dead` / `eye_align_yaw_dead` | 1 | RW 0.1…10 | P0 P1 S0 | eye_align_yaw_dead |
| 8079 | `eye_align_gain` / `eye_align_gain` | 0.6f | RW -5…5 | P0 P1 S0 | eye_align_gain |
| 8080 | `eye_align_yaw_gain` / `eye_align_yaw_gain` | 2 | RW -10…10 | P0 P1 S0 | eye_align_yaw_gain |
| 8081 | `arm_yaw_ratio` / `arm_yaw_ratio` | 36.0f | RW 1…100 | A0 A1 A2 A3 A4 A5 A6 | arm_yaw_ratio |
| 8082 | `arm_yaw_dir` / `arm_yaw_dir` | 1.0f | RW -1…1 | A0 A1 A2 A3 A4 A5 A6 | arm_yaw_dir |
| 8083 | `arm_yaw_min` / `arm_yaw_min` | -175.0f | RW -175…0 | A0 A1 A2 A3 A4 A5 A6 | arm_yaw_min |
| 8084 | `arm_yaw_max` / `arm_yaw_max` | 175.0f | RW 0…175 | A0 A1 A2 A3 A4 A5 A6 | arm_yaw_max |
| 8085 | `eye_colors_1_1` / `eye_colors[0][0]` | 1（任务码覆盖） | RW 1…6 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_colors_1_1 |
| 8086 | `eye_rings_1_1` / `eye_rings[0][0]` | 1（任务码覆盖） | RW 1…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rings_1_1 |
| 8087 | `eye_colors_1_2` / `eye_colors[0][1]` | 2（任务码覆盖） | RW 1…6 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_colors_1_2 |
| 8088 | `eye_rings_1_2` / `eye_rings[0][1]` | 2（任务码覆盖） | RW 1…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rings_1_2 |
| 8089 | `eye_colors_1_3` / `eye_colors[0][2]` | 3（任务码覆盖） | RW 1…6 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_colors_1_3 |
| 8090 | `eye_rings_1_3` / `eye_rings[0][2]` | 3（任务码覆盖） | RW 1…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rings_1_3 |
| 8091 | `eye_colors_2_1` / `eye_colors[1][0]` | 1（任务码覆盖） | RW 1…6 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_colors_2_1 |
| 8092 | `eye_rings_2_1` / `eye_rings[1][0]` | 1（任务码覆盖） | RW 1…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rings_2_1 |
| 8093 | `eye_colors_2_2` / `eye_colors[1][1]` | 2（任务码覆盖） | RW 1…6 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_colors_2_2 |
| 8094 | `eye_rings_2_2` / `eye_rings[1][1]` | 2（任务码覆盖） | RW 1…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rings_2_2 |
| 8095 | `eye_colors_2_3` / `eye_colors[1][2]` | 3（任务码覆盖） | RW 1…6 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_colors_2_3 |
| 8096 | `eye_rings_2_3` / `eye_rings[1][2]` | 3（任务码覆盖） | RW 1…3 | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | eye_rings_2_3 |
| 8097 | `eye_grab_observe_lift` / `eye_grab.observe_lift` | 0 | RW -300…300 | G0 G9 | eye_grab_observe_lift |
| 8098 | `eye_grab_approach_lift` / `eye_grab.approach_lift` | -60 | RW -300…300 | G3 G4 | eye_grab_approach_lift |
| 8099 | `eye_grab_contact_lift` / `eye_grab.contact_lift` | -110 | RW -300…300 | G5 G6 | eye_grab_contact_lift |
| 8100 | `eye_grab_safe_lift` / `eye_grab.safe_lift` | 0 | RW -300…300 | G0 G6 G7 | eye_grab_safe_lift |
| 8101 | `eye_grab_observe_ext` / `eye_grab.observe_ext` | 100 | RW -300…300 | G0 | eye_grab_observe_ext |
| 8102 | `eye_grab_target_u` / `eye_grab.target_u` | 160 | RW -300…300 | G2 G3 G4 G5 G6 | eye_grab_target_u |
| 8103 | `eye_grab_target_v` / `eye_grab.target_v` | 120 | RW -300…300 | G2 G3 G4 G5 G6 | eye_grab_target_v |
| 8104 | `eye_grab_contact_u` / `eye_grab.contact_u` | 160 | RW -300…300 | G2 G3 G4 G5 G6 | eye_grab_contact_u |
| 8105 | `eye_grab_contact_v` / `eye_grab.contact_v` | 120 | RW -300…300 | G2 G3 G4 G5 G6 | eye_grab_contact_v |
| 8106 | `eye_grab_window_u` / `eye_grab.window_u` | 5 | RW 0.1…30 | G2 G3 G4 G5 G6 | eye_grab_window_u |
| 8107 | `eye_grab_window_v` / `eye_grab.window_v` | 5 | RW 0.1…30 | G2 G3 G4 G5 G6 | eye_grab_window_v |
| 8108 | `eye_grab_gain_u` / `eye_grab.gain_u` | 0.15f | RW -5…5 | G2 G3 G4 G5 G6 | eye_grab_gain_u |
| 8109 | `eye_grab_gain_v` / `eye_grab.gain_v` | 0.15f | RW -5…5 | G2 G3 G4 G5 G6 | eye_grab_gain_v |
| 8110 | `eye_grab_max_step_mm` / `eye_grab.max_step_mm` | 4 | RW 0.1…30 | G2 G3 G4 G5 G6 | eye_grab_max_step_mm |
| 8111 | `eye_grab_max_step_deg` / `eye_grab.max_step_deg` | 1 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_grab_max_step_deg |
| 8112 | `eye_grab_ring_yaw_1` / `eye_grab.ring_yaw[0]` | 0 | RW -170…170 | 未使用 | 预留：当前状态机未读取；eye_grab_ring_yaw_1 |
| 8113 | `eye_grab_ring_ext_1` / `eye_grab.ring_ext[0]` | 100 | RW 0…250 | 未使用 | 预留：当前状态机未读取；eye_grab_ring_ext_1 |
| 8114 | `eye_grab_ring_yaw_2` / `eye_grab.ring_yaw[1]` | 0 | RW -170…170 | 未使用 | 预留：当前状态机未读取；eye_grab_ring_yaw_2 |
| 8115 | `eye_grab_ring_ext_2` / `eye_grab.ring_ext[1]` | 100 | RW 0…250 | 未使用 | 预留：当前状态机未读取；eye_grab_ring_ext_2 |
| 8116 | `eye_grab_ring_yaw_3` / `eye_grab.ring_yaw[2]` | 0 | RW -170…170 | 未使用 | 预留：当前状态机未读取；eye_grab_ring_yaw_3 |
| 8117 | `eye_grab_ring_ext_3` / `eye_grab.ring_ext[2]` | 100 | RW 0…250 | 未使用 | 预留：当前状态机未读取；eye_grab_ring_ext_3 |
| 8118 | `eye_place_observe_lift` / `eye_place.observe_lift` | 0 | RW -300…300 | P0 P1 | eye_place_observe_lift |
| 8119 | `eye_place_approach_lift` / `eye_place.approach_lift` | -20 | RW -300…300 | P1 | eye_place_approach_lift |
| 8120 | `eye_place_contact_lift` / `eye_place.contact_lift` | -140 | RW -300…300 | P3 | eye_place_contact_lift |
| 8121 | `eye_place_safe_lift` / `eye_place.safe_lift` | 0 | RW -300…300 | P0 P1 P2 P3 | eye_place_safe_lift |
| 8122 | `eye_place_observe_ext` / `eye_place.observe_ext` | 95 | RW -300…300 | P0 P1 | eye_place_observe_ext |
| 8123 | `eye_place_target_u` / `eye_place.target_u` | 160 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_place_target_u |
| 8124 | `eye_place_target_v` / `eye_place.target_v` | 120 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_place_target_v |
| 8125 | `eye_place_contact_u` / `eye_place.contact_u` | 160 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_place_contact_u |
| 8126 | `eye_place_contact_v` / `eye_place.contact_v` | 120 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_place_contact_v |
| 8127 | `eye_place_window_u` / `eye_place.window_u` | 4 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_place_window_u |
| 8128 | `eye_place_window_v` / `eye_place.window_v` | 4 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_place_window_v |
| 8129 | `eye_place_gain_u` / `eye_place.gain_u` | 0.15f | RW -5…5 | 未使用 | 预留：当前状态机未读取；eye_place_gain_u |
| 8130 | `eye_place_gain_v` / `eye_place.gain_v` | 0.15f | RW -5…5 | 未使用 | 预留：当前状态机未读取；eye_place_gain_v |
| 8131 | `eye_place_max_step_mm` / `eye_place.max_step_mm` | 3 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_place_max_step_mm |
| 8132 | `eye_place_max_step_deg` / `eye_place.max_step_deg` | 0.7f | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_place_max_step_deg |
| 8133 | `eye_place_ring_yaw_1` / `eye_place.ring_yaw[0]` | -45 | RW -170…170 | P3 | eye_place_ring_yaw_1 |
| 8134 | `eye_place_ring_ext_1` / `eye_place.ring_ext[0]` | 150 | RW 0…250 | P3 | eye_place_ring_ext_1 |
| 8135 | `eye_place_ring_yaw_2` / `eye_place.ring_yaw[1]` | 0 | RW -170…170 | P3 | eye_place_ring_yaw_2 |
| 8136 | `eye_place_ring_ext_2` / `eye_place.ring_ext[1]` | 95 | RW 0…250 | P3 | eye_place_ring_ext_2 |
| 8137 | `eye_place_ring_yaw_3` / `eye_place.ring_yaw[2]` | 45 | RW -170…170 | P3 | eye_place_ring_yaw_3 |
| 8138 | `eye_place_ring_ext_3` / `eye_place.ring_ext[2]` | 150 | RW 0…250 | P3 | eye_place_ring_ext_3 |
| 8139 | `eye_temp_observe_lift` / `eye_temp.observe_lift` | 0 | RW -300…300 | P0 P1 | eye_temp_observe_lift |
| 8140 | `eye_temp_approach_lift` / `eye_temp.approach_lift` | -20 | RW -300…300 | P1 | eye_temp_approach_lift |
| 8141 | `eye_temp_contact_lift` / `eye_temp.contact_lift` | -140 | RW -300…300 | P3 | eye_temp_contact_lift |
| 8142 | `eye_temp_safe_lift` / `eye_temp.safe_lift` | 0 | RW -300…300 | P0 P1 P2 P3 | eye_temp_safe_lift |
| 8143 | `eye_temp_observe_ext` / `eye_temp.observe_ext` | 95 | RW -300…300 | P0 P1 | eye_temp_observe_ext |
| 8144 | `eye_temp_target_u` / `eye_temp.target_u` | 160 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_temp_target_u |
| 8145 | `eye_temp_target_v` / `eye_temp.target_v` | 120 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_temp_target_v |
| 8146 | `eye_temp_contact_u` / `eye_temp.contact_u` | 160 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_temp_contact_u |
| 8147 | `eye_temp_contact_v` / `eye_temp.contact_v` | 120 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_temp_contact_v |
| 8148 | `eye_temp_window_u` / `eye_temp.window_u` | 4 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_temp_window_u |
| 8149 | `eye_temp_window_v` / `eye_temp.window_v` | 4 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_temp_window_v |
| 8150 | `eye_temp_gain_u` / `eye_temp.gain_u` | 0.15f | RW -5…5 | 未使用 | 预留：当前状态机未读取；eye_temp_gain_u |
| 8151 | `eye_temp_gain_v` / `eye_temp.gain_v` | 0.15f | RW -5…5 | 未使用 | 预留：当前状态机未读取；eye_temp_gain_v |
| 8152 | `eye_temp_max_step_mm` / `eye_temp.max_step_mm` | 3 | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_temp_max_step_mm |
| 8153 | `eye_temp_max_step_deg` / `eye_temp.max_step_deg` | 0.7f | RW 0.1…30 | 未使用 | 预留：当前状态机未读取；eye_temp_max_step_deg |
| 8154 | `eye_temp_ring_yaw_1` / `eye_temp.ring_yaw[0]` | -45 | RW -170…170 | P3 | eye_temp_ring_yaw_1 |
| 8155 | `eye_temp_ring_ext_1` / `eye_temp.ring_ext[0]` | 150 | RW 0…250 | P3 | eye_temp_ring_ext_1 |
| 8156 | `eye_temp_ring_yaw_2` / `eye_temp.ring_yaw[1]` | 0 | RW -170…170 | P3 | eye_temp_ring_yaw_2 |
| 8157 | `eye_temp_ring_ext_2` / `eye_temp.ring_ext[1]` | 95 | RW 0…250 | P3 | eye_temp_ring_ext_2 |
| 8158 | `eye_temp_ring_yaw_3` / `eye_temp.ring_yaw[2]` | 45 | RW -170…170 | P3 | eye_temp_ring_yaw_3 |
| 8159 | `eye_temp_ring_ext_3` / `eye_temp.ring_ext[2]` | 150 | RW 0…250 | P3 | eye_temp_ring_ext_3 |
| 8160 | `eye_back_observe_lift` / `eye_back.observe_lift` | 0 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_back_observe_lift |
| 8161 | `eye_back_approach_lift` / `eye_back.approach_lift` | -60 | RW -300…300 | B0 B1 B2 B3 | eye_back_approach_lift |
| 8162 | `eye_back_contact_lift` / `eye_back.contact_lift` | -110 | RW -300…300 | B4 | eye_back_contact_lift |
| 8163 | `eye_back_safe_lift` / `eye_back.safe_lift` | 0 | RW -300…300 | B0 B5 | eye_back_safe_lift |
| 8164 | `eye_back_observe_ext` / `eye_back.observe_ext` | 100 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_back_observe_ext |
| 8165 | `eye_back_target_u` / `eye_back.target_u` | 160 | RW -300…300 | B0 B1 B2 B3 | eye_back_target_u |
| 8166 | `eye_back_target_v` / `eye_back.target_v` | 120 | RW -300…300 | B0 B1 B2 B3 | eye_back_target_v |
| 8167 | `eye_back_contact_u` / `eye_back.contact_u` | 160 | RW -300…300 | B0 B1 B2 B3 | eye_back_contact_u |
| 8168 | `eye_back_contact_v` / `eye_back.contact_v` | 120 | RW -300…300 | B0 B1 B2 B3 | eye_back_contact_v |
| 8169 | `eye_back_window_u` / `eye_back.window_u` | 5 | RW 0.1…30 | B0 B1 B2 B3 | eye_back_window_u |
| 8170 | `eye_back_window_v` / `eye_back.window_v` | 5 | RW 0.1…30 | B0 B1 B2 B3 | eye_back_window_v |
| 8171 | `eye_back_gain_u` / `eye_back.gain_u` | 0.03f | RW -5…5 | B0 B1 B2 B3 | eye_back_gain_u |
| 8172 | `eye_back_gain_v` / `eye_back.gain_v` | 0.15f | RW -5…5 | B0 B1 B2 B3 | eye_back_gain_v |
| 8173 | `eye_back_max_step_mm` / `eye_back.max_step_mm` | 3 | RW 0.1…30 | B0 B1 B2 B3 | eye_back_max_step_mm |
| 8174 | `eye_back_max_step_deg` / `eye_back.max_step_deg` | 0.8f | RW 0.1…30 | B0 B1 B2 B3 | eye_back_max_step_deg |
| 8175 | `eye_back_ring_yaw_1` / `eye_back.ring_yaw[0]` | -45 | RW -170…170 | B0 | eye_back_ring_yaw_1 |
| 8176 | `eye_back_ring_ext_1` / `eye_back.ring_ext[0]` | 150 | RW 0…250 | B0 | eye_back_ring_ext_1 |
| 8177 | `eye_back_ring_yaw_2` / `eye_back.ring_yaw[1]` | 0 | RW -170…170 | B0 | eye_back_ring_yaw_2 |
| 8178 | `eye_back_ring_ext_2` / `eye_back.ring_ext[1]` | 95 | RW 0…250 | B0 | eye_back_ring_ext_2 |
| 8179 | `eye_back_ring_yaw_3` / `eye_back.ring_yaw[2]` | 45 | RW -170…170 | B0 | eye_back_ring_yaw_3 |
| 8180 | `eye_back_ring_ext_3` / `eye_back.ring_ext[2]` | 150 | RW 0…250 | B0 | eye_back_ring_ext_3 |
| 8181 | `eye_stack_observe_lift` / `eye_stack.observe_lift` | 0 | RW -300…300 | 未使用 | 预留：当前状态机未读取；eye_stack_observe_lift |
| 8182 | `eye_stack_approach_lift` / `eye_stack.approach_lift` | -60 | RW -300…300 | S1 | eye_stack_approach_lift |
| 8183 | `eye_stack_contact_lift` / `eye_stack.contact_lift` | -90 | RW -300…300 | S1 S3 | eye_stack_contact_lift |
| 8184 | `eye_stack_safe_lift` / `eye_stack.safe_lift` | 0 | RW -300…300 | S0 S1 S2 S3 | eye_stack_safe_lift |
| 8185 | `eye_stack_observe_ext` / `eye_stack.observe_ext` | 100 | RW -300…300 | S0 | eye_stack_observe_ext |
| 8186 | `eye_stack_target_u` / `eye_stack.target_u` | 160 | RW -300…300 | S1 | eye_stack_target_u |
| 8187 | `eye_stack_target_v` / `eye_stack.target_v` | 120 | RW -300…300 | S1 | eye_stack_target_v |
| 8188 | `eye_stack_contact_u` / `eye_stack.contact_u` | 160 | RW -300…300 | S1 | eye_stack_contact_u |
| 8189 | `eye_stack_contact_v` / `eye_stack.contact_v` | 120 | RW -300…300 | S1 | eye_stack_contact_v |
| 8190 | `eye_stack_window_u` / `eye_stack.window_u` | 4 | RW 0.1…30 | S1 | eye_stack_window_u |
| 8191 | `eye_stack_window_v` / `eye_stack.window_v` | 4 | RW 0.1…30 | S1 | eye_stack_window_v |
| 8192 | `eye_stack_gain_u` / `eye_stack.gain_u` | 0.03f | RW -5…5 | S1 | eye_stack_gain_u |
| 8193 | `eye_stack_gain_v` / `eye_stack.gain_v` | 0.15f | RW -5…5 | S1 | eye_stack_gain_v |
| 8194 | `eye_stack_max_step_mm` / `eye_stack.max_step_mm` | 3 | RW 0.1…30 | S1 | eye_stack_max_step_mm |
| 8195 | `eye_stack_max_step_deg` / `eye_stack.max_step_deg` | 0.8f | RW 0.1…30 | S1 | eye_stack_max_step_deg |
| 8196 | `eye_stack_ring_yaw_1` / `eye_stack.ring_yaw[0]` | -45 | RW -170…170 | S1 | eye_stack_ring_yaw_1 |
| 8197 | `eye_stack_ring_ext_1` / `eye_stack.ring_ext[0]` | 150 | RW 0…250 | S1 | eye_stack_ring_ext_1 |
| 8198 | `eye_stack_ring_yaw_2` / `eye_stack.ring_yaw[1]` | 0 | RW -170…170 | S1 | eye_stack_ring_yaw_2 |
| 8199 | `eye_stack_ring_ext_2` / `eye_stack.ring_ext[1]` | 95 | RW 0…250 | S1 | eye_stack_ring_ext_2 |
| 8200 | `eye_stack_ring_yaw_3` / `eye_stack.ring_yaw[2]` | 45 | RW -170…170 | S1 | eye_stack_ring_yaw_3 |
| 8201 | `eye_stack_ring_ext_3` / `eye_stack.ring_ext[2]` | 150 | RW 0…250 | S1 | eye_stack_ring_ext_3 |
| 8202 | `eye_tray_1_yaw` / `eye_tray_pose[0].yaw` | -146 | RW -170…170 | G7 P2 B5 S1 S2 S3 | eye_tray_1_yaw |
| 8203 | `eye_taught_1_yaw` / `eye_taught[0].yaw` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_1_yaw |
| 8204 | `eye_tray_1_ext` / `eye_tray_pose[0].ext` | 17 | RW -300…300 | G7 P2 B5 S1 S2 S3 | eye_tray_1_ext |
| 8205 | `eye_taught_1_ext` / `eye_taught[0].ext` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_1_ext |
| 8206 | `eye_tray_1_lift` / `eye_tray_pose[0].lift` | -10 | RW -300…300 | G7 P2 B5 S1 S2 S3 | eye_tray_1_lift |
| 8207 | `eye_taught_1_lift` / `eye_taught[0].lift` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_1_lift |
| 8208 | `eye_tray_2_yaw` / `eye_tray_pose[1].yaw` | -146 | RW -170…170 | G7 P2 B5 S1 S2 S3 | eye_tray_2_yaw |
| 8209 | `eye_taught_2_yaw` / `eye_taught[1].yaw` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_2_yaw |
| 8210 | `eye_tray_2_ext` / `eye_tray_pose[1].ext` | 17 | RW -300…300 | G7 P2 B5 S1 S2 S3 | eye_tray_2_ext |
| 8211 | `eye_taught_2_ext` / `eye_taught[1].ext` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_2_ext |
| 8212 | `eye_tray_2_lift` / `eye_tray_pose[1].lift` | -10 | RW -300…300 | G7 P2 B5 S1 S2 S3 | eye_tray_2_lift |
| 8213 | `eye_taught_2_lift` / `eye_taught[1].lift` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_2_lift |
| 8214 | `eye_tray_3_yaw` / `eye_tray_pose[2].yaw` | -146 | RW -170…170 | G7 P2 B5 S1 S2 S3 | eye_tray_3_yaw |
| 8215 | `eye_taught_3_yaw` / `eye_taught[2].yaw` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_3_yaw |
| 8216 | `eye_tray_3_ext` / `eye_tray_pose[2].ext` | 17 | RW -300…300 | G7 P2 B5 S1 S2 S3 | eye_tray_3_ext |
| 8217 | `eye_taught_3_ext` / `eye_taught[2].ext` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_3_ext |
| 8218 | `eye_tray_3_lift` / `eye_tray_pose[2].lift` | -10 | RW -300…300 | G7 P2 B5 S1 S2 S3 | eye_tray_3_lift |
| 8219 | `eye_taught_3_lift` / `eye_taught[2].lift` | 示教后产生 | RO | G7 P2 B5 S1 S2 S3 | eye_taught_3_lift |
| 8220 | `gimbal_spd_P` / `gimbal_spd_pid.P` | 4.0f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | gimbal_spd_P |
| 8221 | `gimbal_spd_I` / `gimbal_spd_pid.I` | 0.25f | RW 0…10 | A0 A1 A2 A3 A4 A5 A6 | gimbal_spd_I |
| 8222 | `gimbal_spd_D` / `gimbal_spd_pid.D` | 0.2f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | gimbal_spd_D |
| 8223 | `gimbal_spd_Limit_Output` / `gimbal_spd_pid.Limit_Output` | 8000 | RW 0…10000 | A0 A1 A2 A3 A4 A5 A6 | gimbal_spd_Limit_Output |
| 8224 | `gimbal_ang_P` / `gimbal_ang_pid.P` | 8.0f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | gimbal_ang_P |
| 8225 | `gimbal_ang_I` / `gimbal_ang_pid.I` | 0 | RW 0…10 | A0 A1 A2 A3 A4 A5 A6 | gimbal_ang_I |
| 8226 | `gimbal_ang_D` / `gimbal_ang_pid.D` | 0.2f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | gimbal_ang_D |
| 8227 | `gimbal_ang_Limit_Output` / `gimbal_ang_pid.Limit_Output` | 2500 | RW 0…10000 | A0 A1 A2 A3 A4 A5 A6 | gimbal_ang_Limit_Output |
| 8228 | `ext_spd_P` / `ext_spd_pid.P` | 4.0f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | ext_spd_P |
| 8229 | `ext_spd_I` / `ext_spd_pid.I` | 0.25f | RW 0…10 | A0 A1 A2 A3 A4 A5 A6 | ext_spd_I |
| 8230 | `ext_spd_D` / `ext_spd_pid.D` | 0.2f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | ext_spd_D |
| 8231 | `ext_spd_Limit_Output` / `ext_spd_pid.Limit_Output` | 10000.0f | RW 0…10000 | A0 A1 A2 A3 A4 A5 A6 | ext_spd_Limit_Output |
| 8232 | `ext_ang_P` / `ext_ang_pid.P` | 12.0f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | ext_ang_P |
| 8233 | `ext_ang_I` / `ext_ang_pid.I` | 0.001f | RW 0…10 | A0 A1 A2 A3 A4 A5 A6 | ext_ang_I |
| 8234 | `ext_ang_D` / `ext_ang_pid.D` | 0.2f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | ext_ang_D |
| 8235 | `ext_ang_Limit_Output` / `ext_ang_pid.Limit_Output` | 5000.0f | RW 0…10000 | A0 A1 A2 A3 A4 A5 A6 | ext_ang_Limit_Output |
| 8236 | `lift_spd_P` / `lift_spd_pid.P` | 4.0f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | lift_spd_P |
| 8237 | `lift_spd_I` / `lift_spd_pid.I` | 0.25f | RW 0…10 | A0 A1 A2 A3 A4 A5 A6 | lift_spd_I |
| 8238 | `lift_spd_D` / `lift_spd_pid.D` | 0.3f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | lift_spd_D |
| 8239 | `lift_spd_Limit_Output` / `lift_spd_pid.Limit_Output` | 12000.0f | RW 0…10000 | A0 A1 A2 A3 A4 A5 A6 | lift_spd_Limit_Output |
| 8240 | `lift_ang_P` / `lift_ang_pid.P` | 18.0f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | lift_ang_P |
| 8241 | `lift_ang_I` / `lift_ang_pid.I` | 0.001f | RW 0…10 | A0 A1 A2 A3 A4 A5 A6 | lift_ang_I |
| 8242 | `lift_ang_D` / `lift_ang_pid.D` | 0.2f | RW 0…100 | A0 A1 A2 A3 A4 A5 A6 | lift_ang_D |
| 8243 | `lift_ang_Limit_Output` / `lift_ang_pid.Limit_Output` | 2000.0f | RW 0…10000 | A0 A1 A2 A3 A4 A5 A6 | lift_ang_Limit_Output |
| 8244 | `arm_rx_5` / `rm1_rx_count[5]` | 0 → 中断累计 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_rx_5 |
| 8245 | `arm_rx_6` / `rm1_rx_count[6]` | 0 → 中断累计 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_rx_6 |
| 8246 | `arm_rx_7` / `rm1_rx_count[7]` | 0 → 中断累计 | RO | A0 A1 A2 A3 A4 A5 A6 | arm_rx_7 |
| 8247 | `loc_x` / `loc_x` | 0 | RO | O0 O1 O2 O3 O4 O5 | 统一定位实时值；有效性看loc_valid |
| 8248 | `loc_y` / `loc_y` | 0 | RO | O0 O1 O2 O3 O4 O5 | 统一定位实时值；有效性看loc_valid |
| 8249 | `loc_yaw` / `loc_yaw` | 0 | RO | O0 O1 O2 O3 O4 O5 | 统一定位实时值；有效性看loc_valid |
| 8250 | `eye_claw_target` / `claw_tar` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 夹爪命令角；非物理反馈 |
| 8251 | `eye_claw_soft` / `claw_servo.Servo_angle` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 夹爪软件角；非物理反馈 |
| 8252 | `eye_tray_target` / `tray_tar` | 运行量 / 见源码 | RO | G7 P2 B5 S1 S2 S3 | 料盘命令角 |
| 8253 | `eye_tray_soft` / `tray_servo.Servo_angle` | 运行量 / 见源码 | RO | G7 P2 B5 S1 S2 S3 | 料盘软件角；非物理反馈 |
| 8254 | `eye_yaw_target_legacy` / `gimbal_tar` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 云台旧角度入口；减170为输出轴相对角 |
| 8255 | `eye_ext_error` / `arm_ext_error` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 伸缩反馈与目标误差 mm |
| 8256 | `eye_lift_error` / `arm_lift_error` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 升降反馈与目标误差 mm |
| 8257 | `eye_yaw_error` / `arm_yaw_error` | 0 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 云台反馈与目标误差 deg |
| 8258 | `eye_obs_u` / `eye_object.u` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 最近本件视觉像点 u |
| 8259 | `eye_obs_v` / `eye_object.v` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 最近本件视觉像点 v |
| 8260 | `eye_obs_seq` / `eye_object.seq` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 最近本件观测帧号 |
| 8261 | `eye_obs_job` / `eye_object.job` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 最近本件观测任务号 |
| 8262 | `eye_obs_flags` / `eye_object.flags` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 可见和画面边界标志 |
| 8263 | `eye_disk_v` / `eye_circle.v` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 最近转盘中心 v |
| 8264 | `eye_queue_drops` / `vision_rx_queue_drops` | 运行量 / 见源码 | RO | 入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5 | 视觉接收业务队列溢出计数 |
| 9000 | `route_cmd` / `route_cmd` | 0 | RW 0…6 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 1执行面板路径2停止3暂停4继续5清停止6发布点表 |
| 9001 | `route_owner_request` / `route_owner_request` | 2 | RW 1…2 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 1视觉控制2面板控制 |
| 9002 | `route_owner_cmd` / `route_owner_cmd` | 0 | RW 0…1 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 写1申请切换；仅空闲处理 |
| 9003 | `route_auto_work` / `route_auto_work` | 1 | RW 0…1 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 1到站自动三件，0只跑点 |
| 9004 | `route_batch` / `route_batch` | 1 | RW 1…2 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 本次作业轮次 |
| 9005 | `route_panel_id` / `route_panel_id` | 1 | RW 1…255 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 面板路径号，每条新路径递增 |
| 9006 | `route_panel_count` / `route_panel_count` | 1 | RW 1…8 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 面板路径节点数 |
| 9007 | `route_owner` / `route_owner` | 2 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_owner |
| 9008 | `route_state` / `route_state` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_state |
| 9009 | `route_stage` / `route_stage` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_stage |
| 9010 | `route_busy` / `route_busy` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_busy |
| 9011 | `route_error` / `route_error` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_error |
| 9012 | `route_phase` / `route_phase` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_phase |
| 9013 | `route_path_id` / `route_path_id` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_path_id |
| 9014 | `route_count` / `route_count` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_count |
| 9015 | `route_index` / `route_index` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_index |
| 9016 | `route_node_now` / `route_node_now` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_node_now |
| 9017 | `route_node_next` / `route_node_next` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_node_next |
| 9018 | `route_station_owned` / `route_station_owned` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_station_owned |
| 9019 | `route_estop` / `route_estop` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_estop |
| 9020 | `route_panel_node_1` / `route_panel_nodes[0]` | 14 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9021 | `route_panel_node_2` / `route_panel_nodes[1]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9022 | `route_panel_node_3` / `route_panel_nodes[2]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9023 | `route_panel_node_4` / `route_panel_nodes[3]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9024 | `route_panel_node_5` / `route_panel_nodes[4]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9025 | `route_panel_node_6` / `route_panel_nodes[5]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9026 | `route_panel_node_7` / `route_panel_nodes[6]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9027 | `route_panel_node_8` / `route_panel_nodes[7]` | 0 | RW 0…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 按顺序填写节点号；多余填0 |
| 9028 | `route_speed` / `route_speed` | 300 | RW 1…1500 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 路径平移速度上限 |
| 9029 | `route_turn_speed` / `route_turn_speed` | 1 | RW 0.05…4 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 原地转向及锁航向转速上限 |
| 9030 | `route_accel` / `route_accel` | 300 | RW 10…3000 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 新路径速度增加与末端减速 |
| 9031 | `route_node_radius` / `route_node_radius` | 20 | RW 1…50 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 仅同向中间节点允许半径通过 |
| 9032 | `route_final_dead` / `route_final_dead` | 3 | RW 0.5…20 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 终点和转弯节点停车容差 |
| 9033 | `route_yaw_dead` / `route_yaw_dead` | 1 | RW 0.1…5 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 转向、到站角度容差 |
| 9034 | `route_timeout_s` / `route_timeout_s` | 30 | RW 1…120 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 单段最长运动时间 |
| 9035 | `route_safe_lift` / `route_safe_lift` | 0 | RW -200…100 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 跑点前抬起净空高度 |
| 9036 | `route_park_ext` / `route_park_ext` | 17 | RW 0…200 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 跑点前收缩位置 |
| 9037 | `route_park_yaw` / `route_park_yaw` | 0 | RW -170…170 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 跑点前云台收纳角 |
| 9038 | `route_target_x` / `route_target_x` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_target_x |
| 9039 | `route_target_y` / `route_target_y` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_target_y |
| 9040 | `route_target_yaw` / `route_target_yaw` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_target_yaw |
| 9041 | `route_event_drops` / `route_event_drops` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_event_drops |
| 9042 | `route_rx_us` / `route_rx_us` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 最后完整视觉帧接收时间us |
| 9043 | `route_edit_node` / `route_edit_node` | 1 | RW 1…18 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 地图编辑节点号 |
| 9044 | `route_edit_cmd` / `route_edit_cmd` | 0 | RW 0…4 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 1读2保存3采当前位置4从旧跑点复制 |
| 9045 | `route_edit_ready` / `route_edit_ready` | 0 | RW 0…1 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 该节点已核对为实测点 |
| 9046 | `route_import_point` / `route_import_point` | 1 | RW 1…11 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 从旧跑点表复制的点号 |
| 9047 | `route_edit_result` / `route_edit_result` | 0 | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 1成功2占用3输入错误4定位无效 |
| 9048 | `route_edit_x` / `route_edit_x` | 0 | RW -32767…32767 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_edit_x |
| 9049 | `route_edit_y` / `route_edit_y` | 0 | RW -32767…32767 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_edit_y |
| 9050 | `route_edit_yaw` / `route_edit_yaw` | 0 | RW -180…180 | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | route_edit_yaw |
| 9051 | `route_node_1_x` / `route_nodes[0].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9052 | `route_node_1_y` / `route_nodes[0].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9053 | `route_node_1_yaw` / `route_nodes[0].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9054 | `route_node_1_ready` / `route_nodes[0].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9055 | `route_node_2_x` / `route_nodes[1].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9056 | `route_node_2_y` / `route_nodes[1].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9057 | `route_node_2_yaw` / `route_nodes[1].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9058 | `route_node_2_ready` / `route_nodes[1].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9059 | `route_node_3_x` / `route_nodes[2].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9060 | `route_node_3_y` / `route_nodes[2].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9061 | `route_node_3_yaw` / `route_nodes[2].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9062 | `route_node_3_ready` / `route_nodes[2].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9063 | `route_node_4_x` / `route_nodes[3].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9064 | `route_node_4_y` / `route_nodes[3].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9065 | `route_node_4_yaw` / `route_nodes[3].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9066 | `route_node_4_ready` / `route_nodes[3].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9067 | `route_node_5_x` / `route_nodes[4].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9068 | `route_node_5_y` / `route_nodes[4].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9069 | `route_node_5_yaw` / `route_nodes[4].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9070 | `route_node_5_ready` / `route_nodes[4].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9071 | `route_node_6_x` / `route_nodes[5].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9072 | `route_node_6_y` / `route_nodes[5].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9073 | `route_node_6_yaw` / `route_nodes[5].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9074 | `route_node_6_ready` / `route_nodes[5].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9075 | `route_node_7_x` / `route_nodes[6].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9076 | `route_node_7_y` / `route_nodes[6].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9077 | `route_node_7_yaw` / `route_nodes[6].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9078 | `route_node_7_ready` / `route_nodes[6].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9079 | `route_node_8_x` / `route_nodes[7].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9080 | `route_node_8_y` / `route_nodes[7].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9081 | `route_node_8_yaw` / `route_nodes[7].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9082 | `route_node_8_ready` / `route_nodes[7].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9083 | `route_node_9_x` / `route_nodes[8].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9084 | `route_node_9_y` / `route_nodes[8].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9085 | `route_node_9_yaw` / `route_nodes[8].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9086 | `route_node_9_ready` / `route_nodes[8].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9087 | `route_node_10_x` / `route_nodes[9].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9088 | `route_node_10_y` / `route_nodes[9].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9089 | `route_node_10_yaw` / `route_nodes[9].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9090 | `route_node_10_ready` / `route_nodes[9].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9091 | `route_node_11_x` / `route_nodes[10].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9092 | `route_node_11_y` / `route_nodes[10].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9093 | `route_node_11_yaw` / `route_nodes[10].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9094 | `route_node_11_ready` / `route_nodes[10].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9095 | `route_node_12_x` / `route_nodes[11].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9096 | `route_node_12_y` / `route_nodes[11].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9097 | `route_node_12_yaw` / `route_nodes[11].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9098 | `route_node_12_ready` / `route_nodes[11].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9099 | `route_node_13_x` / `route_nodes[12].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9100 | `route_node_13_y` / `route_nodes[12].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9101 | `route_node_13_yaw` / `route_nodes[12].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9102 | `route_node_13_ready` / `route_nodes[12].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9103 | `route_node_14_x` / `route_nodes[13].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9104 | `route_node_14_y` / `route_nodes[13].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9105 | `route_node_14_yaw` / `route_nodes[13].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9106 | `route_node_14_ready` / `route_nodes[13].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9107 | `route_node_15_x` / `route_nodes[14].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9108 | `route_node_15_y` / `route_nodes[14].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9109 | `route_node_15_yaw` / `route_nodes[14].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9110 | `route_node_15_ready` / `route_nodes[14].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9111 | `route_node_16_x` / `route_nodes[15].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9112 | `route_node_16_y` / `route_nodes[15].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9113 | `route_node_16_yaw` / `route_nodes[15].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9114 | `route_node_16_ready` / `route_nodes[15].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9115 | `route_node_17_x` / `route_nodes[16].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9116 | `route_node_17_y` / `route_nodes[16].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9117 | `route_node_17_yaw` / `route_nodes[16].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9118 | `route_node_17_ready` / `route_nodes[16].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9119 | `route_node_18_x` / `route_nodes[17].x` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9120 | `route_node_18_y` / `route_nodes[17].y` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9121 | `route_node_18_yaw` / `route_nodes[17].yaw` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |
| 9122 | `route_node_18_ready` / `route_nodes[17].ready` | 0（未实测） | RO | N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5 | 节点只读值；修改走route_edit入口 |

## 尚未被代码证明的实物条件

- 新18节点坐标尚未采集，ready初值0；旧11点仍原样保留，导入必须核对定位原点和坐标方向。
- 新机构行程、相机爪心偏置、PID和云台ID/减速比需实测。默认云台CAN1 ID7、36倍转子角。
- 动态抓取软件允许跟随与合爪并行，但模拟不能证明实物可见、夹牢或无碰撞。
- 扫码独立点是否必要、双串口连续数据压力测试仍在待办；G431板端新17B发送未实现。
- 0x23的单条排队不等于无限队列；正在执行23时新request_id仍会收到reason2。
