> 2026-12-17 码垛恢复旧版主体（回盘仍沿用当前新车）：见docs/eye_station/码垛旧版主体与固定绝对伸出_20261217.md。S0底盘对准后停车，S1现有回盘取料及避碰，S2回arm_work_yaw后固定绝对伸出eye_stack_view_ext（ID8459，原100保留用户自行标）与下降同时执行；去掉观察姿态回放、相对补伸和追回全场记录车位。S3松爪，收回0/抬最高后才43。当前观察/视觉PD/姿态数值不改，参数文件仅注释变更；旧extra/ring/示教值不参与码垛。单Case和面板S2同步。编译build_stack_fixed_logic_1217.log，未烧录，待实车。

> 2026-12-17 抓回存盘/收尾与码垛取盘统一：见docs/eye_station/抓回回盘避碰与码垛取盘统一_20261217.md。抓回沿用存料25/140/260，B5前两件160/第三件20放料；B6抬最高后才转0/124/252避碰，再回工作角和伸缩0后才43，第三件也完整收尾，不接37。B6单Case已可执行。码垛S1与放置共享当前准备角（现20/20）、前两件下降前重计100ms、到位闭爪和抬高后避碰，旧stack_prepare_deg保留未用；S0/地面放料算法保持。eye_params/agv_actions/arm_motor/agv_route_profiles文件逐字节未变。编译build_back_tray_tail_1217.log，未烧录，待实车避碰验证。

> 2026-12-17 放置新三环标定与S0减摆：见docs/eye_station/放置三环重标定与S0减摆_20261217.md。环1/2/3伸缩123.90/71.73/121.90，升降168.45（截图168.47按限位截到168.45）/161.94/166.05，绝对云台-117.37/-155.85/-189.80。放料及单Case P3/P4机构容差0.5mm/0.2度。S0 XY P.45/D.14/加速度50/限速20，窗外微移3；纠航P.8/限速.10/实际yaw角速度D.25，新增Q8594/8595。视觉目标10/8及入窗2mm/.7度保持。暂存独立姿态/抓取回退版/其他动作不改。编译build_place_cal_s0_1217.log，未烧录，待实车。

> 2026-12-17 用户要求回退上一轮，除第三件放料外均恢复：横移P1.6/D.12/限速100，纠航P2/D.35/share.45，原速度关联限幅及轮组实现，G5公共800ms。撤回Q8590/8593，仅保留Q8591/8592：第三件G7直接开20度等100ms，G10保持20度抬最高再开140。之前0x37失败重抓/放置P0/取料等待/路线继续保留。见docs/eye_station/抓取回退仅保留末件放料_20261217.md，编译build_grab_rollback_keep_last_1217.log，未烧录。下面12-16提速记录是已撤回的历史。

> 2026-12-16 晚追加抓取纠航/提速/末件避碰：见docs/eye_station/抓取纠航提速与末件20度放料_20261216.md。抓取横移P2.2/D.10/限速140，纠航P2.5/D.5/share.7/最低可用限幅.12，不再低速失去纠航；抓取低速也启用75%轮组纠航斜率优先。G5独立100ms；第三件G7直接开20度放下等100ms，G10保持20度抬最高再开140。公共800ms/其他动作/现场低位XY和3mm窗口保持。追加Q8590~8593，面板同步。编译build_grab_fast_clear_1216.log，未烧录，待实车。

> 2026-12-16 晚追加抓取复核失败自动重抓：见docs/eye_station/抓取复核失败自动重抓_20261216.md。匹配0x37失败回G0工作观察位，沿用本件job/颜色/槽位，不发43、不重建任务、不重记进站点和限位，回位后新图才重抓；重新入槽新seq复核。无应答超时仍G12保持。面板等待117和Case说明同步。实际C验证第2/3件自动重抓及超时/旧帧边界，编译build_verify_regrab_1216.log，未烧录。

> 2026-12-16 晚追加放置取盘和P0减摆：docs/eye_station/放置取盘等待与S0减摆_20261216.md。前两件（按eye_item，不按槽号）回盘实际到位和准备角到位后重新计100ms才下降，取料到位才最终闭10度。放置P=.55/D=.10/加速度80，独立限速25、D平滑80ms、纠航增益1.2/上限.15rad/s。追加Q8587~8589，面板同步，三环姿态/路线/抓取/抓回/码垛参数未改。实际C及Qt验证通过，编译见build_place_s0_1216.log，未烧录，待实车验证。

> 2026-12-16 晚四动作与复核已更新，入口见docs/eye_station/20261216_复核与四动作更新.md。七电机CAN2；抓取yaw锁全场0度并接入高速纠航优先，下降目标360mm/s、升降角度环上限7500rpm。入槽复核0x2C/0x37默认开启eye_verify_enable=1，失败或3秒超时保持当前件，人工eye_verify_cmd=1换新序号；旧视觉须启动前设0。码垛现为逐件空爪底盘对准、记录位置后回盘取料、固定补伸下降，旧机构微调S2参数不参与。放置/码垛车盘取料准备20/40或0度、100ms；夹起抬高后转0/124/252避碰；抓回开100等600ms。源码/面板/协议测试通过，编译日志build_verify_stack_1216.log，未烧录，未实车验证本轮速度精度。保留现场低位XY=(2,-12)、原料存盘槽角、最新放置三环标定。新参数表已追加至8584，未重排旧编号。

> 2026-12-15 晚 RAR work 移植 + 底盘横移专项面板：备份 `backups/rar_port_20261215_2012`。从 `Downloads/agv_stm32_eye_hand_stations_20261215_work.rar` 合入 18 个修改和 5 个新增（Keil 0/0）；`AGV备案_1215.zip` 里的 `原码垛标定版`/`后爪视觉版`/`当前基线` 备份模块未合并。当前正式流程：G1收到有效跟踪帧即进G3；G3到抓取高度后当前源码收到一张有效新帧即闭爪（旧G2稳定帧、相对速度/组内偏移、6mm无位移锁死均停用）；`eye_grab_ext_share=1.0`，新增 `eye_grab_feed_dir=-1`，前后限按朝转盘/离转盘语义保留真实限位；放置/暂存/码垛改回前夹爪固定三环姿态，不再读带料视觉、extra 和 calibrated 门控；单 Case 仍为旧版；导航点/分段转向随 RAR 变更。注意：RAR 报告及部分参数说明称抓取高度仍等 `eye_min_frames`，但当前源码注释和逻辑是一张新帧就闭爪，需用户确认是否补回稳定帧。横移专项：`RCS_BaseMove.c` 的 AGV_LAT_V1、Gyro 陀螺角速度时间戳、`agv_mission.c` 横向命令、39 个 `lat_*` 参数（Q8480-8518）、`dbg_link.c` 高速采样、`dbg_panel.py` 接入、`action_tuner` 新页“横移专项 / 高速CSV”（`pid_tuner/lateral_panel.py` 及专项测试）；原版/新版，距离/速度、航向P-D、低速纠偏比例、前后轮PID、后轮Kv/Ka、USB逐帧CSV；面板与C专项通过。旧 `test_actual_c.py`/`test_turntable_grab_c.py`/`test_case_actions_c.py` 断言已按新流程整理；全量 tests 41项 40通过，唯一失败 `test_live_mechanism_panel.py`（既有 QDoubleSpinBox 范围断言）。未烧录、未提交。

> 2026-12-13 抓取横移左右反修复：用户实测本应向右却一直向左丢目标；08:41记录站1/G1、物块X=-84/目标X=1、定位Y约-114。根因原料BaseGoal把正base_right映成零航向场地Y负，且GrabHoldBase逆算同样用左向符号。已只将两处改为右向互逆：目标X=-cos(a)*前移-sin(a)*右移；目标Y=-sin(a)*前移+cos(a)*右移；回算右移=-sin(a)*dx+cos(a)*dy。不改视觉X右/Y下、target-current误差、伸缩方向、任何现场参数、轮组/定位底层、其他状态机。新增实际抓取→真实定位旋转→真实后右底盘接口专项，旧源码可复现失败，新版通过0/90/180/270度正负横移及停车位置互逆；三件抓取、四动作、轴路由、相对移动回归通过。四动作测试的旧码垛漂移注入10恰等于新现场阈值，修正为当前阈值+5，生产阈值不改。备份见GRAB_LATERAL_SIGN_BACKUP.txt，构建记录BUILD_GRAB_LATERAL_SIGN_20261213.json。编译不等于实车验证，未烧录/提交/推送。

> 2026-12-13 码垛S0底盘XY超调修复：用户明确是S0振荡进不了S1；记录始终step0，不能归因S1云台PID。S0锁进站定位航向，不使用底块视觉yaw转车；XY进入原3mm容差当周期立即零平移，不再确认三帧期间仍运动。新增专用eye_stack_base_gain=0.6(Q8385)、eye_stack_base_speed=20mm/s(Q8386，合速度)，不改放置eye_align_gain或底盘四轮PID。仍需XY和航向同时满足连续3张有效新图，旧缓存不累计。面板S0参数页/逼近页新增这两项，顶部卡点50=XY距离、51=航向、52=新帧确认、53=有效观测/定位。此前同轮S1已完整接入TrackBack，按实际角/伸出计算，5ms平滑限速，不再累加旧gimbal_tar；窗口/增益/步长/速度平滑共用抓回参数，码垛目标XY/高度独立保留。放置、原料新抓取、码垛示教/43和既有标定不改。备份指针STACK_S0_XY_BACKUP.txt、STACK_BACK_APPROACH_BACKUP.txt；编译记录BUILD_STACK_S0_XY_20261213.json。仅编译/离线验证，未烧录，未提交推送。视觉核查：用户最新ZIP与远端均会将丢检测后的Kalman预测作为flags=1真实可见帧发送，需视觉改成无真实检测就xy=None/flags0，避免污染新抓取停稳计数；不改16B协议。

> 2026-12-13 原料抓取选择性合并Git c8a22cd：仓库origin为gongchuan_for_xmu_pro1，当前目录现已是Git工作区；保留原有未提交现场修改，未pull/reset/提交/推送。通过三方合并只换EyeStation_Grab及GrabTrack/TrackStill/StillOk/GrabAligned/MetricErrors，已校验与上游相同。圆心不再参与G1或前限，G1有物块即跟随并判停稳，G2观察高度对准并锁定伸缩，G3盲降后实际到位闭爪，G5保持，G6/7抬高回盘，G8发43三件。新增Q8083停稳3mm、Q8084连续3帧；前限暂按进站点+现有130mm余量（上游标记全场边界计算待填）。旧固定抓取/低位目标插值/双限位抬高停用，通信字段保留。放置/抓回/码垛、底盘轴向、抓回平滑、所有原有参数数值（含当前20deg/s/70mm/s/80ms等）保持；函数及参数哈希对照见MERGE_TURNTABLE_GRAB_C8A22CD_20261213.json。面板抓取说明/新停稳参数和单CaseG3动作已同步；旧圆心/动态下抓回归归档到本轮backups，新增实际C新流程测试。编译和离线测试不代表实车通过，未烧录。

> 2026-12-13 底盘CSV同步修复（仅面板，不改PID/固件）：用户分析042702 CSV误以为轮速目标未下发，实证04:27:22.187的base_body_right帧龄4.4ms，而w0目标2.85秒旧、实际0.77秒旧；原USB43通道未含轮速，由逐项Q慢读后拼行，MAE/相关性不可信。新增chassis_csv.py，开始底盘CSV时同帧订阅body3+wheel8，蓝牙12路再加Case；USB同时包含其他原CSV字段。切页不会抢掉CSV订阅，停止后恢复原订阅。各列附帧龄，sample_valid仅同帧且<500ms才1；不同步/陈旧核心值留空，同帧不重复记。原始CSV保留，不能补造历史同步数据。实际Qt USB/BLE及CSV字段检查通过，未发运动/PID命令；无需因本次面板修改重烧，只需重开面板后重新采集。

> 2026-12-13 码垛S0实车记录修复：04:10记录始终step0；视觉yaw由约-1.47变到-40.95而底盘仍顺时针，确认S0视觉yaw应同放置用负反馈。AlignBase统一-yaw（站2/4/5）。码垛S0准备/目标无效/触边时只输出零速并直接return，避免函数末尾BaseAt再次覆盖为回站入口，消除丢图来回跑。S1云台/伸缩XY、示教数组与回放不变；槽位代码明确站5 eye_ring=eye_item+1，对应teach_index=eye_item与eye_taught[ring-1]一致。面板摘要明确S0底盘目标(-1.21,-3.73)、S1机构目标(-2.7,8.2)，故障/无视觉时把残留误差标为最后控制误差。保留上一轮抓回平滑和CSV。注意当前打开的旧进程无新CSV标签，需完整重开；用户现场X/Y反向都勾选(-1)，新固件默认+1，验证勿重载旧反向设置。编译/实际C专项与Qt检查通过，未烧录、未实车验证修复结果。

> 2026-12-13 抓回B1平滑＋CSV：仅站3的TrackArm改走TrackBack；新帧按实际云台角/伸出计算目标，不在未到达的旧角上累加。5ms连续平滑下发，新增eye_back_yaw_speed=4deg/s、eye_back_ext_speed=20mm/s、eye_back_smooth_ms=100ms（Q8378～8380）；窗口内停止对应轴修正，丢帧/暂停/转步后重置滤波，保持伸缩限位。Q8381～8384为新帧目标和连续下发目标。其他状态机仍用旧算法，夹爪现场500ms等参数不变。面板新增“抓回XY / CSV”页，记录带帧龄的视觉XY、误差、目标/实际、当次参数与云台两环PID；支持RAM应用/回读及本页写源码。原底盘CSV四轮目标/实际列顺序已修正。软件/Qt检查通过；尚未烧录、未实车确认振荡改善。

> 2026-12-13 视觉逼近轴转换：用户确认0/180是整车全场yaw。Cam_Vec_To_Base在当前作业安装下输出车前/车左，不能直接接轮组X右/Y前。eye_station新增AlignCameraMove，AlignBase与AlignCircle均走BaseMove_BackRight(-front,-left,omega)，同一相机误差不因全场yaw0/180重复旋转。保留用户最新eye_align_x/y、X/Y反向开关、全部现场标定、电机1234、定位XY/航向及现有放置视觉yaw负号。真实矩阵+站内控制+后右适配器144方向用例通过，旧源码可复现失败；四动作推进/抓取保持/相对移动回归通过。test_actual_c中抓回无目标测试已同步当前现场取消步骤超时的行为，生产超时逻辑本轮未改。编译记录见BUILD_CAMERA_BODY_AXES_20261213.json；未烧录、未实车验证。

> 2026-12-13 放置视觉yaw反向修正：用户确认底盘视觉纠航向转反，AlignBase仅对站2/4使用-yaw×eye_align_yaw_gain，码垛站5、定位锁航向、跑点、云台角及轮组均不改。保留用户01:06写回的新标定：圆心(11,16)/dead5、原料观察目标X1/Y5、接触目标X8/Y4、放置eye_align_y=-3.73等当前源码，不因旧测试写死旧值而覆盖。方向专项检查覆盖正负yaw、无帧停车与定位锁航向不变。

> 2026-12-13 最新抓取保持当前位置＋全量面板记录：按用户要求，抓取G2/G3丢失有效物块只保持当前底盘/伸缩/升降，停用500ms抬高重试；有效新帧恢复从实际位置接续。只有实测ExtAtMax且实测BaseAtFront同时成立且未对准，G2才抬到跟随高度G3；正常闭爪后G6抬高保留。圆心只作前限，G1确认物块与G7车盘放料均不再强制底盘回圆心XY；G0/G6/G7/G8原位零速，跟随目标X不小于eye_front_x。旧G9兼容原位等帧回G2。面板更新说明并隐藏停用的抓取lost_ms项。dbg_panel.Main/Link新增SessionRecorder后台全量记录：logs/full_sessions/每次启动目录，events.jsonl、raw_rx/tx.bin、operations.csv、catalog.json和带帧龄/未读取标记的latest_snapshot.json；记录收到的所有字节/帧/行、命令、操作及UI输入，不额外全表轮询。需完整退出旧面板重开，重连串口不加载新代码（已实测旧进程00:34、源码00:37更新）。保留轴版本6及原标定源码值；观察伸出32仍是现场RAM值，重烧后需重新应用。

> 2026-12-13 抓取明确卡点诊断：新增只读Q8375 eye_block、Q8376实际值、Q8377要求值，在实际判断处报告圆心未采用/不可见/触边/歧义/过期/XY/航向/稳定帧/底盘回位/物块帧/升降/伸缩等卡点，不增加转步条件。面板顶部新增【当前条件】，停止250/故障251不再写运行中。机构页43路优先回传实际Case、卡点、缓存标志、机构目标误差、底盘输出；mission CSV同步保存。agv_observe.c的新抓取分支已改读真实eye_step与实际卡点，修复旧state.csv总记grab_test=0的问题；历史数据不能补回。保留v6横向修正、抓取取消步骤超时及所有标定参数。新编译未烧录；观察伸出32mm是用户本轮RAM修改，源码默认100未擅改，烧录后需重新应用现场RAM参数。

> 2026-12-13 抓取取消步骤超时：EyeStation_Update对站1不再检查eye_timeout_ms，G0～G9不会因等待12秒进入251。其他站超时、定位/机构反馈失效停机、丢视觉先停跟随/500ms回观察保持。Case3只使用有效新type1物块帧，type6圆心不能代替；协议flags bit1/2为截断/同色多个，仍拒用。面板抓取Case页移除超时项，全参数表说明“抓取停用”。保留相对轴版本6及实测横向符号。诊断旧state.csv仍取旧抓取步号，应以顶部eye_step/eye_wait/eye_error为准。未烧录。

> 2026-12-13 最新v6：X相对+5实车到5.19已正常；00:06:08～09日志中正右指令约50mm/s却使Y从-8.98降到-88.78，用户确认车向左。实测轮速(+,+,-,-)为向左，v5轮组横向投影符号错误。RCS_BaseMove.Output仅把move_speed_x平移分量取反，前后分量/角速度/电机ID1234/定位转换不变；新+Y右应对应四轮(-,-,+,+)。轴版本6，面板拒绝旧版5及以下；测试横向模型已改用实测符号，非旧假设。默认CAN1，尚未烧录验证v6。

> 2026-12-13 最新相对移动v5：用户实车否定v4，纯+X5最终(-91.2,+37.6,-0.4°)。旧GPS输出相等的测试不能证明符合现车坐标，已撤销该依据。新相对入口和EyeStation.BaseAt仅用公开yaw把场地X后/Y右转成车体后/右，再由BaseMove_BackRight送轮组X右/Y前；不再逆转Loc安装角或复用旧符号。轮号1234、偏心0/0保留；旧路线兼容入口未改。Q8372～8374/面板/日志显示实际右/前/转速指令，并记录四轮目标rpm；面板要求轴版本5。新测试实际Loc+控制器+轮速解算按明确物理轴检查，不再拿旧函数作正确性标准。未烧录，实车收敛待验证。

> 2026-12-12 中心安装更新：用户确认Action在车体中心，GPS_Action.c的旧偏心47/27mm已改0/0；135°及field_rot_deg=45安装轴转换未改，轮号1234、轴版本4保留。新增Q8366～8371读取Action原始帧/XY/yaw及编译偏心值；相对移动页对照原始/转换值，日志记录原始值和锁定目标。顶部是当前位置；目标只在每次启动时锁定。离线检查不能证明模块自身不漂移；未烧录。

> 2026-12-12 最新v4：用户已实际把硬件改为左前1/右前2/右后3/左后4，且确认左正转前、右正转后；软件wheel_id已同步1234，先前3412仅作历史。全场约定零航向X负前/Y正右。v3坐标算法未再改；新增Q8362～8365读实际轮号，面板显示，Q8332版本4。入口已核实执行；编译未烧、实车闭环尚未验证。见docs/eye_station/WHEEL1234_SYNC_20261212.md。

> 2026-12-12 最新相对移动v3：已对照旧桌面agv_stm32_v1.0_0x42grab。轮向/速度PID/GPS底层相同，漏项在新增Loc的45°及起点轴变换。新相对入口先逆转Loc向量/航向基准，再沿用旧版GPS→底盘规则，不再假定定位轴直接等于理想后/右轴。72组真实Loc+旧函数输出对照通过；前一轮仅归因重复反转的结论已被取代。实车ID仍左前3/右前4/右后1/左后2，CAN1默认，未烧录。见docs/eye_station/RELATIVE_OLDCHAIN_COMPARISON_20261212.md。

> 2026-12-12 最新：相对轴版本2，按当前场地XY直接闭环，不再重复使用旧X/Y反转开关；新EyeStation底盘回位同样修正。抓取合法最大伸出处已对准可抓；按用户要求不新增云台闭爪门槛，仍检查实际伸缩/升降与新视觉窗口。新增圆心flags及等待原因面板；本地225101记录1804条圆心全部不可见，G1会等待。详见docs/eye_station/GRAB_RELATIVE_FIX_V2_20261212.md；新编译未烧录。

> 最新修正（2026-12-12）：伸缩正毫米=向外伸出，ext_dir=-1；相机保持X右/Y下，已去掉手眼入口多余的XY互换，Y仍修伸缩。增加伸缩0～139.98、升降0～168.45mm的统一位置/速度软限位；实际电调轮号改为左前3/右前4/右后1/左后2。详见docs/eye_station/MECHANISM_VALUES_AUDIT_20261212.md与docs/eye_station/BUILD_LIMITS_WHEELS_20261212.json。未烧录。

> 2026-12-12 最终相机约定：所有视觉对接统一X向右、Y向下（mm）。原料物块目标由(4,8)交换为(8,4)，原料圆心目标由(-1,39)交换为(39,-1)。接收字段不再交换；X误差用于横移/云台，Y误差用于伸缩。抓回、码垛及参考环其他标定值保留，全场定位和路线轴向不变。以[最终坐标说明](docs/eye_station/CAMERA_XY_FINAL_20261212.md)为准；下文旧轴向/数值属于历史记录。本次未烧录。

> 2026-12-12 最新屏幕替换：USER/screen_hmi.c/.h原样来自Downloads/screen_hmi (1).c/.h。t0仍为双行任务码，放置/码垛计数改n0数字控件、抓取计数改n1数字控件，使用.val而非.txt。UART4、启动按键、trace接口不变；未烧录。旧版备份backups/screen_replace_20261212_214621。

> 2026-12-12 最新放置确认：同一组已标定固定三环姿态同时适用于粗加工eye_place和第一轮暂存eye_temp。两者ring_ext=102.31/40.35/104.72，ring_yaw相对作业角-155为42.06/-0.04/-41.57(绝对-112.94/-155.04/-196.57)，contact_lift=166.33。旧暂存150已替换，撤销此前“暂存需再标定”的判断。其他字段保持。面板和桌面视觉交接文档已同步。

> 2026-12-12 最新：码垛改为每件S1示教本环→S2取盘料→S3回放放料/抬高→S5真实43→下一件S1，三件三次43；不发示教假完成。源目标抓回(-0.8,6.6)、码垛(-2.7,8.2)用户确认已标定写回，保持；60/110、60/90高度不改，不因同旧值就判定未标定。USER/screen_hmi.c/.h已原样替换Downloads新版：t0双行任务码/t2放置计数/t4抓取计数，UART4和按键/trace接口保留。给视觉新文档在docs/eye_station和桌面各一份《给视觉_抓取放置对接修改_20261212.md》。

> 2026-12-12 无视觉单Case：新增USER/eye_case_test.c/.h到Business/Functions，主循环先执行独立单测；共用ArmTransit/ArmPreset，互斥正式动作/跑点/粗移/采集，不依赖任务码/定位/视觉、不动底盘、不推进正式件数/不发43。面板Case页有执行/跳过/停止及独立测试示教点；Q8340~8360，版本Q8351=1。39/43/45按钮已修，25停用；暂存选站不再被改回2。CAN1/CAN2新HEX已生成未烧录。最新操作见CASE_TEST_GUIDE_20261212.md。视觉main1 ZIP审阅发现3秒去重丢真实43、参考环切换、码垛示教互等；见VISION_AUDIT_20261212.md及联动仿真JSON，不能声称整套已联调通过。

> 2026-12-12 码垛纠正：S1沿当前实际云台/伸缩开始每环示教，先只抬回approach_lift，再按视觉相对XY修正；固定ring_yaw/ring_ext已停用、面板兼容只读，不参与启动范围检查。测试将旧表填999仍完成码垛，并核对示教起点不会跳到固定表。先前“码垛侧环150需标定”结论撤销，暂存固定表仍待采集。

> 2026-12-12 晚实测参数与站内流程：伸缩139.98、升降168.45，车盘口(-14.43,0,43.66)，抓取89/跟随26.29，目标全程X4/Y8，横移单侧120.25。夹爪绝对角作业140/车盘160/闭合10；空爪准备无软件角或计时等待，夹物150ms、放物250ms仍保留。放置一次对环2，抓回/码垛在approach高度一次精对齐后锁定两轴下降，不再低位精定位。eye_place三环伸出102.31/40.35/104.72、绝对云台-112.94/-155.04/-196.57、共用放料高度166.33。eye_temp侧环150仍待标定，越界启动eye_error35；码垛不读固定三环表，不要求标定固定伸出/云台角；新增升降范围Q8333/8334并与采集共用。参数与面板已更新，未烧录；以docs/eye_station/CALIBRATION_UPDATE_20261212.md为准。

> 2026-12-12 已按用户“烧”授权，通过Keil F8烧入CAN1相对轴向修复版，Programming Done/Verify OK。14:25:59.490启动、Keil14:26:41完成（约42秒，分阶段仅有采样边界，不能编造精确秒数）。未点复位/运行、未发移动命令；相对移动实车方向仍待用户检查。记录docs/eye_station/FLASH_TIMING_20261212.json。

> 2026-12-12 相对移动轴向修复：用户最终确认新作业零航向+X向车后、+Y向车右。相对单测改调Action_Localization_RelativeMoveTo，经BaseMove_BackRight转换到旧RCS轮组X右/Y前；场地过滤仍先按旧控制层处理。原Action_Localization_MoveTo/视觉/路线入口保持原行为；定位45度参数与舵机/PID现场值未改。base_rel_axes_version(Q8332)=1为修复标志，面板启动先回读版本再发移动。CAN1默认、CAN2可选，两种HEX已更新。Keil0错0警；离线实际位置环+四轮正解模型通过，尚未实车验证。

> 2026-12-11 晚相对移动面板修正：实读窗口显示legacy顶部GPS新鲜但眼状态loc_valid=0；旧顶部提示未检查统一定位有效位。现顶部检查loc_valid/loc_zeroed/loc_age_ms；相对页新增现有loc_zero_cmd=1/2的显式设原点按钮，先回读空闲状态再写命令并复核结果。不自动清零、不发送运动、不改固件。启动被拒绝仍以base_rel_state/block为准，未实车验证运动。

> 2026-12-11 相对移动诊断：base_rel_block(Q8331)记录启动时占用/停止原因；相对页新增“退出空闲采集/清停止”按钮，先回读确认无动作，再CE0及route_cmd=5，收到ACK后复核，不移动、不改定位原点。相对位移仍需loc_valid=1/loc_zeroed=1。

> 2026-12-11 总线选择更新：USER/motor_bus.h 的 MOTOR_CAN_BUS 默认1(CAN1)，改2选CAN2，需重编重烧。七电机初始化/反馈/分组发送统一使用 MOTOR_BUS_GROUP 和 motor_rx_* 别名；面板Q8330/Watch motor_can_bus 显示实际总线。下方“全部CAN2”是历史记录。

> 2026-12-11 相对移动修复：新主循环显式调用AgvMission_RelativeUpdate，不重启旧AgvMission_Update。与RouteExec/EyeStation/MechCal互斥；视觉新路线/搜索/粗移在相对单测期间拒绝抢占。面板相对页旧200mm等附加上限已移除；定位必须有效并已清零。

> 2026-12-11 电机总线：当前四轮ID1~4、升降ID5、伸缩ID6、云台ID7全部CAN2（PB12 RX/PB13 TX，1Mbps）。初始化、反馈读取、计数/电流与分组发送均改CAN2；Watch改看rm2_rx_count/us及rm2_feedback_current。主循环BeginCycle/KeepIdle在无底盘命令时补零速闭环；采集模式由MechCal输出，不覆盖已有运动命令。

> 2026-12-11 定位修正：field_rot_deg=45仅转XY，不叠加yaw；模块初始0度仍为0度。backend保留源坐标，field_pose单独保存XY旋转结果，等待恢复时不重复旋转。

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
