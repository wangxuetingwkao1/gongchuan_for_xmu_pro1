"""Build offline UML views and complete debug-parameter catalog from this checkout.
Flow descriptions are maintained explicitly; the source manifest detects later changes.
"""
from pathlib import Path
import csv,re,json,hashlib,html,textwrap,unicodedata
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'docs/eye_station/uml'
OUT.mkdir(parents=True,exist_ok=True)
D=[]
def diagram(key,title,nodes,edges,notes=''):
    # nodes: (id,title,details,parameter-filter)
    D.append(dict(key=key,title=title,nodes=nodes,edges=edges,notes=notes))
diagram('00_architecture','上下位机与功能层',[
 ('nx','视觉上位机','维护边表、障碍和规划；下发路径，不发送底层速度','通讯'),
 ('wire','USART3协议层','vision_comm中断收帧 → 队列 → vision_cmd限额解析','通讯'),
 ('route','RouteExec路径/粗移调度','0x21旧路线；0x36新路径；0x22搜索；0x23排队粗移','路线'),
 ('eye','EyeStation四函数','Grab / Place / Back / Stack；一个周期只有一方控制底盘','入口'),
 ('loc','Loc统一定位','Action或G431，互斥USART2；统一Loc_Get位姿','定位'),
 ('arm','机构执行层','CAN1升降5、伸缩6、云台7；夹爪和料盘PWM','机构'),
 ('ui','USART1调试面板','本地元数据；按ID回读，不请求完整Q表','面板'),
 ('screen','UART4串口屏','启动按钮沿用原4字节0x45；先准备视觉控制权','通讯')],
 [('nx','wire','观测/路径/请求'),('wire','route','导航与粗移'),('wire','eye','31/33/35缓存'),('route','eye','空闲时运行 / 到站启动'),('loc','route','位姿'),('loc','eye','位姿'),('eye','arm','反馈闭环'),('ui','route','参数/入口'),('ui','eye','参数/入口'),('screen','route','启动')])
diagram('01_loop','5ms主循环与唯一底盘控制权',[
 ('l1','应用底盘PID / 启停区配置','AgvAction_ApplyBasePid；AgvRouteProfiles_Update','机构'),
 ('l2','刷新定位和视觉','Loc_Update；每周期最多解析8帧；处理串口屏按钮','定位'),
 ('l3','机构闭环与调试链路','Mech_Update先发送上周期目标；DbgLink_Update处理本轮输入','机构'),
 ('l4','RouteExec_Update','发布28/2A/2B、地图编辑、停机、粗移、路径执行','路线'),
 ('l5','本周期是否占用底盘?','路径/搜索/运行粗移占用；粗移仅排队时让机构继续收尾','0x23'),
 ('l6','EyeStation_Update','仅上一步返回0才调用；解析eye_cmd并执行当前Case','入口'),
 ('l7','回传与等待','0x29状态、观察记录、原0x25心跳；delay_ms(5)','通讯')],
 [('l1','l2',''),('l2','l3',''),('l3','l4',''),('l4','l5',''),('l5','l6','未占用'),('l5','l7','占用：跳过Eye'),('l6','l7',''),('l7','l1','下一周期')],
 'Mech_Update在状态机前，因此新目标通常于下一周期执行。导航占用时拒绝排入手动动作，H/0x38急停不受控制权限制。')
diagram('02_start','站内启动与停止条件',[
 ('e0','eye_cmd=1','eye_station=1~5；eye_batch=1~2；每次三件','入口'),
 ('e1','准备和任务码','setup_ready=1；task_valid=1；min_frames≥1；合法两轮数组','入口'),
 ('e2','资源与定位','无旧动作/跑点/相对运动；定位已清零并新鲜','定位'),
 ('e3','三轴反馈','5/6/7各至少3帧，帧龄≤100ms；云台机械零已建立','机构'),
 ('e4','Begin初始化','锁站号轮次；记录home位姿；清件数欠件；分槽；新job','入口'),
 ('e5','逐周期执行','停机/定位失效/机构离线/本步超时均检查','入口'),
 ('e6','正常结束','本组3件后active=0；放置可自动接抓回','入口'),
 ('stop','停止与故障','eye_cmd=2→250；故障→251；保持机构；复位eye_cmd=3','入口')],
 [('e0','e1',''),('e1','e2','通过'),('e2','e3','通过'),('e3','e4','通过'),('e4','e5',''),('e5','e6','三件结束'),('e5','stop','异常/停止'),('stop','e0','人工复位后重启')])
diagram('03_grab', '原料抓取：圆心XY对准后记录实际前限',
[('H', '进站回观察姿态', '云台作业角、伸缩0、抬净空，准备张爪100度', 'G0'),
 ('G0', 'G0 到观察位', '固定observe_ext/observe_lift；机构到位后进G1', 'G0'),
 ('G1', 'G1 圆心XY双轴逼近', 'type6：目标X/Y、dead、gain；连续新帧到位后记录实际前限，再等本件物块', 'G1'),
 ('G2', 'G2 下降对准并闭爪', '相机XY跟随；实际高度及新帧窗口到位后闭175度；固定模式按固定伸出', 'G2'),
 ('G3', 'G3 双限位后的跟随', '伸缩到最大且底盘到前限才抬高；跟回有效范围再去G2', 'G3'),
 ('G4', 'G4 兼容保留步', '直接回G2重新执行，不单独闭爪', 'G4'),
 ('G5', 'G5 闭爪等待', '动态仍跟随；闭爪遮挡后保持，等close_ms与软件角到位', 'G5'),
 ('G6', 'G6 抬高准备回盘', '实际到safe_lift后开始公共回盘放料', 'G6'),
 ('G7', 'G7 回盘放料', '底盘回记录位置；公共流程实际到位后张100度并抬高', 'G7'),
 ('G8', 'G8 本件完成', '成功只发一次43；未满三件换槽后回G0', 'G8'),
 ('G9', 'G9 丢目标恢复', '停止底盘和下探，抬至净空，换视觉缓存后回G0', 'G9'),
 ('DONE', '三件完成', '退出本站，交回路线调度', 'G8')],
[('H', 'G0', '观察准备完成'),
 ('G0', 'G1', '观察位到位'),
 ('G1', 'G2', '圆心已记且物块新帧确认'),
 ('G2', 'G5', '到位闭爪'),
 ('G2', 'G3', '伸缩及底盘双限位'),
 ('G3', 'G2', '恢复抓取窗口'),
 ('G4', 'G2', '兼容入口'),
 ('G5', 'G6', '闭爪等待完成'),
 ('G6', 'G7', '抬高到位'),
 ('G7', 'G8', '回盘放料及回位完成'),
 ('G8', 'G0', '下一件'),
 ('G8', 'DONE', '第三件'),
 ('G2', 'G9', '长时间丢目标'),
 ('G3', 'G9', '长时间丢目标'),
 ('G9', 'G0', '抬高完成')],
'G1只有首件真正按圆心X/Y移动；后两件沿用记录。到位后forward_limit=0，后续允许左右和后退，不允许越过该实际前限。无新圆心帧、越界帧或过期帧立即停止对圆心逼近。')

diagram('04_place','放置 / 暂存平放：一次精定位后三次预设放置',[
 ('P0','P0 空爪精定位环2','转移到观察姿态再张爪；新31经毫米误差闭环、相对yaw纠偏','P0'),
 ('P1','P1 可选低位复对','second_align=1才进；approach_lift，重新累计新31','P1'),
 ('P2','P2 料盘取本件','按任务码槽位；安全转移→伸/降到位→闭5°等待→抬起','P2'),
 ('P3','P3 目标环放置','按ring_yaw/ext[环号-1]；接触到位张80°等待→抬起','P3'),
 ('P4','P4 完成 / 换件','发一次43；未满3件回P2；第三件后可自动转抓回','P4')],
 [('P0','P1','启用二次定位'),('P0','P2','一次定位达标'),('P1','P2','二次达标'),('P2','P3','取料与抬起完成'),('P3','P4','放料与抬起完成'),('P4','P2','下一件')],
 'station2用eye_place；station4用eye_temp。两套独立参数。其像素窗口/gain等结构槽位当前未读，精定位用eye_align_*，不会因改eye_place.gain_u而变化。')
diagram('05_back','抓回：横向转云台、径向伸缩，再仅Z取物',[
 ('B0','B0 粗到当前环','ring_yaw/ext和approach_lift；安全转移到位后张爪','B0'),
 ('B1','B1 横向正对','type3目标颜色；gain_u×du修云台，每新帧限max_step_deg','B1'),
 ('B2','B2 径向对准','gain_v×dv修伸缩；限max_step_mm与ext_min/max','B2'),
 ('B3','B3 两轴复核','横向出窗回B1，纵向出窗回B2；新帧稳定且机构静稳','B3'),
 ('B4','B4 仅Z下探 / 闭爪 / 抬起','锁已对准云台伸缩；实际接触到位才闭爪；等待后抬净空','B4'),
 ('B5','B5 公共流程放回槽','抬起、收缩、转云台、伸降到位、张爪等待、抬起','B5'),
 ('B6','B6 完成 / 下一件','成功发一次43；未满3件回B0','B6'),
 ('BM','欠件分支','B0~3超时且空爪：记missing位，跳件，不伪造43','B3')],
 [('B0','B1','到位'),('B1','B2','u在窗'),('B2','B3','v在窗'),('B3','B1','u出窗'),('B3','B2','v出窗'),('B3','B4','连续新帧+三轴静稳'),('B4','B5','闭爪等待+抬起'),('B5','B6','放回完成'),('B6','B0','下一件'),('B3','BM','找料超时'),('BM','B0','下一件')])
diagram('06_stack','码垛：空爪示教与回放',[
 ('S0','S0 空爪精对2号底块','33毫米误差与相对yaw；观察高度实际用approach_lift','S0'),
 ('S1','S1 三个底块逐个示教','35 type4：先云台后伸缩复核；记实际yaw/ext与接触高度','S1'),
 ('S2','S2 同色料盘取料','根据首轮底块颜色找本轮槽；公共取料流程','S2'),
 ('S3','S3 回放并完成放料','公共流程包含回放、下降、张80°、等待和抬起','S3'),
 ('S4','S4 完成过渡','本Case仅切S5；物理张爪实际发生在S3公共流程','S4'),
 ('S5','S5 本件完成','发一次43；下件回S2；三件后退出','S5'),
 ('SD','底盘偏移检测','S2~S4：XY>teach_drift或yaw>0.5°，示教作废','S1'),
 ('SR','尚未开始张爪','若持料先放回原槽；随后S0重新精定位与示教','S1'),
 ('SF','已经开始张爪','报34并保持；不自动重放可能已放下的同一件','S3')],
 [('S0','S1','精对达标'),('S1','S2','三组读数齐'),('S2','S3','抓牢抬起'),('S3','S4','放料抬起'),('S4','S5',''),('S5','S2','下一件'),('S2','SD','偏移'),('S3','SD','偏移'),('SD','SR','release_started=0'),('SD','SF','release_started=1'),('SR','S0','空爪后')])
diagram('07_preset','公共盘槽取放子状态机',[
 ('A0','子步0 抬至safe_lift','三轴反馈有效；升降先到净空，低速判据80转子rpm','机构'),
 ('A1','子步1 收缩至17mm','升降已净空；实际伸缩到位才继续','机构'),
 ('A2','子步2 转云台至目标yaw','实际角误差<0.6°；不看PWM软件角；可同时等料盘','机构'),
 ('A3','子步3 伸至目标ext','云台已到位；伸缩误差<1.5mm且低速','机构'),
 ('A4','子步4 降至目标lift','三轴实际位置和速度均达标才发夹爪命令','机构'),
 ('A5','子步5 夹爪行程等待','取料闭5°/放料张80°；软件角到位且close/open_ms到时','机构'),
 ('A6','子步6 抬净空并结束','返回完成后上层才能43/换件；holding是软件判断','机构')],
 [('A0','A1','反馈到位'),('A1','A2','反馈到位'),('A2','A3','反馈到位/料盘等待'),('A3','A4','反馈到位'),('A4','A5','发开/合命令'),('A5','A6','等待完成')],
 '料盘等待从ArmPreset_Start计时，并检查软件角。升降/伸缩/云台用真实编码器；夹爪和料盘没有真实角度反馈。空爪观察姿态转移沿用前四段顺序，不自动开合夹爪。')
diagram('08_pixels','0x35像素闭环与新帧去重',[
 ('V0','完整14B帧校验','39 35 +10载荷+XOR+FF；相同图像可有物块和圆心两种帧','通讯'),
 ('V1','job / type / label匹配','当前站已运行；物块匹配当前任务；圆心单独分流','通讯'),
 ('V2','seq与可见性','各流独立去重；差值1~127；visible且未截边/未歧义；年龄≤frame_ms','通讯'),
 ('V3','计算高度对应爪心','f=clamp((lift-approach)/(contact-approach),0,1)','视觉'),
 ('V4','计算du / dv','目标像点按target→contact插值，再减当前u/v','视觉'),
 ('V5','每新帧修正一次','抓取：底盘横向+伸缩；抓回/示教：云台横向+伸缩','视觉'),
 ('V6','新帧窗口累计','du/dv都在窗口才累计；主循环重复同一帧不增加','视觉'),
 ('VL','不可用或丢失','不拿旧坐标追目标；抓取短丢停车保持、长丢回高位','G9')],
 [('V0','V1','校验通过'),('V1','V2','任务匹配'),('V2','V3','有效可见'),('V3','V4',''),('V4','V5',''),('V5','V6',''),('V2','VL','重复/旧/无效')])
diagram('09_navigation','新增0x36路径执行，不在MCU规划',[
 ('N0','接收路径并检查','path_id非0；count1~8；节点1~18且实测；控制权/停机/站内忙','路线'),
 ('N1','快照路径 / 幂等','同id同内容只回状态；同id不同内容拒绝；新id可替换旧路径','路线'),
 ('N2','stage0 收纳机构','净空→收缩→云台收纳→目标姿态；反馈就绪才走','路线'),
 ('N3','stage1 先原地转路向','由当前位置到下一节点算heading；不边规划边猜路','路线'),
 ('N4','stage2 平移锁航向','route_accel加速、末端减速；同向中间节点可半径通过','路线'),
 ('N5','转弯 / 下一段','转弯节点停准再转；同向节点保持行驶并回报2A经过','路线'),
 ('N6','stage3 最终复核','终点XY与规定yaw达标；至少5帧新定位；R点保留路向','路线'),
 ('N7','到站通知与作业','39+2A到达；auto_work=1进对应站，否则只停车','路线'),
 ('NF','暂停 / 故障','视觉控制时1s无完整帧、500ms定位失效、机构离线或超时停车','路线')],
 [('N0','N1','通过'),('N1','N2','新路径'),('N2','N3','收纳完成'),('N3','N4','角度达标'),('N4','N5','中间点'),('N5','N3','需转弯'),('N5','N4','同向直行'),('N4','N6','终点范围内'),('N6','N7','5新定位帧'),('N4','NF','异常/暂停')],
 '节点1~13是道路，14/15启停，16原料，17粗加工，18暂存。18节点初值全部未实测，不会盲跑。中间节点不启动状态机；最终16/17/18才按轮次启动。')
diagram('10_legacy','保留0x21旧区域路线与原过渡点',[
 ('L0','0x45 启动视觉流程','原43/45等4字节响应不改；交给视觉，清旧序列，等待21','通讯'),
 ('L1','扫码区 zone1','旧点1；到站39；扫码点是否必须独立仍待讨论','旧路线'),
 ('L2','第一轮原料 zone2','旧点2；到站39，自动抓取三件','旧路线'),
 ('L3','第一轮粗加工 zone3','旧点3过渡→点4；39后放三件，再自动抓回','旧路线'),
 ('L4','第一轮暂存 zone4','旧点5；39后平放三件；轮次转2','旧路线'),
 ('L5','第二轮原料 zone2','旧点6；39后抓取三件','旧路线'),
 ('L6','第二轮粗加工 zone3','旧点7过渡→点8；39后放三件、抓回','旧路线'),
 ('L7','第二轮暂存 zone4','旧点9；39后示教并码垛三件','旧路线'),
 ('L8','返回 zone0','旧点10过渡→点11；仅终点发39','旧路线'),
 ('LS','0x22 搜索','仍是场地dx/dy、time_ds与保留字节；扫码或原料高位小步；完成39','0x22')],
 [('L0','L1','21请求'),('L1','L2','21请求'),('L2','L3','作业完整结束后'),('L3','L4','完整结束后'),('L4','L5',''),('L5','L6',''),('L6','L7',''),('L7','L8',''),('L1','LS','找码'),('L2','LS','找料')],
 '旧点XY顺序、启停区1/2实测表保留。新18节点表不自动覆盖旧表。下一站请求可提前排一条，机构未收尾不会进入下一站。')
diagram('11_coarse','原0x23/0x24：忙时排队，空窗执行',[
 ('C0','接收原0x23','场地dx/dy int16、time_ds、request_id；字段全部不改','0x23'),
 ('C1','合法性 / 幂等','粗加工只Y，暂存只X；同id重发状态，不叠加位移','0x23'),
 ('C2','24 WAIT_TAIL=1','允许在取放主体忙时登记一条；继续原动作，等待空爪窗口','0x23'),
 ('C3','空爪收纳与定位等待','无holding/preset；允许的等待Case；抬净空、收缩、保持云台','0x23'),
 ('C4','锁定一次场地目标','target=开始时LocXY+dx/dy；按time_ds算速并受vmax限制','0x23'),
 ('C5','24 RUNNING=2','本周期只粗移占底盘；站内状态机暂停，不覆盖速度','0x23'),
 ('C6','连续新定位确认','误差≤dead、yaw达标、≥3新帧且保持100ms','0x23'),
 ('C7','24 DONE=3 / 重入视觉','停车；刷新home、清示教和旧缓存、换job，从本件Case0恢复','0x23'),
 ('CX','其他终态','4拒绝/5执行失败/6取消；换站或作业结束不执行残留请求','0x23')],
 [('C0','C1',''),('C1','C2','接受'),('C1','CX','非法/冲突'),('C2','C3','空爪窗口'),('C3','C4','机构就绪+新定位'),('C4','C5','锁目标'),('C5','C6','进入死区'),('C6','C7','确认完成'),('C2','CX','换站/停止'),('C5','CX','定位失效/超时')],
 '23只回24，不发39，不发43。排队等待不因忙超时直接FAILED。最多一条待执行请求；已有请求时不同新请求仍拒绝reason2。')
diagram('12_localization','Action / G431统一定位与清零',[
 ('O0','停车切源','loc_request=1 Action / 2 G431；两者同USART2且不共存','定位'),
 ('O1','只初始化选中模块','切换后清有效标志和零点；等待该源新完整帧','定位'),
 ('O2','源解析与新鲜度','Action后台原恢复逻辑；G431旧14B或新17B；帧龄≤500ms','定位'),
 ('O3','软件清零 / 启停区对齐','zero_cmd1当前为0；2按zone2_x/y/yaw建立软件变换','定位'),
 ('O4','统一输出','Loc_Get / Loc_GetYaw；镜像loc_x/y/yaw；各控制同一位姿','定位'),
 ('O5','有效 / 无效回传','0x28 25Hz；无效位清0；不把坏数据当有效障碍投影基准','通讯'),
 ('OF','定位失效处理','新36停当前路径等上位机重发；旧21的Action接续仍等恢复续原段','路线')],
 [('O0','O1','允许切源'),('O1','O2',''),('O2','O3','收到数据后人工清零'),('O3','O4',''),('O4','O5',''),('O4','OF','失效'),('O2','O4','已清零后持续更新')],
 '软件清零不向Action/G431写内部零点。17B协议只是F407新增接收选择，尚未修改G431板端固件。')
diagram('13_panel','面板操作和串口响应',[
 ('U0','打开新面板','start.bat；读本地元数据；USART1 460800','面板'),
 ('U1','连接 / 按ID读数','P用于双向诊断；Q id仅回读当前页/监控，不拉完整参数表','面板'),
 ('U2','校准 / 任务码','定位源与零点；三轴反馈；像点/姿态；setup_ready/task_valid','入口'),
 ('U3','选择作业 / 轮次','按钮写station/batch/cmd=1；每次三件；H停止，复位再重启','入口'),
 ('U4','跑点副面板','切控制权、编辑/采点、复制旧点、JSON导入导出','路线'),
 ('U5','先只跑点再自动作业','取消auto_work只跑点；确认线路后再开启到站自动作业','路线'),
 ('U6','实时核对','Case/子步/时间/视觉seq与job/机构反馈/夹爪命令与软件角','面板')],
 [('U0','U1',''),('U1','U2',''),('U2','U3','独立动作'),('U2','U4','导航联调'),('U4','U5',''),('U3','U6',''),('U5','U6','')],
 '参数和地图写入RAM；JSON导出用于跨电脑和重启后恢复，不等于Flash保存。夹爪软件角不是实测角；断开面板不自动让视觉丢线策略失效。')

# Make terminal branches explicit in the state diagrams.
for diagram_data,step,case in [(D[3],'G8','G0'),(D[5],'B6','B0'),(D[6],'S5','S2')]:
    prefix=step[0];end=prefix+'DONE'
    diagram_data['nodes'].append((end,'本站结束','三件处理完成；退出本站，交回调度控制','入口'))
    diagram_data['edges'].append((step,end,'第三件完成'))
    if prefix=='B':diagram_data['edges'].append(('BM',end,'第三件欠件'))
D[4]['nodes'] += [('PDONE','放置结束 / 自动抓回','三件完成，auto_back开启且station2才自动进入抓回','P4')]
D[4]['edges'].append(('P4','PDONE','第三件完成'))

# Extract every numeric-ID parameter from the actual debug table, including legacy rows.
ITEMS=[]
for source in ['USER/dbg_link.c','USER/eye_debug_table.inc','USER/route_debug_table.inc']:
    content=(ROOT/source).read_text('utf8',errors='replace')
    for m in re.finditer(r'\b(F32RW|F32RO|U8RW|U8RO|U32RO)\(\s*(\d+)\s*,',content):
        start=m.end();i=start;depth=1;quote=False;escape=False
        while i<len(content) and depth:
            c=content[i]
            if escape:escape=False
            elif c=='\\' and quote:escape=True
            elif c=='"':quote=not quote
            elif not quote:
                if c=='(':depth+=1
                if c==')':depth-=1
            i+=1
        a=next(csv.reader([m[2]+','+content[start:i-1]],skipinitialspace=True,escapechar='\\'))
        if len(a)<6:raise ValueError((source,m[2],a))
        rw=m[1].endswith('RW')
        ITEMS.append(dict(id=int(a[0]),name=a[1],expr=a[2],type=m[1].replace('RW','').replace('RO',''),rw=rw,
            low=a[3] if rw else '',high=a[4] if rw else '',unit=a[-3],scope=a[-2],desc=a[-1],source=source,line=content.count('\n',0,m.start())+1))
assert len({x['id'] for x in ITEMS})==len(ITEMS)

# Boot initializer lookup (not live board values).
SOURCES={str(p.relative_to(ROOT)).replace('\\','/'):p.read_text('utf8',errors='replace') for p in list((ROOT/'USER').glob('*.c'))+[ROOT/'RCSLIB/G431_GPS.c']}
def default(item):
    expr=item['expr'];m=re.fullmatch(r'(eye_\w+)\.(\w+)(?:\[(\d)\])?',expr)
    if m:
        src=SOURCES['USER/eye_params.c'];b=re.search(r'volatile EyeSetting '+m[1]+r'\s*=\s*\{(.*?)\n\};',src,re.S)
        if b:
            field=re.search(r'\.'+m[2]+r'\s*=\s*(\{[^}]*\}|[^,\n]+)',b[1])
            if field:return field[1].strip('{} ').split(',')[int(m[3])].strip() if m[3] else field[1].strip()
    m=re.fullmatch(r'eye_tray_pose\[(\d)\]\.(\w+)',expr)
    if m:return dict(yaw='-146',ext='17',lift='-10')[m[2]]
    if expr.startswith('route_nodes['):return '0（未实测）'
    if expr.startswith('eye_taught['):return '示教后产生'
    if expr.startswith('eye_colors[') or expr.startswith('eye_rings['):return str(int(re.findall(r'\[(\d)\]',expr)[1])+1)+'（任务码覆盖）'
    if expr.startswith('route_panel_nodes['):return '14' if '[0]' in expr else '0'
    if expr.startswith('rm1_rx_count['):return '0 → 中断累计'
    for key in ['USER/eye_params.c','USER/route_exec.c','USER/loc_source.c','USER/arm_motor.c','RCSLIB/G431_GPS.c']:
        for declaration in re.finditer(r'^(?:volatile\s+)?(?:static\s+)?(?:float|uint8_t|uint32_t)\s+([^;]+);',SOURCES[key],re.M):
            if not re.fullmatch(r'[A-Za-z_]\w*',expr):continue
            for slot in declaration[1].split(','):
                z=re.fullmatch(re.escape(expr)+r'\s*(?:=\s*(.*))?',slot.strip())
                if z:return z[1].strip() if z[1] else '0'
    if re.fullmatch(r'(gimbal|ext|lift)_(spd|ang)_pid\.\w+',expr):
        src=SOURCES['USER/arm_motor.c'] if expr.startswith('gimbal') else SOURCES['USER/mechanism_control.c']
        z=re.search(re.escape(expr)+r'\s*=\s*([^;]+)',src)
        if z:return z[1].strip()
    return '运行量 / 见源码' if not item['rw'] else '见源码或启停区配置'

def bind(x):
    n=x['name'];desc=x['desc']
    if '预留：' in desc:return '预留未读','未使用'
    for station,label,prefix in [('grab','抓取','G'),('place','放置','P'),('temp','暂存平放','P'),('back','抓回','B'),('stack','码垛','S')]:
        if n.startswith('eye_'+station+'_'):
            f=n[len('eye_'+station+'_'):]
            if station=='grab':
                case={'observe_lift':'G0 G9','approach_lift':'G3 G4','contact_lift':'G5 G6','safe_lift':'G0 G6 G7','observe_ext':'G0'}.get(f,'G2 G3 G4 G5 G6')
            elif station in ('place','temp'):case='P3' if f.startswith('ring_') or f=='contact_lift' else 'P0 P1 P2 P3' if f=='safe_lift' else 'P1' if f=='approach_lift' else 'P0 P1'
            elif station=='back':case='B0' if f.startswith('ring_') else 'B4' if f=='contact_lift' else 'B0 B5' if f=='safe_lift' else 'B0 B1 B2 B3'
            else:case='S0 S1 S2 S3' if f=='safe_lift' else 'S0' if f=='observe_ext' else 'S1 S3' if f=='contact_lift' else 'S1'
            return label,case
    if n.startswith('route_'):return '路线','N0 N1 N2 N3 N4 N5 N6 N7 L0 L1 L2 L3 L4 L5 L6 L7 L8 U4 U5'
    if n.startswith('ring_shift'):return '0x23','C0 C1 C2 C3 C4 C5 C6 C7 CX'
    if n.startswith(('loc_','g431_','zone2_')):return '定位','O0 O1 O2 O3 O4 O5'
    if n.startswith(('gimbal_','ext_','lift_','arm_')):return '机构','A0 A1 A2 A3 A4 A5 A6'
    if n.startswith('eye_align_'):return '精定位','P0 P1 S0'
    if n.startswith(('eye_tray_','eye_taught_')):return '盘槽 / 示教','G7 P2 B5 S1 S2 S3'
    special={'eye_auto_back':'P4','eye_second_align':'P0 P1','eye_min_frames':'G2 G4 G5 P0 P1 B3 S0 S1',
      'eye_open_deg':'G0 P0 P1 B0 S0','eye_close_deg':'G6 P2 B4 S2','eye_release_deg':'G7 P3 B5 S3',
      'eye_claw_close_ms':'G6 P2 B4 S2','eye_claw_open_ms':'G0 G7 P0 P3 B0 B5 S0 S3','eye_tray_ms':'G7 P2 B5 S2',
      'eye_circle_stop_v':'G1','eye_circle_mm_px':'G1','eye_circle_margin':'G1','eye_teach_drift':'S2 S3 S4',
      'eye_frame_ms':'V2 G2 G3 G4 G5 G6 B1 B2 B3 P0 P1 S0 S1'}
    if n in special:return '公共参数',special[n]
    if n.startswith('eye_'):return '入口 / 公共监控','入口 G0 G1 G2 G3 G4 G5 G6 G7 G8 G9 P0 P1 P2 P3 P4 B0 B1 B2 B3 B4 B5 B6 S0 S1 S2 S3 S4 S5'
    if x['source']=='USER/dbg_link.c':return '原有兼容表项','旧路线 / 原接口；并非全部用于新四状态机'
    return '公共','公共'
for x in ITEMS:x['default']=default(x);x['group'],x['cases']=bind(x)
ITEMS.sort(key=lambda x:x['id'])
(OUT/'parameters.json').write_text(json.dumps(ITEMS,ensure_ascii=False,indent=2),'utf8')
with (OUT/'parameters.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['ID','参数名','表达式','类型','可写','源码初值_非实测','范围下限','范围上限','单位','分组','关联Case','说明','参数表文件','行'])
    for x in ITEMS:w.writerow([x[k] for k in ['id','name','expr','type','rw','default','low','high','unit','group','cases','desc','source','line']])

# SVG state diagrams: standard rounded states, directed transitions, offline/self-contained.
def wrap_label(text,limit=46):
    lines=[];line='';size=0
    for ch in text:
        width=2 if unicodedata.east_asian_width(ch) in 'WF' else 1
        if size+width>limit:lines.append(line);line='';size=0
        line+=ch;size+=width
    if line:lines.append(line)
    return lines
def svg(d):
    ns=d['nodes'];cols=3;w=1280;cw=350;ch=130;gx=65;gy=65;dx=410;dy=220
    positions={}
    for i,n in enumerate(ns):
        row=i//cols;col=i%cols
        if row%2:col=cols-1-col
        positions[n[0]]=(gx+col*dx,gy+row*dy)
    height=gy+((len(ns)+2)//3-1)*dy+ch+65
    out=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {height}" role="img" aria-label="{html.escape(d["title"])}"><defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="#64748b"/></marker></defs>']
    for number,(a,b,label) in enumerate(d['edges'],1):
        x,y=positions[a];xx,yy=positions[b]
        if y==yy:
            start=(x+cw,y+ch/2) if xx>x else (x,y+ch/2);end=(xx,yy+ch/2) if xx>x else (xx+cw,yy+ch/2)
            path=f'M {start[0]} {start[1]} L {end[0]} {end[1]}'
            lx=(start[0]+end[0])/2;ly=start[1]-9
        elif abs(x-xx)<1:
            start=(x+cw/2,y+ch) if yy>y else (x+cw/2,y)
            end=(xx+cw/2,yy) if yy>y else (xx+cw/2,yy+ch)
            path=f'M {start[0]} {start[1]} L {end[0]} {end[1]}';lx=start[0]+8;ly=(start[1]+end[1])/2
        else:
            side=25 if yy<=y else w-25
            start=(x,y+ch/2) if side==25 else (x+cw,y+ch/2)
            end=(xx,yy+ch/2) if side==25 else (xx+cw,yy+ch/2)
            path=f'M {start[0]} {start[1]} L {side} {start[1]} L {side} {end[1]} L {end[0]} {end[1]}'
            lx=side+5 if side==25 else side-130;ly=(start[1]+end[1])/2
        out.append(f'<path d="{path}" fill="none" stroke="#64748b" stroke-width="1.5" marker-end="url(#arrow)"/>')
        if label:
            out.append(f'<g><title>{number}. {html.escape(label)}</title><circle cx="{lx}" cy="{ly-4}" r="9" fill="#fff" stroke="#94a3b8"/><text x="{lx}" y="{ly}" text-anchor="middle" font-size="10" fill="#334155">{number}</text></g>')
    for ident,title,detail,query in ns:
        x,y=positions[ident];out.append(f'<g class="state" data-query="{html.escape(query)}" tabindex="0"><title>{html.escape(detail)}</title><rect x="{x}" y="{y}" width="{cw}" height="{ch}" rx="14" fill="#fff" stroke="#64748b"/><text x="{x+14}" y="{y+29}" font-size="17" font-weight="600" fill="#0f172a">{html.escape(title)}</text>')
        lines=wrap_label(detail)
        for j,line in enumerate(lines[:4]):out.append(f'<text x="{x+14}" y="{y+53+j*18}" font-size="13" fill="#334155">{html.escape(line)}</text>')
        out.append('</g>')
    out.append('</svg>');return ''.join(out)

md=['# 眼在手上：最终代码逻辑与全部参数 UML','',
 '快照日期：2026-12-07。源码：桌面 `agv_stm32_eye_hand_v1`。代码先完成和验证，再生成本文件。',
 '','上位机负责路径规划；下位机不增加规划器。到站默认自动作业，`route_auto_work=0`切只跑点。旧通讯字段与帧长度保留，23粗移继续使用24反馈。',
 '',f'本索引覆盖实际参数表 **{len(ITEMS)}项**，包含新功能及保留兼容项。源码初值不是板端实时值；原有表项可能受启停区配置覆盖。',
 '','[离线可视化与搜索](index.html) · [全部参数CSV](parameters.csv) · [全部参数JSON](parameters.json)',
 '','## 固定阈值（当前不能在面板独立调）','',
 '- 主循环5ms；视觉解析最多8帧/周期；定位失效500ms；机构反馈100ms、至少3帧。',
 '- 机构到位：云台误差<0.6°，伸缩/升降<1.5mm，各轴转子速度<80rpm。',
 '- 公共机构转移收缩17mm；原料底盘位置P=2、航向P=2、航向死区0.5°、限速0.7rad/s。',
 '- 空爪毫米精定位拒绝|相对yaw|>30°；码垛偏航漂移阈值0.5°。',
 '- 新路径终点至少5帧新定位；粗移≥3帧新定位并保持100ms；运动超时max(3s,距离/实际限速+2s)。',
 '- 26重发500ms、28位姿40ms、29状态200ms、2B节点间隔10ms、25心跳500ms。',
 '- 视觉控制时1秒无完整帧停车；面板持有控制权的只跑点可不依赖视觉心跳。','']
for d in D:
    mmd=['flowchart TD']
    for ident,title,detail,query in d['nodes']:mmd.append(f'  {ident}["{title}<br/>{detail}"]')
    for a,b,label in d['edges']:mmd.append(f'  {a} -->'+(f'|"{label}"|' if label else '')+f' {b}')
    source='\n'.join(mmd)+'\n';(OUT/(d['key']+'.mmd')).write_text(source,'utf8')
    pu=['@startuml','hide empty description','skinparam shadowing false','skinparam state {','  BackgroundColor White','  BorderColor #64748b','}']
    for ident,title,detail,query in d['nodes']:
        pu += [f'state "{title}" as {ident}',f'{ident} : {detail}']
    pu.append('[*] --> '+d['nodes'][0][0])
    for a,b,label in d['edges']:pu.append(a+' --> '+b+(' : '+label if label else ''))
    for ident,title,detail,query in d['nodes']:
        if ident.endswith('DONE'):pu.append(ident+' --> [*]')
    pu.append('@enduml')
    (OUT/(d['key']+'.puml')).write_text('\n'.join(pu)+'\n','utf8')
    d['svg']=svg(d);(OUT/(d['key']+'.svg')).write_text(d['svg'],'utf8')
    md+=['## '+d['title'],'',d['notes'],'','```mermaid',source.rstrip(),'```','']

# UML class source includes every registered field, grouped to keep each class manageable.
classes=['classDiagram']
groups={}
for x in ITEMS:groups.setdefault(x['group'],[]).append(x)
for i,(group,items) in enumerate(groups.items()):
    cname='ParamGroup'+str(i);classes+=[f'  class {cname}["{group}"] {{']
    classes += [f'    +{x["type"]} {x["name"]}'+('' if x['rw'] else ' read_only') for x in items]
    classes.append('  }')
(OUT/'14_all_parameters_classes.mmd').write_text('\n'.join(classes)+'\n','utf8')
md+=['## 全量参数索引','',
 '预留字段已明确标为“预留未读”。特别是放置/平放的像素gain/window字段，目前实际精定位使用eye_align_*。',
 '','| ID | 参数 / 表达式 | 源码初值 | 权限 / 范围 | 关联Case | 说明 |','|---|---|---|---|---|---|']
for x in ITEMS:
    esc=lambda v:str(v).replace('|','/').replace('\n',' ')
    md.append('| '+' | '.join(map(esc,[x['id'],f'`{x["name"]}` / `{x["expr"]}`',x['default'],('RW '+x['low']+'…'+x['high']) if x['rw'] else 'RO',x['cases'],x['desc']]))+' |')
md+=['','## 尚未被代码证明的实物条件','',
 '- 新18节点坐标尚未采集，ready初值0；旧11点仍原样保留，导入必须核对定位原点和坐标方向。',
 '- 新机构行程、相机爪心偏置、PID和云台ID/减速比需实测。默认云台CAN1 ID7、36倍转子角。',
 '- 动态抓取软件允许跟随与合爪并行，但模拟不能证明实物可见、夹牢或无碰撞。',
 '- 扫码独立点是否必要、双串口连续数据压力测试仍在待办；G431板端新17B发送未实现。',
 '- 0x23的单条排队不等于无限队列；正在执行23时新request_id仍会收到reason2。','']
(OUT/'ALL_LOGIC_AND_PARAMETERS.md').write_text('\n'.join(md),'utf8')
manifest={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in list(SOURCES)+['USER/eye_debug_table.inc','USER/route_debug_table.inc','USER/dbg_link.c','USER/vision_comm.h']}
(OUT/'source_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),'utf8')

body=[]
for d in D:body.append(f'<section id="{d["key"]}"><h2>{html.escape(d["title"])}</h2><p>{html.escape(d["notes"])}</p><div class="diagram">{d["svg"]}</div><p class="small">{html.escape('；'.join(str(i)+'. '+a+' → '+b+('：'+label if label else '') for i,(a,b,label) in enumerate(d['edges'],1)))}</p><p class="small"><a href="{d["key"]}.mmd">Mermaid源文件</a> · <a href="{d["key"]}.puml">PlantUML源文件</a> · <a href="{d["key"]}.svg">独立SVG</a></p></section>')
nav=''.join(f'<a href="#{d["key"]}">{html.escape(d["title"])}</a>' for d in D)
rows=''.join('<tr data-search="'+html.escape(' '.join(str(x[k]) for k in ['id','name','expr','desc','group','cases']).lower(),quote=True)+'" data-group="'+html.escape(x['group'])+'">'+''.join(f'<td>{html.escape(str(v))}</td>' for v in [x['id'],x['name'],x['expr'],x['default'],'RW' if x['rw'] else 'RO',x['low']+'…'+x['high'] if x['rw'] else '—',x['unit'],x['cases'],x['desc']])+'</tr>' for x in ITEMS)
PAGE='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>AGV眼在手上 · 代码UML与参数</title><style>
*{box-sizing:border-box}html{scroll-behavior:smooth}body{margin:0;background:#f6f7f9;color:#172033;font:15px/1.65 'Segoe UI','Microsoft YaHei',sans-serif}aside{position:fixed;width:230px;inset:0 auto 0 0;padding:22px 16px;background:#fff;border-right:1px solid #d9dee6;overflow:auto}aside a{display:block;padding:7px 0;color:#294b73;font-size:13px;text-decoration:none}main{margin-left:230px;padding:28px 34px;max-width:1800px}h1{font-size:25px;margin:0 0 12px}h2{font-size:21px;margin:0 0 10px}section{padding:25px 0;border-top:1px solid #d9dee6;scroll-margin-top:16px}.note{background:#e8eef6;padding:15px 18px;border-left:3px solid #355e8d}p{max-width:1100px}.small{font-size:12px;color:#596578}.diagram{background:white;border:1px solid #d9dee6;overflow:auto}.diagram svg{width:100%;min-width:860px;display:block;font-family:'Segoe UI','Microsoft YaHei',sans-serif}.state{cursor:pointer}.state:hover rect{fill:#e8eef6;stroke:#355e8d;stroke-width:2}a{color:#294b73}input,select,button{font:inherit;padding:7px 10px;border:1px solid #b6c0ce;border-radius:4px;background:#fff;color:#172033}input{width:390px;max-width:100%}.toolbar{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin:16px 0;position:sticky;top:0;background:#f6f7f9;padding:10px 0;z-index:2}.table-wrap{overflow:auto;max-height:740px;background:#fff;border:1px solid #d9dee6}table{border-collapse:collapse;font-size:12px;min-width:1540px;width:100%}th,td{padding:9px 12px;border-bottom:1px solid #e2e6ed;vertical-align:top;text-align:left}th{position:sticky;top:0;background:#edf1f6;z-index:1}td:nth-child(2),td:nth-child(3){font-family:Consolas,monospace;white-space:nowrap}td:last-child{min-width:280px}code{font-family:Consolas,monospace}li{margin:5px 0}@media(max-width:800px){aside{position:static;width:auto;max-height:230px}main{margin:0;padding:20px}.diagram svg{min-width:860px}}
</style><aside><strong>眼在手上 · 代码UML</strong><p class="small">2026-12-07 · 桌面新副本<br>离线可用，无外部脚本</p>__NAV__<a href="#params">全部参数（__COUNT__项）</a><a href="ALL_LOGIC_AND_PARAMETERS.md">完整Markdown</a><a href="parameters.csv">参数CSV</a><a href="source_manifest.json">源码快照</a></aside><main><h1>先看流程，再按Case找参数</h1><p class="note">上位机规划；下位机只执行路线。原通讯协议保留，0x23排队粗移仍在。到站默认自动作业，<code>route_auto_work=0</code>切只跑点。<br>图基于最终代码快照；已编译与模拟验证，未烧录、未完成机械/视觉标定。</p><p>点击任意状态框，会跳到相关参数。四个动作、公共机构子步、导航、旧区域流程、粗移与定位分图展示，避免挤成一张不可读的大图。</p>__DIAGRAMS__<section id="params"><h2>全部参数与关联Case</h2><p>包含新增功能和保留兼容表项。源码初值不是板端实值；原有兼容参数不一定被新版四套动作读取。明确未读的结构字段已标为“预留”。</p><div class="toolbar"><input id="query" placeholder="搜索名称、ID、Case，如 G5 / route_speed / 0x23"><select id="group"><option value="">全部分组</option>__OPTIONS__</select><button id="clear">清除筛选</button><span id="counter"></span></div><div class="table-wrap"><table><thead><tr><th>ID</th><th>参数名</th><th>源码表达式</th><th>源码初值</th><th>权限</th><th>范围</th><th>单位</th><th>关联Case</th><th>说明</th></tr></thead><tbody>__ROWS__</tbody></table></div></section><section><h2>固定阈值与实物待确认</h2><ul><li>三轴到位：0.6° / 1.5mm / 转子80rpm；CAN反馈100ms与至少3帧。</li><li>公共收缩17mm；新路径最终5帧定位；粗移3新帧且100ms。</li><li>定位失效500ms；视觉控制时1s无完整帧停车；28位姿25Hz、29状态5Hz。</li><li>18节点初值未实测，不会自动套规则书坐标。保留的旧11点须与当前定位坐标系一致。</li><li>云台ID7/减速比36、爪心像点、机械行程与PID需实测。夹爪软件角不是物理反馈。</li><li>扫码是否独立点、双串口持续收数压测、G431板端新协议仍在待办。</li></ul></section></main><script>
const q=document.getElementById('query'),g=document.getElementById('group'),rows=[...document.querySelectorAll('tbody tr')];function filter(){const words=q.value.toLowerCase().trim().split(/\\s+/).filter(Boolean);let count=0;for(const r of rows){let show=(!g.value||r.dataset.group===g.value)&&words.every(w=>r.dataset.search.includes(w));r.hidden=!show;if(show)count++;}document.getElementById('counter').textContent=`显示 ${count} / ${rows.length} 项`;}
q.addEventListener('input',filter);g.addEventListener('change',filter);document.getElementById('clear').onclick=()=>{q.value='';g.value='';filter();};document.querySelectorAll('.state').forEach(el=>el.onclick=()=>{q.value=el.dataset.query;g.value='';filter();document.getElementById('params').scrollIntoView();});q.value=new URLSearchParams(location.search).get('q')||'';filter();
</script></html>'''
PAGE=PAGE.replace('__NAV__',nav).replace('__COUNT__',str(len(ITEMS))).replace('__DIAGRAMS__',''.join(body)).replace('__OPTIONS__',''.join('<option>'+html.escape(x)+'</option>' for x in groups)).replace('__ROWS__',rows)
(OUT/'index.html').write_text(PAGE,'utf8')
print('Generated',len(D),'UML views,',len(ITEMS),'parameter rows; offline HTML, SVG, Mermaid, Markdown, CSV, JSON.')
