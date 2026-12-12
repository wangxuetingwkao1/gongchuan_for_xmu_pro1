# 2026-12-12 相对移动轴向修复

## 结论与范围

用户最终确认：零航向时，新作业+X朝车后，+Y朝车右；固定车头不跟云台转。四轮ID为1左前、2右前、3右后、4左后。前面“X前/Y左”的推断不再采用。

定位层45°安装变换不改。旧RCS轮组接口X向右、Y向前。新相对位移控制缺少这两个接口之间的90°轴向转换，不能靠再改定位旋转角来补。

相对单测调用Action_Localization_RelativeMoveTo，新BackRight接口在轮组输出前将(后,右)转换为(右,-后)。为保留原地图过滤，过滤输入仍是旧控制层(-后,-右)，过滤之后才转轮组输入。

原Action_Localization_MoveTo、原路线、视觉相对逼近调用保持原有行为；此次没有对它们作全流程轴向修订。当前夹爪现场闭合值10°及其他机构/PID参数均保留。

## 文件

- USER/agv_mission.c：只改相对单测调用，新只读版本base_rel_axes_version=1。
- USER/action_localization.c/.h：位置环共用内部实现，新增相对单测明确轴向出口。
- RCSLIB/RCS_BaseMove.c/.h：拆出共用轮组输出，保留原BaseMove_P2P并新增BaseMove_BackRight。
- USER/eye_debug_table.inc：追加Q8332版本字段。
- pid_tuner/agv_setup_panel.py：X后/Y右说明，启动前回读Q8332=1，旧固件不下发启动。

## 验证

实际C位置环接实际C四轮运动学，使用独立四轮正解回灌位姿的离线模型。旧接口的5mm Y目标20秒内未完成，模型路程993.9mm；修复后±X/±Y四方向在0/90/180度航向下均到达0.5mm窗口，5mm单测模型路程<12mm。该路程是模型结果，不是实车测量；真实电机极性、轮胎/打滑、PID响应仍需实车验证。

CAN1/CAN2反馈与分组测试、相对调度、定位源、原路线及五站实际C回归通过。站内回归里旧的175°断言已改成当前eye_close_deg参数，因此保留现场10°而不恢复旧角。Qt真实ACK事务覆盖旧版本拒绝启动、新版启动、设原点与占用拒绝。两种总线Keil V6.24均0错误0警告。

## 烧录及首次核对

默认烧OBJ/F407Practice.hex（CAN1）；CAN2用OBJ/F407Practice_CAN2.hex。源码默认MOTOR_CAN_BUS=1。

烧后重开面板，相对页“轴转换版本”应为1。定位有效、起点建立后，先把X和转角填0、Y填5，低速检查是否朝车右，完成后Y应比起点约增加5mm。首次可填速度20mm/s、超时3s，确认实际电机方向后再调快。未验证前不要直接做长距离。

## Keil写入慢检查

只读查看后全部Cancel退出，没有改变探针配置、没有烧录或复位目标。当前Max Clock已10MHz、SW口、Erase Sectors、Program与Verify勾选，STM32F4xx 512KB算法、RAM0x20000000/0x1000。未发现“时钟被设得很低”或“整片擦除”的明显误配。期间曾弹Cannot access target hardware，设置页当前No Debug Unit Device found。需要接好DAP后实际计时Program阶段并核对探针传输/稳定性，不能仅凭这些设置断言某项提速必定奏效。

## DAP重新接通后的复查

用户重新连接后，Windows正常识别WCH CMSIS-DAP（VID1A86/PID8012，WinUSB驱动），USB父级是本机AMD USB控制器。Keil显示固件2.0.0，SWD IDCODE 0x2BA01477，ARM CoreSight SW-DP，Max Clock10MHz。Keil版本5.43.1、CMSIS_AGDI1.33.24。未发现低频设置或旧版HID驱动这一类明显原因。只读查看后Cancel退出，未改变设置、未触发下载/复位/运行；Program阶段实际用时尚未测量，下一步需经用户确认后做真实烧录计时，不能将连接恢复等同于速度问题已解决。
