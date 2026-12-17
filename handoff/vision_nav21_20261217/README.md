# 视觉同步：跑点 0x21 改回旧区域号

来源 `D:/agv_vision_pro-main (1).zip`。只给视觉同步用，未替换原 ZIP，未部署 NX。

当前下位机 `RouteExec_OnFrame(0x21)` 按**旧区域号**查本站跑点表；新视觉默认发
`MOVE_ABS x y yaw` 坐标，首字节会被误当成区域号，且坐标/区域目的地不一致。
本补丁把默认导航改回区域序列 `1→2→3→4→2→3→4→0`，由下位机用自己的实测跑点表。
不改站内 0x35/0x43 流程。

## 修改文件

- `agv_vision/task_manager_node_manual.py`：`_send_navigate` 对区域 1~3 也发 `MOVE_ABS {zone}`，不再发坐标。
- `agv_vision/serial_protocol.py`：`car_move_to_zone` 放开区域 1~3（0~4）。
- `agv_vision/serial_bridge_node.py`：只同步指令说明。
- `test/test_task_manager_manual.py`、`test/test_serial_protocol_frames.py`：对应断言同步。

## 合并方式

在视觉 `agv_vision` 包根目录应用 `vision_nav21.patch`：

```
git apply /path/to/vision_nav21.patch
```

或把本目录 `agv_vision/` 下同名源文件合并到视觉同名文件；`test/` 为对应测试副本。
合并前保留视觉同学后续改动。

## 必须同时确认

- 下位机需支持 0x46 强启（本轮固件已加；见 `USER/route_exec.c`）。
- 视觉和板端必须是同一启停区的实测跑点表；区域 1~3 不再用视觉坐标自动落点。
- 放置/暂存首件的 0x35 无效 yaw（32767）视觉侧已按 2026-12-17 说明完成并部署 NX；`handoff/vision_yaw999_20261217` 是旧999接口历史补丁，不再要求视觉应用。
- 原 ZIP 未改。未运行视觉 ROS 测试（本机无 rclpy），只做补丁应用检查和 Python 语法检查。
