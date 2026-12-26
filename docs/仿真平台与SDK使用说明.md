# MiniRobot Studio 仿真平台与 SDK 使用说明

## 启动

在 MiniRobot 根目录运行 `./start.sh`，访问 `http://127.0.0.1:8765/`。无需安装 ROS 2，无需编译。

## 控制与状态接口

C++ SDK：`sdk/include/robot_control/robot.hpp`。

- `Robot robot;`
- `robot.set_velocity(v, w);`
- `robot.stop();`
- `robot.get_pose();`
- `robot.front_distance();`
- `robot.get_scan();`
- `robot.reset_scene("warehouse");`

Python SDK：`sdk/python/minirobot_sdk.py`。

SDK 连接本机 `127.0.0.1:8765`。速度指令必须周期刷新；超过约 0.65 秒没有收到新速度指令时，仿真核心自动停止机器人。

## 地图编辑

地图编辑前先停止外部控制程序。支持矩形货架/墙体、圆形障碍物、巡检点和初始位姿。编辑会校验地图几何与初始位置，提交后机器人复位并锁定运动。点击「启用运动」恢复。

地图通过 JSON 文件保存和加载。预设地图位于 `maps/`。

## 安全边界

减速与停车阈值属于教学仿真参数。仿真模型不能代替实体机器人安全控制器、功能安全评估或现场风险验证。
