# MiniRobot Studio V0.5.1 更新记录

- 从发行包中移除 `ros2_ws` 及其 ROS 2 功能包、Bridge、接口定义、Launch、URDF 和 RViz 配置。
- 移除 `install.sh`、`build_chapter2.sh` 和 ROS 模式启动流程。
- 将原有 C++ 头文件 SDK 移至 `sdk/include/robot_control/robot.hpp`。
- 增加独立 Python SDK：`sdk/python/minirobot_sdk.py`，提供 `get_state()` 用于自动化验收。
- 将仿真启动简化为 `./start.sh`，无需 ROS 2、colcon 或平台编译。
- 清理网页中的 ROS 2 通信监测、TF/RViz 页面和内嵌课程操作面板，保留纯仿真、地图编辑、遥测和手动调试。
- 保留仓储地图、矩形货架、激光雷达首回波、减速/停车、旋转锁定及地图 JSON 编辑。
- 更新 2.4 实验指导：SDK 从独立 `sdk/` 目录获取，ROS 2 工作空间由学员在平台目录之外创建。
