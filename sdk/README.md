# MiniRobot SDK

本目录只提供设备 SDK，不包含 ROS 2 代码或构建系统。

## C++ SDK

头文件：`include/robot_control/robot.hpp`

```cpp
#include "robot_control/robot.hpp"

Robot robot;
Pose pose = robot.get_pose();
robot.set_velocity(0.2, 0.0);
robot.stop();
```

编译时添加 include 路径并使用 C++17：

```bash
g++ -std=c++17 -pthread -I sdk/include your_program.cpp -o your_program
```

## Python SDK（可选）

模块：`python/minirobot_sdk.py`

```python
from minirobot_sdk import Robot
robot = Robot()
pose = robot.get_pose()
scan = robot.get_scan()
state = robot.get_state()
```

## 接口

- `set_velocity(v, w)`：线速度 m/s、角速度 rad/s。
- `stop()`：发送零速度。
- `get_pose()`：获取 x、y、theta。
- `front_distance()`：前方 ±30° 最近测距。
- `get_scan()`：获取 72 束测距数据。
- Python `get_state()`：获取完整状态、轨迹、碰撞次数和地图信息。
- `reset_scene(name)`：切换预设或自定义场景。

SDK 通过本机 `127.0.0.1:8765` 访问 MiniRobot 仿真核心。启动仿真前，SDK 调用会报连接错误。速度指令应周期刷新；约 0.65 秒未收到新指令时，仿真核心自动停车。
