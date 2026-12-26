# MiniRobot Studio V0.5.1 · 独立仿真与 SDK 版

MiniRobot Studio 是独立运行的本地二维机器人仿真平台。它只负责仿真环境、机器人运动模型、激光雷达、地图编辑、碰撞检测和安全保护，并通过独立 SDK 向外部程序提供设备接口。

**发行包不包含 ROS 2 工作空间、ROS 2 功能包、Bridge、Topic、Service、Action、TF、URDF 或 RViz 配置。** ROS 2 工程由课程学员在平台目录之外自行创建和编写。MiniRobot 不要求安装 ROS 2，也不需要编译。

## 1. 启动仿真平台

环境：Ubuntu/Linux、Python 3、浏览器；仿真核心仅使用 Python 标准库。

```bash
cd mini_robot_sim
chmod +x start.sh
./start.sh
```

浏览器自动打开 `http://127.0.0.1:8765/`。也可以手动访问。平台持续运行期间不要关闭启动终端。

加载自定义地图：

```bash
./start.sh /绝对路径/warehouse_custom.json
```

停止平台按 `Ctrl+C`。启动平台不需要 `colcon build`、`install.sh` 或任何 ROS 2 命令。

## 2. 仿真功能

- 空旷运动场景、障碍物停车场景、仓储巡检场景、室内复杂场景、自定义地图。
- 12 m × 8 m 地图，圆形障碍物、矩形货架/墙体和巡检点。
- 72 束二维激光雷达，最大量程 6 m；仅绘制有效首回波，无回波不绘制。
- 机器人位姿、速度、轨迹、前方测距和碰撞次数实时显示。
- 减速区 1.50 m、停车区 0.65 m；停车区触发旋转锁定，并限制朝受阻方向行驶。
- 地图添加、移动、删除、设置初始位姿和巡检点；JSON 地图保存与加载。

地图编辑前应停止外部控制程序。地图修改后会复位机器人并锁定运动，需要在网页中重新启用。不要同时使用网页手动控制和外部程序控制机器人。

## 3. 独立 SDK

SDK 位于 `sdk/`，不依赖 ROS 2。

### C++ 头文件

```text
sdk/include/robot_control/robot.hpp
```

接口：

| 接口 | 说明 |
|---|---|
| `Robot robot;` | 创建机器人对象，默认连接本机 8765 端口 |
| `set_velocity(v, w)` | 设置线速度（m/s）和角速度（rad/s） |
| `stop()` | 发送零速度指令 |
| `get_pose()` | 获取 `x, y, theta`，单位 m、m、rad |
| `front_distance()` | 获取前方 ±30° 范围内最近测距，单位 m |
| `get_scan()` | 获取 72 束激光雷达距离，单位 m |
| `get_state()`（Python SDK） | 获取完整仿真状态、轨迹、碰撞次数和地图信息，便于自动化验收 |
| `reset(bool)` | 重置为空旷或障碍物场景 |
| `reset_scene(name)` | 重置到 clear / obstacles / warehouse / indoor / custom |

C++ 示例：

```cpp
#include "robot_control/robot.hpp"
#include <iostream>

int main() {
    Robot robot;
    auto pose = robot.get_pose();
    std::cout << pose.x << ", " << pose.y << ", " << pose.theta << '\n';
    robot.set_velocity(0.2, 0.0);
    robot.stop();
}
```

编译示例（需 Linux C++17 编译器）：

```bash
g++ -std=c++17 -pthread \
  -I sdk/include examples/cpp/drive.cpp -o /tmp/minirobot_drive
```

### Python 客户端（可选）

```text
sdk/python/minirobot_sdk.py
```

示例：

```bash
PYTHONPATH=sdk/python python3 examples/python/drive.py
```

Python SDK 额外提供 `get_state()`，便于测试程序读取轨迹与验收状态。SDK 通过本机 HTTP 接口访问仿真核心 `127.0.0.1:8765`。学员只需调用公开函数，不要求学习 HTTP 实现细节。SDK 不是 ROS 2 节点，也不会自动创建 ROS 2 话题或 TF。

## 4. 与学员 ROS 2 工程的关系

学员应在 MiniRobot 目录之外创建自己的 ROS 2 工作空间，例如 `~/robot_lab_ws`。需要使用 C++ SDK 时，将 `sdk/include/robot_control/robot.hpp` 复制到自己功能包的 `include/robot_control/`，或在 CMake 中添加该 SDK include 路径。

后续课程中的 ROS 2 驱动节点、Topic、Service、Action、参数、TF、URDF 和 RViz 配置均由学员自行编写，不由 MiniRobot 预置。仿真平台和学员 ROS 2 工程通过独立 SDK 的本地接口连接。

## 5. 目录结构

```text
mini_robot_sim/
├── simulator.py                 # 仿真核心
├── index.html                   # 可视化界面
├── start.sh                     # 独立启动脚本
├── maps/                         # 预设地图
├── sdk/
│   ├── include/robot_control/robot.hpp
│   └── python/minirobot_sdk.py
├── examples/
│   ├── cpp/                      # 普通 C++ SDK 示例，不是 ROS 节点
│   └── python/                   # 普通 Python SDK 示例
├── tests/                        # 不依赖 ROS 的回归测试
└── docs/                         # 仿真与 SDK 使用说明
```

## 6. 回归测试

在 MiniRobot 根目录执行：

```bash
python3 tests/test_safety_scan.py
python3 tests/test_warehouse.py
python3 tests/test_core.py
```

二维理想雷达、简化运动学和圆形底盘碰撞模型仅用于教学仿真，不代表实体机器人安全控制软件或安全认证结果。
