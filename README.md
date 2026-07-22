# fixed-wing-uav
# Fixed-Wing UAV ROS2 Simulation (C++)

## 简介

本项目基于 [abdulkadrtr/fixed-wing-uav-ros2-simulation](https://github.com/abdulkadrtr/fixed-wing-uav-ros2-simulation) 改写，仅用于个人学习练习。

## 主要改动

| 项目 | 原仓库 | 本仓库 |
|------|--------|--------|
| 编程语言 | Python | C++ |
| 键盘控制 | `pynput` 模块 | `sys.stdin` 终端输入 |

## 改动说明

### C++ 改写
- 将原项目的 Python 节点改写为 C++ 实现
- 使用 `ament_cmake` 构建系统

### 键盘控制替换
- 原仓库使用 `pynput` 进行键盘监听
- 本仓库改用 `sys.stdin` + `termios` 实现终端键盘输入，避免 `pynput` 在部分终端环境下的兼容性问题

## 使用说明

Download unity app in https://drive.google.com/drive/folders/1Vs01aubhgjO15QiIdTZjCxT2dU8q7iDB

```bash
# 编译
cd ~/your_ws
colcon build --packages-select uav_controller uav_keyboard_control

# 运行仿真
ros2 launch uav_controller robot_state_publisher.launch.py

# 键盘控制
ros2 run uav_keyboard_control uav_keyboard_control