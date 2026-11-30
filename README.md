# Hexapod V1

基于树莓派 4B、ROS 2 Jazzy 和 C++17 的六足机器人。Lm2 金属机架搭载 18 只幻尔 LX-225 总线舵机，树莓派通过串口控制板执行六腿运动学规划生成的目标。V1 在无 IMU 的条件下运行交替三脚步态。

> **仓库范围**  本项目提供统一的 ROS 2 启动入口和三个 C++ 节点，完成站姿验收、运动指令接收、步态规划与 18 轴串口执行。外层控制程序由使用者按需开发，例如手柄驱动、图形操作台或网络桥接器。项目开发时使用的 `hexapod_remote/` 是在仓库之外维护的本地联调工具。 [控制节点接口](hexapod_ws/src/hexapod_control/README.md#命令接收节点)

![六足机器人俯视原理图，标示机身坐标与交替支撑的两组三脚](docs/v1-schematic.svg)

## V1 实机验收

2026 年 11 月 26 日，我在实机上完成前进、后退、横移、原地转向及停止收脚的调试，确认这些动作均正常。V1 也支持从当前姿态过渡到初始站姿、按指定周期数行走，以及用手柄输入组合平移和偏航。站姿验收会回读 18 轴位置，行走中由规划器检查关节限位和足端路径，并在完整周期边界安排减速与收脚。离线回归使用正式节点与虚拟串口。详见[开发和验收记录](hexapod_ws/docs/core-deployment-validation.md)。

### 默认运动参数

| 参数 | 默认值 |
| --- | ---: |
| 行走周期 | 4.0 s，20 段 × 200 ms |
| 支撑占空比 | 0.55 |
| 摆动脚抬升 / 外摆 | 40 mm / 25 mm |
| 手柄纯前进 / 纯后退 | 0.035 m/s，每个峰值周期名义位移 140 mm |
| 手柄纯横移 | 0.020 m/s |
| 手柄纯偏航 | 0.20 rad/s |

手柄输入是归一化杆量，组合方向共享速度额度。指定周期路线直接使用物理速度和完整周期数。表中数值为配置与名义规划值，实机验收记录的是动作表现。

## 软件结构

`ros2 launch` 读取 `v1.launch.xml`，由 `hexapod_bringup` 的 C++ 启动器校验参数并启动三个独立进程。任一节点退出时，启动器会关闭并回收其余进程。三个节点的通信链路依次为 `hexapod_command`、`hexapod_planner` 和 `hexapod_serial`。规划器把运动指令转换为 18 轴分段目标，串口节点回报站姿就绪和执行状态。 [启动声明](hexapod_ws/src/hexapod_bringup/launch/v1.launch.xml) · [C++ 启动器](hexapod_ws/src/hexapod_bringup/src/hexapod_launch.cpp)

| 软件包 | 职责 |
| --- | --- |
| [`hexapod_core`](hexapod_ws/src/hexapod_core/) | 机器人几何、正逆运动学、交替三脚步态、关节与足端路径约束。可独立构建。 |
| [`hexapod_control`](hexapod_ws/src/hexapod_control/) | 命令接收、手柄速度映射、周期规划、停止和收脚。 |
| [`hexapod_hardware`](hexapod_ws/src/hexapod_hardware/) | 控制板协议、串口调度、站姿回读和执行回报。 |
| [`hexapod_interfaces`](hexapod_ws/src/hexapod_interfaces/) | ROS 2 命令、计划和状态消息。 |
| [`hexapod_bringup`](hexapod_ws/src/hexapod_bringup/) | ROS launch 入口、C++ 进程管理和三节点虚拟串口集成测试。 |

## 移植配置与启动

| 启动参数 | 移植时填写 |
| --- | --- |
| `hardware_config` | 机器人硬件 JSON 的路径。以仓库配置为模板，核对 18 个舵机 ID、关节方向与零位、机械限位、腿根安装变换、腿长及供电电压范围。几何长度用毫米，角度用度。 [硬件配置模板](hexapod_ws/config/robot_hardware.json) |
| `standing_positions_file` | 名义站姿 JSON 的路径，包含按物理舵机 ID 1～18 排列的 18 个整数位置。示例是本项目机器的站姿，移植时填入自己的站姿。 [站姿示例](hexapod_ws/config/standing_positions.example.json) |
| `serial_port` | Linux 上实际连接的控制板串口，运行用户需要有读写权限。现有后端使用幻尔总线舵机控制板协议和 9600、8N1。更换采用不同协议的控制板时，需要适配串口后端。 [串口节点说明](hexapod_ws/src/hexapod_hardware/README.md) |
| `namespace`、`params_file` | 可选的绝对 ROS 命名空间和参数 YAML，默认使用 `/` 和节点自带参数。可在 YAML 中配置规划参数，以及手柄的轴编号、量程、方向、死区和停止键。`hardware_config`、`standing_positions`、`serial_port` 和 `mode` 由启动器统一设置，YAML 须省略这些键。 [命令与规划参数](hexapod_ws/src/hexapod_control/README.md) |

在 Linux 上完成构建和安装后，从 `hexapod_ws/` 启动。以下命令中的站姿文件和串口路径应替换为实际配置。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hexapod_bringup v1.launch.xml \
  hardware_config:="$PWD/config/robot_hardware.json" \
  standing_positions_file:="$PWD/config/standing_positions.example.json" \
  serial_port:=/dev/ttyS0
```

外层程序先调用 `transition_to_standing`，等 `standing_reference` 报告就绪，再向 `command_request` 发布 `MotionCommand`，或向 `joy` 发布手柄样本。外层也可订阅 `planner_status` 与 `execution_status` 跟踪执行。日常结束行走时发送 `MotionCommand.STOP` 并等待回站姿，`Ctrl+C` 用于退出整个进程组。使用命名空间时，上述接口位于对应命名空间内。ROS 侧须使用一致的发现环境和 `ROS_DOMAIN_ID`。 [消息与话题](hexapod_ws/src/hexapod_control/README.md#话题约定) · [站姿服务](hexapod_ws/src/hexapod_hardware/README.md)

## 构建与测试

在 Windows 上可以用 CMake、支持 C++17 的工具链和 Python 3 独立验证核心库。下面是 MinGW 的 PowerShell 示例，从仓库根目录运行。

```powershell
cmake -S hexapod_ws/src/hexapod_core -B hexapod_ws/build/core -G 'MinGW Makefiles' -DBUILD_TESTING=ON "-Dnlohmann_json_DIR=$PWD/hexapod_ws/dependencies/json-3.11.3/cmake"
cmake --build hexapod_ws/build/core --parallel 1
ctest --test-dir hexapod_ws/build/core --output-on-failure
```

在具备足够构建内存的 Linux Jazzy 环境中，可从 `hexapod_ws/` 构建启动包及其工作区依赖。虚拟串口测试沿用安装后的 `ros2 launch` 入口。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to hexapod_bringup --executor sequential \
  --cmake-args "-Dnlohmann_json_DIR=$PWD/dependencies/json-3.11.3/cmake"
source install/setup.bash
colcon test --packages-select hexapod_bringup --executor sequential
colcon test-result --verbose
```

本项目的低内存树莓派采用 WSL 交叉编译 ARM64，再在 Pi 上生成 Jazzy 接口、单任务链接并安装。Windows 本地编辑入口为 `hexapod.code-workspace`。 [双端工作流](hexapod_ws/docs/windows-vscode-workflow.md)

## 项目文档

- [V1 架构](hexapod_ws/docs/v1-architecture.md)记录步态设计、消息接口及后续 IMU 和误差调节的扩展约定。
- [物理基准](hexapod_ws/docs/physical-baseline.md)与[硬件配置](hexapod_ws/config/robot_hardware.json)记录舵机映射、零位、限位和 CAD 几何参数。 [舵机编号示意图](docs/v1-servo-numbering.svg) · [单腿几何与站姿示意图](docs/v1-leg-geometry.svg)
- [仓库文件说明](docs/github-repository.md)列出源码、资料及本机文件的分发范围。
- [旧固定帧 Demo](ros2_ws/src/hexapod_demo/README.md)保留早期站立与步态实验。
