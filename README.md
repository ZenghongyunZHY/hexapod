<div align="center">

# Hexapod V1

**基于树莓派 4B · ROS 2 Jazzy · C++17 的 18 自由度六足机器人全链路运动控制系统**

<p>
  <a href="hexapod_ws/src/hexapod_core/"><img src="https://img.shields.io/badge/C%2B%2B-17-183449?style=flat-square&logo=cplusplus&logoColor=white" alt="C++17" /></a>
  <a href="hexapod_ws/src/hexapod_bringup/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-006d6b?style=flat-square&logo=ros&logoColor=white" alt="ROS 2 Jazzy" /></a>
  <a href="hexapod_ws/docs/windows-vscode-workflow.md"><img src="https://img.shields.io/badge/Hardware-Raspberry%20Pi%204B-a44b1a?style=flat-square&logo=raspberrypi&logoColor=white" alt="Raspberry Pi 4B" /></a>
  <a href="hexapod_ws/config/robot_hardware.json"><img src="https://img.shields.io/badge/Servos-18%C3%97%20LX--225-315c91?style=flat-square" alt="18x LX-225" /></a>
  <a href="hexapod_ws/docs/core-deployment-validation.md"><img src="https://img.shields.io/badge/%E5%BC%80%E5%8F%91%E6%97%A5%E5%BF%97-Hexapod%20V1-244663?style=flat-square" alt="开发日志" /></a>
</p>

<p>
  <a href="#核心特性">核心特性</a> ·
  <a href="#系统架构">系统架构</a> ·
  <a href="#实现与算法原理">实现与算法原理</a> ·
  <a href="#硬件与几何基准">硬件与几何基准</a> ·
  <a href="#移植配置与启动">移植配置与启动</a> ·
  <a href="#构建与测试">构建与测试</a> ·
  <a href="#项目文档">项目文档</a>
</p>

<img src="docs/v1-schematic.svg" alt="六足机器人俯视原理图，标示机身坐标与交替支撑的两组三脚" width="880" />

</div>

> [!NOTE]
> **项目范围与验收状态**
> - **硬件载体**：Lm2 金属六足机架 + 18 只幻尔 LX-225 总线舵机 + 串口控制板 + 树莓派 4B，V1 在**无 IMU** 条件下运行交替三脚步态。
> - **实机验收**：2026 年 11 月 26 日完成实机调试，前进、后退、横移、原地转向及停止收脚均表现正常；同时支持当前姿态过渡到初始站姿、指定周期数行走及手柄组合平移/偏航控制（完整演进与验收见 [Hexapod V1 开发日志](hexapod_ws/docs/core-deployment-validation.md)）。
> - **仓库边界**：本仓库提供统一的 ROS 2 启动入口、三个核心 C++ 节点与独立算法库。手柄驱动、上位机操作台或网络桥接等外层控制程序由使用者按需对接（项目联调使用的 `hexapod_remote/` 维护于仓库之外）。

---

## 核心特性

| 维度 | 实现亮点 |
| :--- | :--- |
| **零依赖 C++17 核心库** | [`hexapod_core`](hexapod_ws/src/hexapod_core/) 不依赖 ROS 2 或串口，可在 Windows / Linux 独立编译；核心算法已完成 26/26 项离线单测与轨迹预览验证（详见[核心库测试记录](hexapod_ws/docs/core-test-record.md)）。 |
| **解析运动学与分支记忆** | 单腿 3-DOF 解析正逆解完整枚举最多 4 组几何分支，执行 FK 残差回检（$\le 10^{-10}\,\text{m}$）、膝奇异检测与跨帧分支连续性锁定，取整后二次校验限位且绝不静默截断。 |
| **可停性预演安全门控** | [`hexapod_planner`](hexapod_ws/src/hexapod_control/src/planner_node.cpp) 在下发每一周期实时遥控步态前，先预演完整多周期减速至原地收脚路径；不可达时自动按 `100% → 75% → 50% → 25%` 步进退让，全败则沿已校验路径主动收脚。 |
| **双缓冲流水线与零漂移计时** | 规划器与执行器支持「当前批次 + 1 个预排队批次」双缓冲衔接；采用累积时间边界取整消除段长累计误差，周期切换平滑无停顿。 |
| **独占线程串口与站姿闭环** | [`hexapod_serial`](hexapod_ws/src/hexapod_hardware/src/serial_node.cpp) 将 UART I/O 隔离在独立工作线程（`flock` 独占锁 + 非阻塞 `poll`），实现传输与舵机动作重叠；站姿过渡强制校验供电电压并回读 18 轴，逐腿 FK 验收足端误差（XY、Z 均 $\le 10\,\text{mm}$）后才解锁运动权限。 |
| **原生 C++ 进程监督器** | [`hexapod_launch`](hexapod_ws/src/hexapod_bringup/src/hexapod_launch.cpp) 基于 `posix_spawn` 独立进程组与 `sigwaitinfo` 实现参数预检、保留键拦截，任一节点退出即触发全组 `SIGINT → SIGTERM → SIGKILL` 分级回收。 |

---

## 系统架构

`ros2 launch hexapod_bringup v1.launch.xml` 启动 C++ 进程监督器 `hexapod_launch`，统一校验配置文件与参数后拉起三个独立 C++ 节点：**命令接收 (`hexapod_command`)** → **步态规划 (`hexapod_planner`)** → **串口执行 (`hexapod_serial`)**。

```mermaid
flowchart LR
    subgraph EXT["外层控制层（仓库外按需扩展）"]
        JOY["手柄节点 / 操作台\n(sensor_msgs/Joy)"]
        APP["上层控制程序 / 桥接器\n(MotionCommand + Trigger)"]
    end

    subgraph BRINGUP["hexapod_bringup (hexapod_launch 进程监督器)"]
        CMD["hexapod_command\n命令仲裁 · 死区映射 · 回中互锁"]
        PLN["hexapod_planner\n三脚步态规划 · 可停性预演 · 双缓冲"]
        SER["hexapod_serial\n独占 UART 线程 · 帧级调度 · 站姿回读"]
        CORE[("hexapod_core\n纯 C++17 运动学与步态库")]
    end

    subgraph HW["物理硬件层"]
        BOARD["幻尔总线舵机控制板\nUART 9600 8N1"]
        SERVOS["18× LX-225 总线舵机\n(6 腿 × 3 自由度)"]
    end

    JOY -- "joy" --> CMD
    APP -- "command_request" --> CMD
    APP -- "/transition_to_standing" --> SER

    CMD -- "motion_command" --> PLN
    PLN -- "servo_plan / plan_stop" --> SER
    SER -- "execution_status" --> PLN
    SER -- "standing_reference (transient_local)" --> CMD
    SER -- "standing_reference (transient_local)" --> PLN
    PLN -. "planner_status" .-> CMD
    PLN -. "planner_status" .-> APP
    SER -. "joint_states / diagnostics" .-> APP

    CORE -. "链接调用" .- PLN
    CORE -. "FK / 映射校验" .- SER

    SER <== "0x55 0x55 二进制帧\nCMD 0x03 / 0x0F / 0x15" ==> BOARD
    BOARD <==> SERVOS
```

### 软件包结构

| 软件包 | 路径 | 核心职责 |
| :--- | :--- | :--- |
| **`hexapod_core`** | [`hexapod_ws/src/hexapod_core/`](hexapod_ws/src/hexapod_core/) | 机器人硬件模型、关节映射、3-DOF 解析正逆解、候选筛选、圆弧积分、交替三脚步态、五次摆动轨迹与逐点路径/离地约束检查；**无 ROS 依赖，可独立构建**。 |
| **`hexapod_interfaces`** | [`hexapod_ws/src/hexapod_interfaces/`](hexapod_ws/src/hexapod_interfaces/) | 7 个核心 ROS 2 消息定义：`MotionCommand`、`ServoPlan`、`ServoSegment`、`PlanStop`、`StandingReference`、`PlannerStatus`、`ExecutionStatus`。 |
| **`hexapod_control`** | [`hexapod_ws/src/hexapod_control/`](hexapod_ws/src/hexapod_control/) | `hexapod_command`（手柄与指令仲裁、回中互锁）与 `hexapod_planner`（定周期加减速、实时遥控前瞻规划、可停性预演、原地收脚与毫秒量化）。 |
| **`hexapod_hardware`** | [`hexapod_ws/src/hexapod_hardware/`](hexapod_ws/src/hexapod_hardware/) | `servo_controller`（幻尔控制板 UART 协议）、`plan_executor`（双缓冲单调时钟帧调度）、`serial_runtime`（独占工作线程与电压监控）、`hexapod_serial`（ROS 节点与站姿验收服务）。 |
| **`hexapod_bringup`** | [`hexapod_ws/src/hexapod_bringup/`](hexapod_ws/src/hexapod_bringup/) | `v1.launch.xml` 统一入口、`hexapod_launch` 原生 C++ 进程监督器，以及基于虚拟串口（Linux 伪终端）的三节点端到端集成测试。 |

---

## 实现与算法原理

整个规划与执行链路由下至上分为**运动学映射 → 几何步态与路径核验 → 实时规划与可停性门控 → 串口帧级调度**四层，所有原理均直接对应仓库源码实现：

```mermaid
flowchart TD
    A["输入意图\n(vx, vy, wz / 周期数)"] --> B["平面圆弧积分 advance_body_pose\nsinc / cosc 同步积分平移与偏航"]
    B --> C["交替三脚相位 & 支撑中点预测\n提前 T_swing + 0.5·T_stance 预测落足点"]
    C --> D["五次多项式 + 径向外摆足端曲线\n40 mm 抬升 · 25 mm 外摆"]
    D --> E["3-DOF 解析逆解 + 4 分支枚举\nFK 残差回检 ≤ 1e-10 m · 膝奇异过滤"]
    E --> F["分支记忆 & 映射量化校验\nkeep_reference_branch · 取整后复核限位 · ≤ 2.0 rad/s"]
    F --> G["段内线性插值逐点路径核验\n4 区间 5 采样点 · 关节限位 + 离地容差 ±2 mm"]
    G --> H["可停性安全预演 can_stop_from\n验证末态可完整减速并原地收脚"]
    H --> I["累积毫秒边界量化 -> ServoPlan\n双缓冲下发至 hexapod_serial 流水线执行"]
```

### 1. 解析运动学、关节映射与分支连续性（`hexapod_core`）

- **统一腿根局部坐标系**：机身原点位于底层板几何中心（板厚中面），`+X` 朝前、`+Y` 朝左、`+Z` 朝上。六条腿各自通过固定刚体变换 `body_to_first_axis` 映射至腿根局部系；在参考零位（全部舵机位置 `500`）下，三段连杆沿腿根局部 `-Y` 水平伸直，三个关节数学正轴依次为偏航 `+Z`、大腿俯仰 `-X`、膝关节相对俯仰 `-X`。
- **完整解析逆解与 FK 残差回检**（[`leg_kinematics.cpp`](hexapod_ws/src/hexapod_core/src/leg_kinematics.cpp)）：
  - 在腿根局部系中，给定目标足端 $(x, y, z)$，令水平径向 $\rho = \sqrt{x^2 + y^2}$。算法分别遍历径向符号 `radial_sign ∈ {+1, -1}`（覆盖连杆反折越过腿根的情形）与膝弯符号 `knee_sign ∈ {+1, -1}`，利用归一化余弦定理枚举全部最多 4 组离散解析解。
  - 每个候选解均立即带入正运动学回算验证，要求三维残差不超过 $10^{-10}\,\text{m}$，并标记 $|\sin q_3| \le 10^{-6}$ 的膝奇异近邻解。
- **严格双向映射与分支锁定**（[`joint_mapper.cpp`](hexapod_ws/src/hexapod_core/src/joint_mapper.cpp)、[`leg_candidate_selector.cpp`](hexapod_ws/src/hexapod_core/src/leg_candidate_selector.cpp)）：
  - 遵循 $\theta_{\text{joint}} = \theta_{\text{ref}} + s_i \cdot (p_i - 500) \cdot \Delta\theta$（$\Delta\theta = 0.24^\circ/\text{unit}$），其中偏航轴符号全为 `+1`，右侧俯仰轴为 `+1`，左侧俯仰轴为 `-1`。
  - 目标关节角四舍五入为整数舵机位置后，**再次反向解码检验是否越过安装限位**，杜绝量化越界，且绝不做静默截断。
  - 选解器默认启用 `knee_singularity_policy::reject` 与 `branch_continuity_policy::keep_reference_branch`，结合相邻帧名义平均角速度检查（默认上限 `2.0 rad/s`），取关节角差平方和最小的合法候选。

### 2. 交替三脚步态、圆弧积分与路径核验（`hexapod_core`）

- **三脚分组与阶段划分**：
  - **A 组**：右前（1–3）、左中（13–15）、右后（7–9）；**B 组**：左前（10–12）、右中（4–6）、左后（16–18），两组相位严格错开 `0.5` 周期。
  - 默认周期 $T = 4.0\,\text{s}$、支撑占空比 `0.55`：单周期包含两段双支撑（各 `0.2 s`，1 段）与两段单组摆动（各 `1.8 s`，9 段），合计 **20 段 × 200 ms**。
- **无奇异点平面圆弧积分与落点预测**（[`body_motion.cpp`](hexapod_ws/src/hexapod_core/src/body_motion.cpp)、[`swing_landing.cpp`](hexapod_ws/src/hexapod_core/src/swing_landing.cpp)）：
  - 恒定机身速度 $(v_x, v_y, \omega_z)$ 积分时采用 $\text{sinc}(\Delta\psi) = \frac{\sin\Delta\psi}{\Delta\psi}$ 与 $\text{cosc}(\Delta\psi) = \frac{1-\cos\Delta\psi}{\Delta\psi}$（在 $|\Delta\psi| < 10^{-4}$ 切换四阶泰勒展开），消除直线与小转向角处的数值奇异。
  - 摆动腿起脚瞬间，向前预测 $T_{\text{swing}} + 0.5\,T_{\text{stance}}$ 时刻的机身位姿，将该腿的名义站姿水平参考映射至规划系作为落足点，使足端在下一支撑期中点自然回到理想站位附近。
- **五次多项式外摆足端轨迹**（[`foot_trajectory.cpp`](hexapod_ws/src/hexapod_core/src/foot_trajectory.cpp)、[`tripod_foot_cycle.cpp`](hexapod_ws/src/hexapod_core/src/tripod_foot_cycle.cpp)）：
  - 摆动进度 $s \in [0, 1]$ 下的足端位置为：
    $$p(s) = (1 - u(s))\,p_{\text{start}} + u(s)\,p_{\text{end}} + H\,b(s)\,\hat{n}$$
    $$u(s) = 10s^3 - 15s^4 + 6s^5, \qquad b(s) = 64s^3(1 - s)^3$$
  - 其中 $u(s)$ 保证起落瞬间的零速度与零加速度平滑过渡，拱形项 $b(s)$ 在 $s = 0.5$ 达到峰值 `1.0`；默认合成 **`40 mm` 竖直抬升** 与 **`25 mm` 沿腿根径向水平外摆**，既提高摆动净空，又避免纯竖直抬腿把膝关节推过限位。
- **段内线性关节路径检查**（[`leg_path_checker.cpp`](hexapod_ws/src/hexapod_core/src/leg_path_checker.cpp)、[`foot_clearance_policy.cpp`](hexapod_ws/src/hexapod_core/src/foot_clearance_policy.cpp)）：
  - 由于舵机控制板在段内按关节空间同步运动，规划器对每个运动段做线性关节插值采样（默认 `4` 区间 `5` 点），逐点用正运动学复核安装限位及离地高度：支撑期限制在 $[-2\,\text{mm},\,+2\,\text{mm}]$ 贴地带宽内，摆动中间点要求不低于「理想离地高度 − 2 mm」。

### 3. 命令仲裁、实时前瞻规划与可停性安全门控（`hexapod_control`）

- **单源仲裁与强制回中**（[`command_input.cpp`](hexapod_ws/src/hexapod_control/src/command_input.cpp)、[`command_receiver_node.cpp`](hexapod_ws/src/hexapod_control/src/command_receiver_node.cpp)）：
  - `hexapod_command` 汇聚 `joy` 与 `command_request`，严格校验机器人系统时钟新鲜度（默认 `input_timeout_ms = 500 ms`）并分配基于单调时钟的递增 `sequence`。
  - `teleop_gate` 保证同一时刻只有一个有效遥控源；系统启动、输入超时、收到 `STOP`、站姿失效或定周期行走结束后，摇杆必须先回到死区中心（`needs_center_`）才允许发起新一轮遥控，防止误触窜动。
- **组合方向共享速度预算**（[`planner_node.cpp`](hexapod_ws/src/hexapod_control/src/planner_node.cpp)）：
  - `TELEOP` 输入为归一化杆量 $(x, y, \omega)$，平移模长 $\le 1$、偏航 $\in [-1, 1]$。规划器取幅值 $a = \min(1, \max(\sqrt{x^2+y^2}, |\omega|))$，按 $|x| : |y| : |\omega|$ 分配三轴速度预算，既保持同一方向半杆/满杆的线性手感，又避免斜行叠加大转向超出腿部行程。
- **可停性安全预演（`can_stop_from`）与步进退让**：
  - 实时遥控采用「每周期一批」的短计划流水线。规划器在发布任意候选周期前，必须调用 `can_stop_from()` 从候选末态起按 `linear_step_m_s`（`0.00542 m/s`）和 `yaw_step_rad_s`（`0.03 rad/s`）完整模拟多周期减速，直至**原地收脚**（`4.8 s` 周期、`2/3` 占空比、`8 mm` 抬升、16 段）且全部通过路径与限位校验。
  - 若当前目标步进不满足可停性或运动学约束，规划器依次尝试该步进的 **`75% → 50% → 25%`**；全部失败时立即锁定停止，沿上一已验证周期末态安全减速并收脚。
  - 定周期行走（`WALK_CYCLES`）在起止两端对称应用阶梯限速（第 1 / 第 2 / 后续阶段分别为方向上限的 `56.94% / 85.42% / 100%`），并记录每个完整周期末的 `cycle_checkpoint`，支持中途安全中断并从最近周期边界无缝减速收脚。
- **零累计误差毫秒量化**（[`servo_plan_builder.cpp`](hexapod_ws/src/hexapod_control/src/servo_plan_builder.cpp)）：
  - 相邻分段共享对累积时刻 `end_time_s` 四舍五入后的整数毫秒边界，段时长由相邻边界作差得出，避免逐段取整造成的长期时间漂移。

### 4. 独占线程串口调度与站姿闭环验收（`hexapod_hardware`）

- **幻尔总线舵机控制板协议**（[`servo_controller.cpp`](hexapod_ws/src/hexapod_hardware/src/servo_controller.cpp)）：
  - 基于 Linux POSIX `termios` 原始模式（`9600 8N1`）、`O_NONBLOCK` + `poll` 超时控制与 `flock` 独占文件锁，使用 `0x55 0x55` 帧头协议：
    - `CMD 0x03`：18 轴同步移动指令，单帧固定 `7 + 3 × 18 = 61` 字节，线缆传输耗时约 **`63.54 ms`**；
    - `CMD 0x0F`：控制板供电电压查询（空闲期每 `2 s` 巡检一次）；
    - `CMD 0x15`：多舵机位置回读，若出现偶发丢轴，在原 `400 ms` 预算内自动针对缺失 ID 发起最多 3 次定向补查。
- **站姿验收与代次隔离**（[`serial_runtime.cpp`](hexapod_ws/src/hexapod_hardware/src/serial_runtime.cpp)、[`serial_node.cpp`](hexapod_ws/src/hexapod_hardware/src/serial_node.cpp)）：
  - 调用 `/transition_to_standing` 后立即撤销旧 `StandingReference`、清空本地队列并等待板上在途动作结束 → 核验供电电压在 `6.0–8.4 V` 范围内 → 下发 `2000 ms` 站姿过渡指令 → 到期后回读全部 18 轴位置并执行逐腿正运动学比对，要求**六条腿的水平（XY）与高度（Z）偏差各自不超过 `10.0 mm`**，全部通过才发布带新单调时间戳的 `StandingReference(ready=true)`。
  - 后续每个 `ServoPlan` 均携带 `standing_stamp`，执行端只接受同一站姿代次且起止时间与位置严格连续的计划。
- **帧级单调时钟流水排程**（[`plan_executor.cpp`](hexapod_ws/src/hexapod_hardware/src/plan_executor.cpp)）：
  - 空闲启动时首帧提前 `send_advance_ms = 90 ms` 发送（覆盖 ~64 ms 线缆传输与写入预算）；后续帧按「前一帧完整写入内核的单调时刻 + 该段动作时长」排程，使下一帧串口传输与当前舵机运动重叠进行。
  - 任一帧调度迟醒超过 `frame_lateness_ms = 25 ms` 或串口写入超过 `write_timeout_ms = 25 ms`，执行器立即上报 `FAILED` 并撤销站姿代次。

---

## 硬件与几何基准

> [!IMPORTANT]
> 几何尺寸（连杆长度、根部坐标、安装角）均来源于 Lm2 商家 STEP 装配体推导的 **V1 理想 CAD 模型**，不标记为游标卡尺实测值；舵机电气与协议参数来源于 **LX-225 规格书**；软件限幅与 500 水平展开零位已在实机核对确认。详细基准见 [物理基准文档](hexapod_ws/docs/physical-baseline.md) 与 [`robot_hardware.json`](hexapod_ws/config/robot_hardware.json)。

<div align="center">
  <img src="docs/v1-servo-numbering.svg" alt="V1 舵机编号与 500 水平展开零位" width="820" />
  <br />
  <img src="docs/v1-leg-geometry.svg" alt="V1 单腿三段几何与屈膝站姿" width="820" />
</div>

### 硬件规格与默认运动参数

| 类别 | 参数项 | 数值 / 说明 | 来源 |
| :--- | :--- | :--- | :--- |
| **执行器** | 舵机型号与数量 | 18 × 幻尔 LX-225 总线舵机（`0～1000` 对应 `0°～240°`，`0.24°/unit`） | 规格书 |
| **供电与串口** | 供电范围 / 通信参数 | `6.0–8.4 V`（`supply_voltage_v`）；UART `9600 8N1`，无流控 | 规格书 / 实机 |
| **机架与腿长** | 底层板 / 三段腿长 | 底板 `201.33 × 136 × 2 mm`；`L2 = 42.00 mm`，第二段 `2×L1+d = 74.20 mm`，金属足端 `L3 = 112.53 mm`（无胶垫） | CAD 理想模型 |
| **软件限位** | 展开零位 / 安装限位 | 位置 `500` 对应全关节 `0°` 水平展开；常规轴 `±86.4°`（`140～860`），6 膝关节负向下限 `-96.0°`（固件已开放 `0～1000`） | 实机确认 / 规划 |
| **默认步态** | 周期 / 占空比 / 分段 | `4.0 s` 周期，`0.55` 支撑占空比，每周期 `20` 段 × `200 ms`（每半周期 1 双支撑 + 9 摆动） | 默认配置 |
| **足端曲线** | 抬升 / 外摆 / 收脚抬升 | 行走抬升 `40 mm`、径向外摆 `25 mm`；原地收脚 `4.8 s` 周期、`2/3` 占空比、`8 mm` 抬升 | 默认配置 |
| **遥控满杆速度** | 前进 / 后退 / 横移 / 偏航 | 纯前进 `0.035 m/s`（峰值周期名义位移 `140 mm`）、纯后退 `0.035 m/s`、纯横移 `0.020 m/s`、纯偏航 `0.20 rad/s` | 默认配置 |

<details>
<summary><b>展开查看：6 腿舵机 ID、方向符号与 CAD 根部安装变换</b></summary>

| 腿位 (`leg_id`) | 步态组 | 舵机 ID（偏航 / 大腿 / 膝） | 方向符号（偏航 / 大腿 / 膝） | 根部坐标 `(x, y, z)` mm | 安装偏航角 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `right_front`（右前） | **A** | `1, 2, 3` | `+1, +1, +1` | `(102.17, -63.00, 21.00)` | `+45°` |
| `right_middle`（右中） | **B** | `4, 5, 6` | `+1, +1, +1` | `(-0.04, -79.00, 21.00)` | `0°` |
| `right_rear`（右后） | **A** | `7, 8, 9` | `+1, +1, +1` | `(-102.23, -62.94, 21.00)` | `-45°` |
| `left_front`（左前） | **B** | `10, 11, 12` | `+1, -1, -1` | `(102.23, 62.94, 21.00)` | `+135°` |
| `left_middle`（左中） | **A** | `13, 14, 15` | `+1, -1, -1` | `(0.04, 79.00, 21.00)` | `180°` |
| `left_rear`（左后） | **B** | `16, 17, 18` | `+1, -1, -1` | `(-102.17, 63.00, 21.00)` | `-135°` |

> 示例名义站姿（[`standing_positions.example.json`](hexapod_ws/config/standing_positions.example.json)）：右侧三腿 `[500, 540, 210]`，左侧三腿 `[500, 460, 790]`。

</details>

---

## 移植配置与启动

### 1. 启动参数说明

| 启动参数 | 必填 | 说明 |
| :--- | :---: | :--- |
| `hardware_config` | 是 | 硬件配置 JSON 路径。移植时以 [`hexapod_ws/config/robot_hardware.json`](hexapod_ws/config/robot_hardware.json) 为模板，逐项核对 18 舵机 ID、方向符号、参考角、机械限位、腿根变换、三段腿长与供电电压范围（长度用毫米、角度用度）。 |
| `standing_positions_file` | 是 | 包含 18 个整数（`0～1000`，按物理舵机 ID 1～18 排列）的名义站姿 JSON 文件，参考 [`standing_positions.example.json`](hexapod_ws/config/standing_positions.example.json)。六足端须在 `standing_tolerance_m`（默认 `1 mm`）内共面。 |
| `serial_port` | 是 | Linux 控制板串口设备路径（如 `/dev/ttyS0` 或 `/dev/ttyUSB0`），运行用户须具备读写权限。更换非幻尔协议控制板需适配 [`hexapod_hardware`](hexapod_ws/src/hexapod_hardware/)。 |
| `namespace` | 否 | 绝对 ROS 命名空间（须以 `/` 开头），默认 `/`。 |
| `params_file` | 否 | 可选 ROS 参数 YAML，默认 `-`（使用节点内置默认值）。可覆写步态周期、限速、手柄轴映射/死区/停止键等参数；**必须省略** `hardware_config`、`standing_positions`、`serial_port`、`mode` 四个由启动器统一托管的保留键。 |

### 2. 启动运行链路

在 Linux ROS 2 Jazzy 环境完成构建和安装后，进入 `hexapod_ws/` 启动（请将站姿文件与串口路径替换为实际配置）：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch hexapod_bringup v1.launch.xml \
  hardware_config:="$PWD/config/robot_hardware.json" \
  standing_positions_file:="$PWD/config/standing_positions.example.json" \
  serial_port:=/dev/ttyS0
```

### 3. 外层程序对接顺序

1. **建立站姿就绪**：调用服务 `transition_to_standing`（`std_srvs/srv/Trigger`），等待 `standing_reference` 发布 `ready: true`（确保操作空间无碰撞）。
2. **发送运动控制**：
   - **实时遥控**：向 `joy` 发布带机器人系统时间戳的 `sensor_msgs/msg/Joy`，或向 `command_request` 发布 `MotionCommand.TELEOP`（归一化杆量）。
   - **指定周期行走**：向 `command_request` 发布 `MotionCommand.WALK_CYCLES`（物理速度 `m/s`、`rad/s` 与正整数 `cycle_count`）。
3. **观测运行状态**：订阅 `planner_status` 与 `execution_status` 跟踪计划接纳、周期完成与故障；订阅 `diagnostics` 与 `joint_states` 查看电压与位置回读诊断。
4. **优雅停止与退出**：日常结束行走发送 `MotionCommand.STOP`（或按下配置的手柄 `stop_button`），等待规划器减速并完成原地收脚回到 `standing` 状态；`Ctrl+C` 退出整个进程组。

<details>
<summary><b>展开查看：ROS 2 话题、服务与关键节点参数速查</b></summary>

#### 话题与服务接口（相对名，随 `namespace` 隔离）

| 接口名 | 类型 | 方向（核心链路视角） | QoS / 关键说明 |
| :--- | :--- | :--- | :--- |
| `transition_to_standing` | `std_srvs/srv/Trigger` | 服务（`hexapod_serial` 提供） | 校验电压 → 2000 ms 过渡至站姿 → 18 轴回读 FK 验收（XY/Z ≤ 10 mm） |
| `standing_reference` | `hexapod_interfaces/msg/StandingReference` | 发布（`hexapod_serial`） | `Reliable + TransientLocal (depth=1)`，携带单调代次戳 `stamp` 与 `ready` |
| `joy` | `sensor_msgs/msg/Joy` | 订阅（`hexapod_command`） | `SensorDataQoS`，需机器人系统时钟时间戳 |
| `command_request` | `hexapod_interfaces/msg/MotionCommand` | 订阅（`hexapod_command`） | `Reliable (depth=64)`，支持 `TELEOP (1)`、`WALK_CYCLES (2)`、`STOP (3)` |
| `motion_command` | `hexapod_interfaces/msg/MotionCommand` | 内部（`command → planner`） | 经时间戳、回中门控与单调 `sequence` 编号后的权威命令流 |
| `servo_plan` / `plan_stop` | `ServoPlan` / `PlanStop` | 内部（`planner → serial`） | `Reliable (depth=256)`，携带 `plan_id`、`standing_stamp` 与分段 18 轴目标 |
| `execution_status` | `hexapod_interfaces/msg/ExecutionStatus` | 内部（`serial → planner`） | 状态：`ACCEPTED`、`COMPLETED`、`REJECTED`、`FAILED`、`INTERRUPTED` |
| `planner_status` | `hexapod_interfaces/msg/PlannerStatus` | 发布（`hexapod_planner`） | 状态：`waiting_for_reference`、`standing`、`planned`、`accepted`、`cycle_complete`、`stopping`、`interrupted`、`rejected`、`fault` |
| `joint_states` / `diagnostics` | `JointState` / `DiagnosticArray` | 发布（`hexapod_serial`） | 站姿回读关节角、电压巡检（mV）与位置查询耗时（µs） |

#### 常用可调参数（完整列表见 [`hexapod_control/README.md`](hexapod_ws/src/hexapod_control/README.md) 与 [`hexapod_hardware/README.md`](hexapod_ws/src/hexapod_hardware/README.md)）

- **`hexapod_command`**：`axis_indices` (`[1, 0, 2]`)、`axis_minimums` / `axis_centers` / `axis_maximums` / `axis_directions`、`joystick_deadzone` (`0.05`)、`input_timeout_ms` (`500`)、`stop_button` (`-1`)
- **`hexapod_planner`**：`cycle_period_s` (`4.0`)、`stance_ratio` (`0.55`)、`double_support_intervals` (`1`)、`swing_intervals` (`9`)、`lift_height_m` (`0.040`)、`outward_offset_m` (`0.025`)、`recovery_lift_height_m` (`0.008`)、`max_forward_speed_m_s` (`0.035`)、`teleop_reverse_speed_m_s` (`0.035`)、`teleop_lateral_speed_m_s` (`0.020`)、`teleop_yaw_speed_rad_s` (`0.20`)、`linear_step_m_s` (`0.00542`)、`yaw_step_rad_s` (`0.03`)、`max_joint_speed_rad_s` (`2.0`)、`plan_lead_ms` (`350`)、`lookahead_ms` (`1200`)
- **`hexapod_serial`**：`send_advance_ms` (`90`)、`completion_margin_ms` (`5`)、`frame_lateness_ms` (`25`)、`write_timeout_ms` (`25`)

</details>

---

## 构建与测试

所有离线构建与模拟测试均**不会驱动真实舵机**。仓库已内嵌 `nlohmann/json 3.11.3`（[`hexapod_ws/dependencies/json-3.11.3/`](hexapod_ws/dependencies/json-3.11.3/)）。

### 1. Windows / Linux 独立构建 `hexapod_core`

仅需 CMake ≥ 3.16 与 C++17 编译器，无需安装 ROS 2。以下为 Windows MinGW PowerShell 示例（在仓库根目录执行）：

```powershell
cmake -S hexapod_ws/src/hexapod_core -B hexapod_ws/build/core -G 'MinGW Makefiles' `
  "-Dnlohmann_json_DIR=$PWD/hexapod_ws/dependencies/json-3.11.3/cmake"

cmake --build hexapod_ws/build/core --parallel 1
```

> 在低内存树莓派（约 899 MiB RAM、无 swap）上单独构建并安装核心库时，可运行 [`hexapod_ws/scripts/build_core.sh`](hexapod_ws/scripts/build_core.sh)（脚本内已显式限制 `MAKEFLAGS=-j1` 与内存上限）。

### 2. Linux ROS 2 Jazzy 完整工作区构建与虚拟串口测试

在具备足够构建内存的 Linux Jazzy 环境中，进入 `hexapod_ws/` 执行：

```bash
source /opt/ros/jazzy/setup.bash

colcon build --packages-up-to hexapod_bringup --executor sequential \
  --cmake-args "-Dnlohmann_json_DIR=$PWD/dependencies/json-3.11.3/cmake"

source install/setup.bash

# 运行全部在线测试（含控制、串口协议与三节点虚拟串口集成测试）
colcon test --packages-select hexapod_control hexapod_hardware hexapod_bringup --executor sequential
colcon test-result --verbose
```

### 3. 测试覆盖一览

| 测试层级 | 所属包 | 覆盖内容 |
| :--- | :--- | :--- |
| **控制与规划测试 (5 项)** | `hexapod_control` | 毫秒边界量化、手柄门控与回中互锁、`command_receiver_smoke`、`planner_node_smoke`、`planner_gait_smoke`（前进/后退/横移/转向/组合遥控与中途停止）。 |
| **协议与串口模拟测试 (3 项)** | `hexapod_hardware` | 幻尔二进制帧编解码、双缓冲帧排程超时/中断逻辑，以及 Linux 虚拟串口测试 `serial_pty`（模拟乱码拆包、缺轴重查、断连、写阻塞与调度迟醒）。 |
| **三节点端到端模拟测试** | `hexapod_bringup` | `hardware_v1_pty` 通过正式 `ros2 launch` 拉起全部 3 个 C++ 节点对接虚拟串口控制板，验证站姿验收拦截/重测、异常退出联锁回收与行走/收脚时序。 |
| **核心算法离线归档 (26 项)** | `hexapod_core` | 开发期的 24 项 C++ 单测与 2 项 CSV 预览校验已通过（26/26）并归档至历史提交，详细测试输入、断言与复现方式见 [核心库测试记录](hexapod_ws/docs/core-test-record.md)。 |

> **低内存树莓派双端工作流**：本项目日常采用 Windows VS Code（[`hexapod.code-workspace`](hexapod.code-workspace)）编辑 + WSL ARM64 交叉编译 + 树莓派单任务生成 Jazzy 接口并链接安装，详见[双端开发与构建工作流](hexapod_ws/docs/windows-vscode-workflow.md)。

---

## 项目文档

| 文档 | 内容说明 |
| :--- | :--- |
| [Hexapod V1 开发日志](hexapod_ws/docs/core-deployment-validation.md) | 2026 年 10–11 月从运动学建模、逆解选解、三脚步态、ROS 2 接入、串口排程到实机验收与 C++ 启动器的完整演进记录 |
| [核心库测试记录](hexapod_ws/docs/core-test-record.md) | `hexapod_core` 26 项离线单测与历史 CSV 预览的测试方法、输入输出、结论（26/26 通过）及归档源码复现说明 |
| [V1 架构设计](hexapod_ws/docs/v1-architecture.md) | 步态规划设计、消息接口契约，以及后续 IMU 姿态闭环与误差补偿的预留扩展约定 |
| [物理基准文档](hexapod_ws/docs/physical-baseline.md) | 18 轴编号、零位定义、方向推导、机械限位与 CAD 几何参数来源 |
| [核心库说明](hexapod_ws/src/hexapod_core/README.md) | `hexapod_core` 模块划分、文件职责与各阶段演进说明 |
| [控制与规划节点说明](hexapod_ws/src/hexapod_control/README.md) | `hexapod_command` 与 `hexapod_planner` 参数、话题、速度曲线与停止行为 |
| [串口执行节点说明](hexapod_ws/src/hexapod_hardware/README.md) | `hexapod_serial` 运行模式、站姿验收容差、线缆时序预算与诊断输出 |
| [双端开发工作流](hexapod_ws/docs/windows-vscode-workflow.md) | Windows VS Code 编辑、WSL ARM64 交叉编译与树莓派单任务部署流程 |
| [仓库文件范围说明](docs/github-repository.md) | 公开提交范围、本机保留文件（`hexapod_remote/`、核心测试源码、原始 CAD/照片等）及历史 Demo 归档说明 |

---

## 许可证说明

本项目主体代码目前尚未选定开源许可证（`package.xml` 中标记为 `UNLICENSED`）。仓库内嵌的第三方依赖 `nlohmann/json 3.11.3` 遵循其原始 [MIT License](hexapod_ws/dependencies/json-3.11.3/LICENSE.MIT)。
