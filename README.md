# surgical-robot-rcm: Panda RCM Surgical Robot (ROS 2)

A ROS 2 control stack that enforces Remote Center of Motion (RCM) constraints on the Franka Emika Panda arm for laparoscopic surgical robotics research. (Complete project will be pushed soon)

## Overview

This repository provides a velocity-level RCM controller for the Franka Panda under ROS 2 Humble. The controller ensures the instrument shaft passes through a fixed trocar point while allowing free motion of the instrument tip. It builds upon the community-maintained multipanda_ros2 driver (since official franka_ros2 no longer supports the Panda) and implements the closed-form analytical RCM solver inspired by recent open-source surgical robotics platforms.

## Background Introduction

an example:

<img width="512" height="288" alt="pivotik_6Dlissajous" src="https://github.com/user-attachments/assets/182720a9-2d2a-41b5-9446-782c3f5d4f69" />


将 **Franka Emika Panda** 机械臂与达芬奇（da Vinci）PSM 手术器械结合，是医疗机器人科研领域一种经典且高效的开源模块化微创手术（MIS）平台搭建方案。

由于 Panda 本身是串行 7 自由度（7-DOF）协作机械臂，不包含物理固定远程运动中心（RCM）机构，而达芬奇器械（如 EndoWrist）需要绕套管（Trocar）切口进行定点摆动，因此这一集成方案的核心在于**软件定义 RCM（虚拟 RCM）**与**定制机电接口适配器**。

以下是该系统架构的核心组成、技术原理及主流开源参考实现：

## 系统核心架构

| 模块层级 | 核心组件 | 功能与技术要点 |
|---------|---------|---------------|
| **宏操作臂（Macro Arm）** | **Franka Emika Panda** | 提供大范围空间定位与姿态调整；具备 7 轴关节力矩传感器、碰撞检测；通过 Franka Control Interface（FCI）以 1 kHz 频率开放关节位置/力矩与笛卡尔位姿控制接口。 |
| **末端执行器（Micro Tool）** | da Vinci PSM 器械（EndoWrist） | 负责入腹后的精细操作，通常包含器械轴自转（Roll）、俯仰（Pitch）、偏航（Yaw）及钳口开合（Gripper）共 4 个自由度。 |
| **机电转接适配器** | 定制驱动转接盒（Adaptor） | 安装在 Panda 末端法兰上，内置 4 个微型电机（如 Maxon 电机），通过耦合轮盘驱动达芬奇器械尾部的 4 个转盘。 |
| **运动学与 RCM 控制** | **ROS 2 / libfranka 实时控制栈** | 利用 Panda 的 7 自由度冗余特性，通过逆运动学（IK）约束器械杆始终穿过空间中的虚拟 RCM 点（Trocar 位置）。 |

## 关键技术难点与解决路径

- **软件虚拟 RCM 约束（Software-based RCM）。** 传统达芬奇 PSM（Patient Side Manipulator）采用平行四边形连杆实现机械式 RCM，而 Panda 必须依赖实时运动学求解器。在控制算法中，需将器械轴线上的一点（Trocar 位置）设为零速度约束，利用 Panda 的冗余自由度在维持末端位姿的同时调整臂形（Null-space motion）。Panda 的 7-DOF 冗余性为 RCM 约束提供了足够的零空间自由度，这是该方案可行的运动学基础。

- **高实时性底层通信。** 手术遥操作对延迟极为敏感，Panda 通过 **FCI（Franka Control Interface）** 以最高 1 kHz 的频率实现关节位置或力矩的实时闭环控制，底层基于 libfranka 的实时 UDP 通信。需注意：官方 `franka_ros2` 已不再支持旧款 Panda（转向 FR3），Panda 的 ROS 2 集成需依赖社区维护的驱动（如 `multipanda_ros2`），或直接在 libfranka 层实现实时控制循环。

- **器械驱动与张力标定。** 达芬奇 Si 或 Classic 系列的 EndoWrist 器械依赖内部钢丝绳传动，转接盒在对接器械时需要执行自动归零（Homing）和钢丝预紧力校准，并读取器械内的 1-Wire EEPROM 芯片以识别器械型号与剩余使用次数。该部分与宏操作臂选型无关，保持原方案不变。

## Main Stacks

| Layer | Stack |
|-------|-------|
| Robot Driver | `multipanda_ros2` (ros2_control for Panda) |
| Middleware | ROS 2 Humble |
| RCM Controller | Custom C++ `ros2_controller` (velocity-level, analytical solver) |
| Simulation | MuJoCo (via `multipanda_ros2`) |
| Visualization | RViz2 |

# rcm_panda_servo

A lightweight ROS 2 node that enforces **Remote Center of Motion (RCM)** for a Franka Panda surgical-style instrument, using MoveIt Servo.

## Overview

This node:

- Loads robot kinematics from `/robot_description` (URDF via `kdl_parser` + KDL)
- Listens to `/joint_states` and `TwistStamped` delta commands from servo teleop
- Computes end-effector Jacobian and forward kinematics
- Solves differential IK: primary task = follow Cartesian twist, RCM correction in the null-space
- Publishes `JointJog` velocity commands to MoveIt Servo
- Visualizes the trocar pivot, instrument shaft and tip using RViz markers

## Key Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `trocar_x` | 0.3 | RCM pivot (trocar) base-frame X |
| `trocar_y` | 0.0 | RCM pivot Y |
| `trocar_z` | 0.5 | RCM pivot Z |
| `max_joint_vel` | 1.0 | Joint velocity limit (rad/s) |

## Dependencies

- ROS 2 (Humble / Iron / Jazzy)
- `moveit_servo`
- `kdl_parser`, `orocos_kdl`
- `Eigen3`
- `rclcpp`, standard geometry / sensor / visualization msgs

## Run

```
colcon build --packages-select panda_rcm_control --cmake-clean-cache
source install/setup.bash
ros2 launch panda_sim_bringup panda_rcm.launch.py
```

#### notes for project

> 1. **KDL（Kinematics and Dynamics Library） VS Pinocchio**
>- KDL（Kinematics and Dynamics Library）:KDL 由 Orocos 项目开发，定位是为实时系统提供可用的运动学与动力学代码。它提供了刚体运动学计算、运动链表示，以及正/逆运动学求解器。KDL 的核心优势在于与 ROS 的深度绑定：kdl_parser 可以直接从 URDF 构建 KDL 运动树，MoveIt 等核心组件长期将其作为默认运动学后端。在功能上，KDL 覆盖了几何图元（点、帧、旋量）、运动链的正逆解、基础牛顿-欧拉动力学，并强调实时安全性（不涉及动态内存分配、时间确定性）。不过，KDL 的动力学能力相对基础，逆运动学在关节限位附近也容易出现求解失败的问题（这也是 TRAC-IK 等替代方案出现的原因）。

>- Pinocchio 由 Inria 团队主导开发，核心是基于 Roy Featherstone 算法实现的高性能刚体动力学计算，并提供主要动力学算法的解析导数（如 RNEA、ABA 的导数）。它的设计目标是服务于优化控制（MPC、WBC、轨迹优化）等对计算速度和导数信息有刚性需求的场景。Pinocchio 采用 C++ 模板库设计，利用 Eigen 做线性代数，支持 CppAD、CasADi 等自动微分框架，并具备多线程友好、header-only（核心部分）等特性。其下游生态包括 Crocoddyl（DDP 求解器）、TSID（任务空间逆动力学）、HPP（人形机器人规划）等优化控制框架。ROS 用户可以通过 ros-$ROS_DISTRO-pinocchio 安装，并在 package.xml 中声明依赖。

>-选 KDL：你只需要在 ROS 中快速跑通基础的正逆运动学、坐标变换，或者维护依赖 MoveIt 默认配置的老项目。它的生态兼容性最好，接入成本最低。
>-选 Pinocchio：你从事腿足机器人控制、机械臂优化控制（MPC/WBC）、轨迹优化，或对控制环路频率有苛刻要求（如 1 kHz 以上）。在 ROS 2 中想尝鲜，可以直接用 Pinocchio 的 kinematics_interface 插件替换 KDL 后端来体验性能差异。



