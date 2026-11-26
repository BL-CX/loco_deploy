<div align="center">

# loco_deploy

**基于 ROS 2 / ros2_control 的足式机器人策略部署框架**

从 MuJoCo 仿真到策略推理，统一观测、控制接口与状态切换。

[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![ros2_control](https://img.shields.io/badge/ros2__control-Humble-00979D?logo=ros&logoColor=white)](https://control.ros.org/humble/)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-Simulation-F59E0B)](https://mujoco.org/)
[![ONNX Runtime](https://img.shields.io/badge/ONNX_Runtime-1.22.0-005CED?logo=onnx&logoColor=white)](https://onnxruntime.ai/)
[![LibTorch](https://img.shields.io/badge/LibTorch-2.5.0_CPU-EE4C2C?logo=pytorch&logoColor=white)](https://pytorch.org/)

[快速开始](#快速开始) · [仿真运行](#仿真运行) · [操作指南](docs/controls.md) · [开发工具](docs/clang_tools.md) · [配置说明](#配置说明) · [项目结构](#项目结构)

</div>

---

## 项目概览

`loco_deploy` 将机器人反馈、策略推理和关节指令组织在 ROS 2 控制框架中，提供 Go2 运动策略和深度策略示例。

- **统一控制流程**：通过 `ros2_control` 接入关节与 IMU 状态，使用 FSM 管理阻尼、起立、趴下和策略切换。
- **双推理后端**：支持 ONNX Runtime 与 LibTorch / TorchScript，按需要选择构建。
- **深度观测**：支持图像历史、缩放、裁剪和归一化，以及独立深度编码器。
- **交互与诊断**：提供键盘、手柄输入，以及终端中的控制器诊断表。

| 项目 | 当前范围 |
| --- | --- |
| 开发环境 | Ubuntu 22.04 · ROS 2 Humble |
| 仿真示例 | Unitree Go2 · MuJoCo |
| 推理方式 | CPU；ONNX Runtime / LibTorch |
| 扩展方向 | 真机硬件接口、更多机器人 |

> [!NOTE]
> 当前自动下载脚本面向 **Linux x86_64 CPU**。Jetson / Orange Pi 等 ARM64 设备需要另行准备匹配架构的运行时；当前推理实现没有启用 CUDA 或 TensorRT。

```mermaid
flowchart LR
    SIM[MuJoCo 仿真] -->|关节与 IMU 状态| CTRL[legged_controller / FSM]
    INPUT[键盘 / 手柄] -->|控制输入| CTRL
    DEPTH[深度图像] --> CTRL
    CTRL -->|观测| RUNTIME
    RUNTIME[policy_runtime] -->|策略动作| CTRL
    CTRL -->|关节指令| SIM
    CTRL --> DIAG[诊断信息]
```

## 快速开始

### 1. 准备环境

先安装 [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html)，再安装构建、控制与仿真依赖：

```bash
sudo apt update
sudo apt install build-essential cmake git curl unzip python3-colcon-common-extensions \
  python3-rosdep libeigen3-dev libtbb-dev libopencv-dev \
  libyaml-cpp-dev libfmt-dev libspdlog-dev libboost-system-dev python3-dev pybind11-dev \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-generate-parameter-library ros-humble-cv-bridge \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joy \
  ros-humble-mujoco-ros2-control ros-humble-diagnostic-updater python3-rich
```

### 2. 获取代码

```bash
git clone https://github.com/xjtuir/loco_deploy.git
cd loco_deploy
source /opt/ros/humble/setup.bash
```

### 3. 编译

在仓库根目录执行：

```bash
bash build.sh          # ONNX Runtime + LibTorch
# bash build.sh onnx   # 仅 ONNX Runtime；可运行当前自带的 Go2 ONNX 策略
# bash build.sh torch  # 仅 LibTorch；用于自行配置的 TorchScript 策略
```
| 目标架构 | ONNX Runtime | LibTorch |
| --- | --- | --- |
| Linux x86_64	| v1.22.0 |	v2.5.0 CPU |
| Jetson | v1.22.0 | 按 JetPack 版本安装 |
| Orange Pi 等aarch64 | v1.22.0 | 不支持 |

## 仿真运行

### 启动 Go2

在仓库根目录执行。以下示例只使用键盘：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch legged_bringup simulation.launch.py robot:=go2
```

在启动终端中按 **`0` 起立 → 等待站稳 → `1` 进入运动策略**，然后使用 `W / A / S / D` 控制运动。按 `2` 切换到已配置的深度策略。

### 常用启动选项

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `robot` | `go2` | 选择机器人配置与描述包 |
| `keyboard` | `true` | 启用键盘输入 |
| `joystick` | `true` | 启用手柄输入；无手柄时设为 `false` |
| `headless` | `false` | 关闭 MuJoCo 交互窗口 |
| `diagnostics` | `true` | 在交互终端中显示诊断表 |
| `ros2_control_file` | 随机器人选择 | 指定控制器与仿真插件配置 |
| `xacro_file` | 随机器人选择 | 指定机器人 Xacro 文件 |


## 操作指南

键盘、手柄的状态切换与运动控制，以及 MuJoCo 视角快捷键，见 **[操作指南](docs/controls.md)**。文档包含统一操作表、手柄按键图标、Xbox / PlayStation 名称与按钮索引对照。

### 深度图预览

在启动前设置环境变量，预览策略处理后的深度输入：

```bash
export SHOW_DEPTH=1
ros2 launch legged_bringup simulation.launch.py robot:=go2 joystick:=false
```

切换到含深度输入的策略后显示窗口。关闭预览时使用：

```bash
unset SHOW_DEPTH
```

## 配置说明

配置按机器人参数、策略参数和控制接口分开管理：

| 配置入口 | 负责内容 |
| --- | --- |
| [robot.yaml](src/legged_bringup/config/go2/robot.yaml) | 机器人与控制器使用的机器人参数 |
| [policy.yaml](src/legged_bringup/config/go2/policy.yaml) | 模型路径、推理周期、观测历史、关节映射与动作参数 |
| [policy/](src/legged_bringup/config/go2/policy/) | 运动模型、深度策略 actor 和深度编码器 |
| [ros2_control.yaml](src/descriptions/go2_description/config/ros2_control.yaml) | 控制频率、广播器、控制接口、深度话题及 MuJoCo 相机插件 |
| [mujoco.xacro](src/descriptions/go2_description/xacro/mujoco.xacro) | MuJoCo 模型与硬件接口描述 |

仿真启动时，`simulation.launch.py` 将控制器配置、`robot.yaml` 和 `policy.yaml` 传给控制器 spawner；MuJoCo 节点加载仿真与控制器配置。

<details>
<summary><b>控制器内部数据流</b></summary>

控制器、FSM 和各状态共享 `ControlContext`：`state` 保存机器人反馈，`command` 保存关节指令，`input` 保存当前控制周期的输入快照。控制器更新快照后调用 `fsm_->run()`；策略工作线程使用独立的输入快照。

</details>

## 项目结构

```text
loco_deploy/
├── build.sh                      # 构建入口与后端选择
├── docs/                         # 操作指南与手柄映射
├── scripts/                      # 推理运行时下载
└── src/
    ├── commands/                 # 键盘、手柄与控制输入消息
    ├── controllers/
    │   └── legged_controller/    # ros2_control 控制器、FSM 与诊断
    ├── descriptions/
    │   └── go2_description/      # Go2 模型、场景与控制配置
    ├── legged_bringup/           # Launch、机器人参数与策略模型
    └── libraries/
        ├── legged_parameters/   # 参数定义
        ├── policy_runtime/      # 观测处理、深度处理与模型推理
        └── robot_model/         # 机器人状态与模型数据
```

## 参考项目

感谢以下项目提供的实现参考：

- [rl_sar](https://github.com/fan-ziqi/rl_sar)：强化学习策略仿真验证与真机部署。
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)：四足机器人 ROS 2 控制实现。
- [PROOF](https://syw-robotics.github.io/proof-loco/)：视觉策略。
- [ros2_control](https://github.com/ros-controls/ros2_control)：ROS 2 控制框架。
- [MuJoCo](https://github.com/google-deepmind/mujoco)：机器人动力学仿真。
