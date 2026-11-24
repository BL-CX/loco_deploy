# loco_deploy

基于 ROS 2 / ros2_control 的足式机器人策略部署框架，支持 ONNX Runtime、LibTorch 推理及多策略切换，提供 Unitree Go2 的 MuJoCo 仿真示例。

## 环境安装

环境：Ubuntu 22.04、ROS 2 Humble、Linux x86_64。请先安装 ROS 2 Humble，再安装依赖：

```bash
sudo apt update
sudo apt install build-essential cmake git curl unzip python3-colcon-common-extensions \
  python3-rosdep libeigen3-dev libtbb-dev libopencv-dev \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-generate-parameter-library ros-humble-cv-bridge \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joy \
  ros-humble-mujoco-ros2-control ros-humble-diagnostic-updater python3-rich

git clone https://github.com/xjtuir/loco_deploy.git
cd loco_deploy
source /opt/ros/humble/setup.bash
# 首次使用 rosdep 时执行 sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## 编译

在仓库根目录执行，脚本会自动下载推理依赖至 `.deps/`：

```bash
bash build.sh          # ONNX Runtime + LibTorch
# bash build.sh torch  # 仅 LibTorch
# bash build.sh onnx   # 仅 ONNX Runtime
```

下载版本：ONNX Runtime 1.22.0、LibTorch 2.5.0 CPU。

## 运行示例

在仓库根目录启动 Go2 MuJoCo 仿真及控制器，默认启用键盘；无手柄时关闭手柄输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch legged_bringup simulation.launch.py robot:=go2
```

在启动终端中按 `0` 起立，等待站稳后按 `1` 进入默认 RL 策略，再使用键盘控制：

| 按键 | 功能 |
| --- | --- |
| `P` | 被动阻尼模式 |
| `0` / `9` | 起立 / 趴下 |
| `8` | 自由站立 |
| `1` / `2` | RL0 运动策略 / RL1 深度策略 |
| `W` / `S` | 前进 / 后退 |
| `A` / `D` | 左移 / 右移 |
| `J` / `L` | 左转 / 右转 |
| `I` / `K` | 调整高度（自由站立） |
| 空格 | 速度指令归零 |
| `Ctrl+C` | 退出 |

无界面运行可追加 `headless:=true`；无交互终端时追加 `keyboard:=false`。RL2–RL4 为预留策略槽位，需配置模型后使用。

## 深度图可视化

深度图可视化由环境变量 `SHOW_DEPTH` 控制，用于预览策略的深度输入。

```bash
export SHOW_DEPTH=1   # 启用深度图可视化；不设置或设为 0 则关闭
```

启用后，会在运行含深度图策略时弹出深度图窗口。

## MuJoCo 仿真窗口快捷键

以下操作需先让 **MuJoCo 仿真窗口获得焦点**。

| 操作 | 快捷键 | 说明 |
|---|---|---|
| 切换相机视锥显示 | `Q` | 显示/隐藏各相机的视锥（frustum）线框 |
| 视角跟随机器人 | `Ctrl` + 鼠标右键双击机器人 | 相机锁定并跟随该机器人移动 |

> 提示：按 `Esc` 退出跟随模式，回到自由视角。

## 配置

- 机器人参数：`src/legged_bringup/config/go2/robot.yaml`
- 策略与模型：`src/legged_bringup/config/go2/policy.yaml`、同目录下的 `policy/`
- 仿真与控制器：`src/descriptions/go2_description/config/ros2_control.yaml`

替换策略时需同步检查模型路径、观测项及历史顺序、关节映射和动作缩放。

控制器、FSM 和各状态共享 `ControlContext`：`state` 为拍平后的机器人反馈，`command` 为关节指令，`input` 为本周期从 `RealtimeBuffer` 复制的输入快照。控制器在调用无参 `fsm_->run()` 前更新该快照，字段统一通过 `context_.input.ly` 等形式访问；策略工作线程使用独立的输入快照。

## 参考项目

- [rl_sar](https://github.com/fan-ziqi/rl_sar)
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control)

## TODO

- [ ] 接入实机硬件接口并验证部署。
- [ ] 扩展机器人模型与策略示例。
- [ ] 完善深度策略验证与部署测试。
