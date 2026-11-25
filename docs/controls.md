# 操作指南

[← 返回 README](../README.md)

[![键盘](https://img.shields.io/badge/Keyboard-键盘控制-475569?style=flat-square)](#状态与操作对照)
[![手柄](https://img.shields.io/badge/Gamepad-手柄控制-107C10?style=flat-square)](#手柄按键对照)
[![ROS 2 Joy](https://img.shields.io/badge/ROS_2-Joy-22314E?logo=ros&logoColor=white&style=flat-square)](#手柄连接与检查)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-视角操作-F59E0B?style=flat-square)](#mujoco-视角快捷键)

键盘指令在**启动终端**输入；MuJoCo 视角操作在**仿真窗口**中执行。下表按本项目实际输入映射整理，手柄使用 Xbox 按键名称；PlayStation 名称见后文对照。

## 选择输入方式

在仓库根目录加载环境后，选择一种输入方式启动：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 键盘
ros2 launch legged_bringup simulation.launch.py robot:=go2 keyboard:=true joystick:=false

# 手柄
ros2 launch legged_bringup simulation.launch.py robot:=go2 keyboard:=false joystick:=true
```

## 状态与操作对照

手柄组合键需按住 `LB` 再按对应按钮。`RB` 的阻尼指令优先于所有 `LB` 组合键。状态切换是否生效取决于当前 FSM 状态；RL2–RL4 需先配置对应策略。

| 状态 / 场景 | 功能 | 键盘 | 手柄 |
| --- | --- | --- | --- |
| `Passive` | 被动阻尼 | `P` | ![RB](https://img.shields.io/badge/RB-475569?style=flat-square) |
| `GetUp` | 起立 | `0` | ![LB + X](https://img.shields.io/badge/LB_%2B_X-0078D4?style=flat-square) |
| `GetDown` | 趴下 | `9` | ![LB + B](https://img.shields.io/badge/LB_%2B_B-D13438?style=flat-square) |
| `FreeStand` | 自由站立，摇杆调整机身姿态与高度 | `8` | ![LB + A](https://img.shields.io/badge/LB_%2B_A-107C10?style=flat-square) |
| `RL0` | 运动策略，`policy0` | `1` | ![LB + Y](https://img.shields.io/badge/LB_%2B_Y-B8860B?style=flat-square) |
| `RL1` | 深度策略，`policy1` | `2` | ![LB + D-pad Up](https://img.shields.io/badge/LB_%2B_D--pad_Up-475569?style=flat-square) |
| `RL2` | 预留策略，`policy2` | `3` | ![LB + D-pad Left](https://img.shields.io/badge/LB_%2B_D--pad_Left-475569?style=flat-square) |
| `RL3` | 预留策略，`policy3` | `4` | ![LB + D-pad Down](https://img.shields.io/badge/LB_%2B_D--pad_Down-475569?style=flat-square) |
| `RL4` | 预留策略，`policy4` | `5` | ![LB + D-pad Right](https://img.shields.io/badge/LB_%2B_D--pad_Right-475569?style=flat-square) |
| RL 策略 | 前进 / 后退 | `W` / `S` | 左摇杆上 / 下 |
| RL 策略 | 左移 / 右移 | `A` / `D` | 左摇杆左 / 右 |
| RL 策略 | 左转 / 右转 | `J` / `L` | 右摇杆左 / 右 |
| `FreeStand` | 调整机身俯仰 | `W` / `S` | 左摇杆上 / 下 |
| `FreeStand` | 调整机身横滚 | `A` / `D` | 左摇杆左 / 右 |
| `FreeStand` | 调整机身偏航 | `J` / `L` | 右摇杆左 / 右 |
| `FreeStand` | 调整机身高度 | `I` / `K` | 右摇杆上 / 下 |

键盘运动输入采用累加方式，松开按键不会自动归零；按 `Space` 归零。手柄输入随摇杆位置变化，回中时输入归零。FreeStand，输入归零表示回到进入该状态时的基准姿态与高度。

常用进入流程：**起立 → 等待站稳 → 选择 RL 策略**。从其他状态切换时，以 FSM 允许的转换为准。

## 手柄按键对照

索引参考 `rl_sar/joystick.md` 的分类方式，并与本项目 `game_controller_node` 和 `JoystickInput.cpp` 的使用核对。以下是标准布局名称，不代表每种手柄都具备全部按钮。

| 区域 | `buttons` 索引 | Xbox / 通用名称 | PlayStation 名称 | 本项目用途 |
| --- | --- | --- | --- | --- |
| 主按键 | `0` | ![A](https://img.shields.io/badge/A-107C10?style=flat-square) | ✕ Cross | 配合 `LB`：自由站立 |
| 主按键 | `1` | ![B](https://img.shields.io/badge/B-D13438?style=flat-square) | ○ Circle | 配合 `LB`：趴下 |
| 主按键 | `2` | ![X](https://img.shields.io/badge/X-0078D4?style=flat-square) | □ Square | 配合 `LB`：起立 |
| 主按键 | `3` | ![Y](https://img.shields.io/badge/Y-B8860B?style=flat-square) | △ Triangle | 配合 `LB`：RL0 |
| 中央 | `4` | Back / Select | Share / Create | 未绑定 |
| 中央 | `5` | Guide | PS | 未绑定 |
| 中央 | `6` | Start | Options | 未绑定 |
| 摇杆按压 | `7` | Left Stick / L3 | L3 | 未绑定 |
| 摇杆按压 | `8` | Right Stick / R3 | R3 | 未绑定 |
| 肩键 | `9` | ![LB](https://img.shields.io/badge/LB-475569?style=flat-square) | L1 | 状态组合键 |
| 肩键 | `10` | ![RB](https://img.shields.io/badge/RB-475569?style=flat-square) | R1 | 阻尼，优先处理 |
| 方向键 | `11` | D-pad ↑ | 方向键 ↑ | 配合 `LB`：RL1 |
| 方向键 | `12` | D-pad ↓ | 方向键 ↓ | 配合 `LB`：RL3 |
| 方向键 | `13` | D-pad ← | 方向键 ← | 配合 `LB`：RL2 |
| 方向键 | `14` | D-pad → | 方向键 → | 配合 `LB`：RL4 |
| 扩展 | `15` | Misc1 | 依设备而定 | 未绑定 |
| 扩展 | `16`–`19` | Paddle1–Paddle4 背键 | 依设备而定 | 未绑定 |
| 扩展 | `20` | Touchpad | 触控板按压 | 未绑定 |

例如，PlayStation 手柄的 **L1 + □** 对应表中的 **LB + X**，即起立。

### 摇杆轴

| `axes` 索引 | 输入字段 | 方向 | RL 策略用途 | FreeStand用途 |
| --- | --- | --- | --- | --- |
| `0` | `lx` | 左摇杆水平，左为正 | 横向速度 | 横滚 |
| `1` | `ly` | 左摇杆垂直，上为正 | 前后速度 | 俯仰 |
| `2` | `rx` | 右摇杆水平，左为正 | 转向速度 | 偏航 |
| `3` | `ry` | 右摇杆垂直，上为正 | 当前不用于速度指令 | 高度 |

扳机 LT / RT（L2 / R2）当前未绑定。实际设备的轴方向和按钮索引可通过 `/joy` 消息确认。

## 手柄连接与检查

仿真通过 `joystick:=true` 自动启动手柄节点，无需重复启动。单独检查手柄时可运行：

```bash
source /opt/ros/humble/setup.bash
ros2 run joy game_controller_node
```

另一个终端查看原始手柄消息，依次按键、移动摇杆核对索引：

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /joy
```

运行完整控制流程后，可查看转换后的控制输入：

```bash
source install/setup.bash
ros2 topic echo /control_input
```

## MuJoCo 视角快捷键

先让 **MuJoCo 仿真窗口**获得焦点。与启动终端中的机器人指令分开。

| 操作 | 快捷键 |
| --- | --- |
| 显示 / 隐藏相机视锥 | `Q` |
| 锁定并跟随机器人 | `Ctrl` + 鼠标右键双击机器人 |
| 返回自由视角 | `Esc` |
| 重置仿真 | `Backspace` |
| 暂停 / 继续 | `Space` |
| 选中机器人本体 | `鼠标左键双击机器人躯干` |  选中后高亮，后续施力作用于此 body |
| 施加线性力 | `选中后，Ctrl + 右键拖动` |
| 施加扭矩 / 旋转力 | `选中后，Ctrl + 左键拖动` |

## 映射维护入口

- [键盘输入](../src/commands/keyboard_input/src/KeyboardInput.cpp)
- [手柄输入](../src/commands/joystick_input/src/JoystickInput.cpp)
- [手柄节点启动配置](../src/commands/joystick_input/launch/joystick.launch.py)
- [FSM 状态定义](../src/controllers/legged_controller/include/legged_controller/fsm/types.hpp)
