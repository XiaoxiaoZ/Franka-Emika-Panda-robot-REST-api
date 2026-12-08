# 物理仿真（Gazebo）

最后更新：2026-12-08　分支：`sim/physics`

现有的 `tests/sim/`（`demo.launch`）是**运动学**仿真：关节角按计划直接插值，没有重力、接触和摩擦，夹爪抓不起任何东西。这里提供一套**物理**仿真：Gazebo 11 + 官方 `franka_gazebo`，机械臂由力矩控制器驱动，夹爪有接触力，物体会受重力下落、被夹住、被带走。

FrankaServer 的 HTTP API **不用修改**就能对接这套仿真：`franka_gazebo` 发布和真机同名的 `franka_state_controller` 话题、夹爪 action（`/franka_gripper/*`）和 `/franka_control/error_recovery`。

---

## 1. 组成

| 部分 | 说明 |
|---|---|
| Gazebo 11 | 无界面（`gazebo_gui:=false`），ODE 物理引擎，`use_sim_time` |
| `franka_gazebo` | Panda + Franka Hand，`FrankaHWSim` 和夹爪仿真；机器人模型来自 `~/catkin_ws` 里打过补丁的 `franka_description`（20 mm 转接件 + 自制手指碰撞盒，见 `docs/robot_setup.md`） |
| 控制器 | `effort_joint_trajectory_controller`（力矩控制的轨迹跟踪，PD 增益见 `franka_gazebo/config/sim_controllers.yaml`）、`franka_state_controller`、`franka_gripper` |
| MoveIt | 系统自带 `panda_moveit_config` 的 `demo_gazebo.launch`，`move_group` 通过 simple controller manager 连到上面的控制器 |
| API 服务器 | `python/restful.py`，原样运行 |

`/opt/ros` 下的任何文件都没有改动。

## 2. 端口（不会和真机或其他仿真冲突）

| 用途 | 端口 |
|---|---|
| ROS master | 11320 |
| Gazebo master（gzserver） | 11365 |
| FrankaServer API | 127.0.0.1:5120 |
| 临时文件、状态、日志 | `/tmp/franka_sim_phys/` |

真机用 11311 和 5000，运动学仿真用 11312 起和 5100 起，互不干扰。

## 3. 启动和停止

```bash
cd ~/Documents/FrankaServer
tests/sim_physics/start_physics.sh          # 约 20 s，日志出现 "You can start planning now!"
tests/sim_physics/restart_server.sh         # API 在 127.0.0.1:5120
# ……使用……
tests/sim_physics/stop_physics.sh           # 按端口/PID 停止 API、roslaunch 和 gzserver
```

需要访问这套仿真的 ROS 命令，用 `tests/sim_physics/sh.sh` 包一层（它设好 `ROS_MASTER_URI` 等环境变量），例如：

```bash
tests/sim_physics/sh.sh rosservice call /controller_manager/list_controllers
tests/sim_physics/sh.sh gz stats -d 3       # 实时因子
```

## 4. 测试和演示

| 脚本 | 内容 | 2026-12-08 结果 |
|---|---|---|
| `check_endpoints.py` | 逐个检查 API 端点（会让机械臂和夹爪动） | 11/11 通过，见下表 |
| `demo_grasp.py`（用 `sh.sh` 运行） | 在 Gazebo 里放一张桌子和一个 5 cm、50 g 的方块，**只通过 HTTP API** 把它抓起、抬起、横移、松开，同时从 Gazebo 读方块的真实位姿 | 见下文 |
| `scene_to_gazebo.py [--watch]`（用 `sh.sh` 运行） | 把规划场景里未附着的物体同步成 Gazebo 里的静态刚体 | 见下文 |
| `check_scene_mirror.py`（用 `sh.sh` 运行） | 物理验证同步效果 | 见下文 |

**端点（`check_endpoints.py`）**

| 端点 | 结果 |
|---|---|
| `/joints`、`/state` | 正常 |
| `/plan/dry_run` | 正常 |
| `/control/goto_joints` | 在物理仿真下真实运动，到位误差 0.0002 rad |
| 静止 3 s（重力） | 漂移 ≤ 1e-5 rad |
| `/control/gripper_homing` | 正常，张开到 0.078 m |
| `/control/gripper_open` / `gripper_close` | 正常，总宽度 0.064 / 0.020 m（`franka.py` 里每指 0.032 / 0.010 m 的上限，和真机一致） |
| `/control/gripper_grasp` | 正常 |
| `/force` | 正常（F_ext 来自仿真模型的估计） |
| `/control/home` | 正常 |

**抓取演示（`demo_grasp.py`）**：方块的真实位姿来自 Gazebo。

| 步骤 | 结果 |
|---|---|
| 抓取（40 N） | 成功，夹爪宽度 49.5 mm |
| 抬起 | 方块升高 120.6 mm，跟着 TCP 走 |
| 保持 3 s | 滑移 0.36 mm |
| 横移 15 cm | 方块横移 150 mm，与 TCP 的水平偏差 1.4 mm |
| 松开 | 方块落下 120 mm，回到桌面 |

**场景同步（`check_scene_mirror.py`）**：通过 `/scene/batch` 推入的物体 1.25 s 后出现在 Gazebo 里；丢下的 3 cm 方块停在它顶面上（z = 0.1395 m，预期 0.140 m）；删除命名空间后，Gazebo 里的物体也被删掉，方块掉到地上。

**性能**：4 核 CPU、无 GPU，无界面运行时实时因子约 0.95。

## 5. 和真机的差别（已知局限）

- **控制方式不同**：仿真用 PD 增益的力矩轨迹控制器，真机由 libfranka 在 1 kHz 下控制，跟踪误差、超调和停止行为都不一样。
- **没有真机的反射和安全机制**：碰撞阈值、力矩反射、急停等行为只做了部分模拟（`error_recovery` 接口存在）。
- **外力估计**：`/force` 的 F_ext 来自仿真模型，不是真实传感器的量级和噪声。
- **末端负载**：`franka_gazebo` 设置 `m_ee = 0.76 kg`（标准手爪），没有算上转接件、相机和支架的质量。
- **相机和支架只在 MoveIt 里**：D435 和支架是 API 启动时附着到 MoveIt 场景的碰撞体，Gazebo 里的机器人没有它们，所以仿真里它们不会和东西发生物理碰撞（规划时仍然会避开）。
- **没有相机仿真**：`/camera/*` 通过 pyrealsense 直接访问 USB 设备，不走 ROS 话题，接 Gazebo 相机插件需要改服务器，暂时没做。
- **接触质量**：ODE 的接触由刚度和阻尼参数近似，手指上的泡棉没有建模；很小或很薄的物体、高速抓取可能出现穿透或弹开。
- **虚拟墙只是虚拟的**：实验室的虚拟墙和天花板只存在于 MoveIt 规划场景（规划时避开），Gazebo 里没有，这是有意的。`scene_to_gazebo.py` 只同步通过场景 API 推入的物体。
- **第 2 关节的规划范围**：沿用系统 `panda_moveit_config` 被手工改过的 ±1.0 rad 规划限位，停靠姿态和目标要在这个范围内。
- **时间**：仿真用 `/clock`（`use_sim_time`），实时因子低于 1 时，运动在墙钟上会更慢。
