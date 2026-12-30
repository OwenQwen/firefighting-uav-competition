# 消防无人机竞赛 · 仿真操作指南

在 Gazebo Harmonic 的消防场地中，使用 ROS 2 Jazzy 和 PX4 SITL 控制搭载模拟 Mid360 的四旋翼。本文演示 **预览航线 → 起飞 → 按点巡航 → 返回起点 → 自动降落**。任务由 [local_mission](control_ws/src/ego_px4_adapter/ego_px4_adapter/local_mission.py) 执行，固定航点模式没有主动避障。

> 仅用于隔离的 SITL 仿真。启动任务会自动请求 Offboard 和解锁。请断开实机及其他 PX4 实例，不要同时运行多个控制节点。仓库已包含场地运行资源，首次部署请先检查模型路径。

已有完整环境可直接跳到 [启动与预览](#启动与预览)。历史验证范围见 [基线记录](STABLE_BASELINE.md)。

## 首次部署

推荐 Ubuntu 24.04 桌面版和干净的 Bash 终端。已安装 Git 即可开始，退出 Conda 和其他 ROS 工作区。克隆目录可以自选，路径中不要含空格。

```bash
git clone https://github.com/OwenQwen/firefighting-uav-competition.git
cd firefighting-uav-competition
bash scripts/setup.sh --dry-run
bash scripts/setup.sh
source scripts/env.sh
```

安装过程不启动飞行。脚本使用 sudo 配置 ROS 和 OSRF 软件源，安装系统包，通过 rosdep 解析 ROS 依赖，按 `ros2_ws → ego_ws → bridge_ws → control_ws` 顺序构建，再编译 PX4 SITL 和 Agent。下载中断可重试，内存紧张时使用 `UAV_JOBS=1 bash scripts/setup.sh`。仅编译 ROS 及 EGO 时用 `bash scripts/setup.sh --core`，此时不含 Gazebo 桥、PX4 和 Agent。

| Ubuntu | ROS 2 | Gazebo Harmonic 桥 | EGO 处理 |
| --- | --- | --- | --- |
| 24.04 | Jazzy | `ros-jazzy-ros-gz` | 原项目基线，应用完整补丁 |
| 22.04 | Humble | `ros-humble-ros-gzharmonic` | 保留原有 `cv_bridge.h`，其余补丁照常应用，待完整 SITL 回归 |

Humble 的 Fortress 桥和 Harmonic 桥[存在包冲突](https://gazebosim.org/docs/harmonic/ros_installation/)。脚本遇到冲突时退出，建议使用干净系统。其他 Ubuntu 版本暂不自动安装。不同发行版请使用独立克隆。

[ROS 清单](dependencies.repos) 和 [仿真清单](simulation.repos) 固定了四个上游仓库的提交。脚本会检查已有源码的地址、提交和 [EGO 补丁](patches/ego_planner_jazzy_changes.patch) 状态，不会重置已有工作。系统包与 Python 包仍随上游更新。`.uav/` 存储本地 Agent 和 PX4 Python 环境，`scripts/env.sh` 负责设置 `FIRE_UAV_ROOT` 和各工作区路径，不修改 `.bashrc`。

```bash
ros2 pkg prefix ego_planner
ros2 pkg executables ego_px4_adapter
command -v MicroXRCEAgent
```

### 场地资源检查

[世界文件](gazebo_models/fire_rescue_arena_demo.sdf) 引用 `model://fire_rescue_arena`。仓库内的 [场地模型](gazebo_models/fire_rescue_arena/model.sdf) 使用 OBJ 和 MTL 呈现网格与材质，另用 11 个简化碰撞体处理物理接触。场地中心为原点，地面为 Z=0，范围 4 m × 4 m。启动文件会设置资源路径，单独检查场景时可运行以下命令。

```bash
cd "$FIRE_UAV_ROOT/gazebo_models"
export GZ_SIM_RESOURCE_PATH="$PWD${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
ls fire_rescue_arena/{model.config,model.sdf,meshes/arena_visual.obj,meshes/arena_visual.mtl}
gz sdf -k fire_rescue_arena_demo.sdf
gz sim -r fire_rescue_arena_demo.sdf
```

确认地面、围网、隔板和标志物可见后关闭独立场景，避免与后续 launch 重复。若只看到空世界，检查资源路径是否指向 `gazebo_models` 这一层。

## 启动与预览

每个新终端先回到仓库根目录执行 `source scripts/env.sh`。若希望自动补齐缺少的构建，可以用 `bash scripts/firereset.sh` 代替终端 A 的启动命令。它会检查已有进程，发现冲突就退出，不会强制结束其他任务。

**终端 A** 启动仿真。明确设置 `adapter:=false`，让固定航点节点独占控制输出。各组件分批启动，等待场地、飞机和 RViz 加载。

```bash
ros2 launch fire_sim_bringup fire_sim_bringup.launch.py adapter:=false
```

**终端 B** 加载配置并等待。此步只预览航线。

```bash
ros2 run ego_px4_adapter local_mission
```

**终端 C** 检查数据。确认脚本输出 `RESULT: READY`，终端 B 也已进入 `READY`。航向不可用或收不到状态时，检查脚本会拒绝报告就绪。它只检查部分遥测字段，不能代替对发布者、任务配置和仿真隔离的检查。

```bash
./scripts/firecheck.sh
ros2 topic echo /sim/odom --once
ros2 topic echo /fire_mission/preview_path --once
```

在 RViz 将 **Fixed Frame** 设为 `world`，添加 **Path** 并选择 `/fire_mission/preview_path`。对照场地检查每段航线的高度、转弯位置和障碍物间距。点云可通过 `ros2 topic hz /sim/mid360/points` 检查，按 Ctrl+C 结束频率观察。

## 修改航线与执行

编辑 [config/mission.yaml](config/mission.yaml)。默认共 13 个航点，起飞高度 0.50 m，经走廊、检查点、任务点后沿返回航点回到 `HOME_HOVER`。返回路径由 YAML 明确给出，删掉末尾返回段会改变最终降落位置。

| 配置 | 含义 |
| --- | --- |
| `x, y, z` | 相对起飞点的米数，沿场地 +X、+Y、向上。映射到 PX4 NED 的增量为 `(y, x, -z)` |
| `dwell` | 到点后停留秒数 |
| `xy_speed, z_speed` | 水平和垂直速度上限，单位 m/s |
| `xy_accel, z_accel` | 水平和垂直加速度，单位 m/s² |
| `xy_tolerance, z_tolerance, stable_time` | 水平、垂直到点容差（米）及稳定时间（秒） |

只在 `WAIT_HOME` 或 `READY` 时重载。检查响应和更新后的 RViz 路径。

```bash
ros2 service call /fire_mission/reload std_srvs/srv/Trigger '{}'
```

**确认预览与就绪检查通过后**，在终端 C 单独执行。启动时锁定起飞点，节点依次进入 `PRESTREAM → MISSION → LANDING`。观察 PX4 实际模式和落地状态，服务成功仅表示请求已接受。

```bash
ros2 service call /fire_mission/start std_srvs/srv/Trigger '{}'
```

**中止任务**时，在 `PRESTREAM` 或 `MISSION` 调用下方服务。它直接请求 PX4 降落，不会先飞回原点。

```bash
ros2 service call /fire_mission/abort std_srvs/srv/Trigger '{}'
```

## 停止、复位与排查

确认仿真飞机已落地并解除武装，再依次用 Ctrl+C 关闭 B 和 A。重新运行时重启任务节点，重新检查原点和航线。

- **找不到模型**时核对场地目录层级和 `model.config` 引用的 SDF，检查 Gazebo 终端的 URI 报错。
- **一直 WAIT_HOME** 时分别检查 `/sim/odom`、`/fmu/out/vehicle_local_position` 和 `/fmu/out/vehicle_status_v1`。前者依赖 [Gazebo 桥](config/gz_bridge.yaml)，后两者依赖 Agent 和匹配的 px4_msgs。不要跳过预检。
- **看不到预览**时确认运行的是 `local_mission`，检查 `world` 坐标系与里程计。另一个入口 `preset_mission` 使用独立航线。
- **残留进程**　先确认已落地并解除武装，再回到启动进程的终端按 Ctrl+C，确认 UDP 8888 和 PX4 实例已释放。
