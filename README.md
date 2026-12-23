# 消防无人机竞赛 · 仿真操作指南

在 Gazebo Harmonic 的消防场地中，使用 ROS 2 Jazzy 和 PX4 SITL 控制搭载模拟 Mid360 的四旋翼。本文演示 **预览航线 → 起飞 → 按点巡航 → 返回起点 → 自动降落**。任务由 [local_mission](control_ws/src/ego_px4_adapter/ego_px4_adapter/local_mission.py) 执行，固定航点模式没有主动避障。

> 仅用于隔离的 SITL 仿真。启动任务会自动请求 Offboard 和解锁。请断开实机及其他 PX4 实例，不要同时运行多个控制节点。仓库已包含场地运行资源，首次部署请先检查模型路径。

已有完整环境可直接跳到 [启动与预览](#启动与预览)。历史验证范围见 [基线记录](STABLE_BASELINE.md)。

## 首次部署

以 Ubuntu 24.04、已安装 ROS 2 Jazzy Desktop 和 Gazebo Harmonic 的 Bash 环境为例。[启动文件](control_ws/src/fire_sim_bringup/launch/fire_sim_bringup.launch.py) 和脚本固定读取 `~/firefighting_uav`。下面的克隆步骤用于新目录，已有工作区请先核对版本和路径，保留原有配置。

```bash
git clone -b develop https://github.com/OwenQwen/firefighting-uav-competition.git ~/firefighting_uav
cd ~/firefighting_uav
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-rosdep python3-yaml \
  ros-jazzy-ros-gz ros-jazzy-sensor-msgs-py libpcl-dev libeigen3-dev
source /opt/ros/jazzy/setup.bash
# 仅在尚未初始化 rosdep 的主机上运行 sudo rosdep init
rosdep update
```

### 场地资源检查

[世界文件](gazebo_models/fire_rescue_arena_demo.sdf) 引用 `model://fire_rescue_arena`。仓库内的 [场地模型](gazebo_models/fire_rescue_arena/model.sdf) 使用 OBJ 和 MTL 呈现网格与材质，另用 11 个简化碰撞体处理物理接触。场地中心为原点，地面为 Z=0，范围 4 m × 4 m。启动文件会设置资源路径，单独检查场景时可运行以下命令。

```bash
cd ~/firefighting_uav/gazebo_models
export GZ_SIM_RESOURCE_PATH="$PWD${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
ls fire_rescue_arena/{model.config,model.sdf,meshes/arena_visual.obj,meshes/arena_visual.mtl}
gz sdf -k fire_rescue_arena_demo.sdf
gz sim -r fire_rescue_arena_demo.sdf
```

确认地面、围网、隔板和标志物可见后关闭独立场景，避免与后续 launch 重复。若只看到空世界，检查资源路径是否指向 `gazebo_models` 这一层。

### PX4 与通信

以下提交对应本项目的本地仿真环境。PX4 工具链初次安装后，按安装脚本提示重新登录或重启。

```bash
cd ~/firefighting_uav
git clone https://github.com/PX4/PX4-Autopilot.git px4/PX4-Autopilot
cd px4/PX4-Autopilot
git checkout 6ea3539157ca358c70a515878b77077af7d4611d
git submodule update --init --recursive
bash Tools/setup/ubuntu.sh --no-nuttx
```

```bash
source /opt/ros/jazzy/setup.bash
cd ~/firefighting_uav/px4/PX4-Autopilot
make px4_sitl_default
test -x build/px4_sitl_default/bin/px4 && test -f build/px4_sitl_default/rootfs/gz_env.sh && echo "PX4 build OK"
command -v MicroXRCEAgent || command -v micro-xrce-dds-agent
```

若最后一行没有输出，安装 Agent 2.x。启动文件将自行占用 UDP 8888，不用另开 Agent。

```bash
cd ~/firefighting_uav
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git agent
cmake -S agent -B agent/build
cmake --build agent/build -j4
sudo cmake --install agent/build
sudo ldconfig
MicroXRCEAgent --help
```

### 构建 ROS 工作区

即使关闭控制适配器，启动文件仍会查找 EGO。先在指定版本上应用 [Jazzy 补丁](patches/ego_planner_jazzy_changes.patch)，然后依次加载各工作区。补丁只应用一次。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/firefighting_uav
git clone https://github.com/PX4/px4_msgs.git ros2_ws/src/px4_msgs
git -C ros2_ws/src/px4_msgs checkout 392e831c1f659429ca83902e66820d7094591410
git clone -b ros2_version https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git ego_ws/src/ego-planner-swarm
ego=ego_ws/src/ego-planner-swarm
git -C "$ego" checkout 23a8d5a191711dd65633df689bd00f55d4dea8f9
patch_file="$PWD/patches/ego_planner_jazzy_changes.patch"
git -C "$ego" apply --check "$patch_file" && git -C "$ego" apply "$patch_file"
rosdep install --from-paths ros2_ws/src ego_ws/src bridge_ws/src control_ws/src --ignore-src -r -y
```

检查并处理 rosdep 报出的缺失依赖，再构建。

```bash
for ws in ros2_ws ego_ws bridge_ws control_ws; do
  cd "$HOME/firefighting_uav/$ws" || break
  colcon build --symlink-install --parallel-workers 2 || break
  source install/setup.bash
done
ros2 pkg prefix ego_planner
ros2 pkg executables ego_px4_adapter
```

## 启动与预览

每个新终端先加载以下环境。若使用现有工作区，确认这些路径与实际安装目录一致。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/firefighting_uav
for ws in ros2_ws ego_ws bridge_ws control_ws; do
  source "$HOME/firefighting_uav/$ws/install/setup.bash"
done
```

**终端 A** 启动仿真。明确设置 `adapter:=false`，让固定航点节点独占控制输出。各组件分批启动，等待场地、飞机和 RViz 加载。

```bash
ros2 launch fire_sim_bringup fire_sim_bringup.launch.py adapter:=false
```

**终端 B** 加载配置并等待。此步只预览航线。

```bash
ros2 run ego_px4_adapter local_mission
```

**终端 C** 检查数据。确认脚本输出 `RESULT: READY`，终端 B 也已进入 `READY`。脚本显示的 `heading_good` 未纳入最终判定，请单独检查。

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
- **残留进程**优先在原终端关闭。[firereset.sh](scripts/firereset.sh) 会按名称批量终止 PX4、Agent、Gazebo、RViz 等进程并重启仿真，可能影响其他项目，且未显式清理 `local_mission`。只在独占仿真环境中、手动关闭任务节点后使用。
