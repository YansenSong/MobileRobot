# Alpha

3D LiDAR 差速底盘的 Gazebo 仿真、建图与导航项目。默认车体为 TurtleBot4 Standard，沿用项目的 MID-360、IMU 和相机。

## 项目结构

`src/` 按功能分层，ROS 包名保持不变：

```text
src/
├── mapping/lio-sam/                         # 保留的 LIO-SAM 入口
├── mapping/better_fastlio2/                  # 默认 MID-360 建图与可选回环
├── interfaces/livox_ros_driver2/             # 官方 Livox 消息定义（仿真使用，不含硬件驱动）
├── localization/liorf_localization/         # 定位
├── planning/
│   ├── nav2_smac_planner/                    # 全局规划
│   └── smac_neupan_bridge/                # 差速规划接口
├── control/
│   ├── neupan_ros2/                          # 局部避障
│   └── vehicle_control/                    # 运动控制
├── bringup/                             # 系统启动编排（robot_bringup）
├── simulation/          # 仿真、模型和传感器
└── extension/
    ├── nav_status/                         # 导航状态监控
    ├── mission_manager/                    # 机器人侧任务管理
    └── area_rules/                         # 区域规则

third_party/RobotPilot/                         # 机器人网页与后端
third_party/pcd2pgm/                            # PCD 转 2D 地图工具
```

默认导航使用 Smac2D 全局规划和 NeuPAN `turtlebot4` 差速配置，控制量为线速度与角速度。轮距 0.233 m，轮半径 0.03575 m，速度上限 0.31 m/s、1.90 rad/s。适配与测试记录见 [差速底盘说明](docs/differential_drive.md)。

## 1. 编译

在项目根目录执行：

```bash
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential
source install/setup.bash
```

S0 平台接口、机器人事件补传与安全门禁的当前状态见 [S0 实施记录](docs/s0/S0_IMPLEMENTATION_REPORT.md)、[架构边界](docs/s0/architecture.md) 和 [协议目录](docs/s0/contracts/api-v1.md)。可用 `bash scripts/check_s0.sh` 执行本地构建与单测；需要先在 `third_party/RobotPilot/web` 运行 `npm ci`。脚本会明确跳过需要 Gazebo 运行态与实机设备的验收。

每个新终端均需加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## MID-360 仿真接口

仿真默认提供官方风格的 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`，10 Hz）
和 `/livox/imu`（200 Hz）。**后者加速度沿用官方驱动的 g 单位**；SI 版本为
`/livox/imu_si`。兼容点云 `/points_raw` 及底盘 `/imu/data` 保持兼容。
消息包不含硬件驱动或 SDK；实机部署时需替换为官方完整驱动包。
参数依据、时间戳、内置 IMU 外参和测试方法见 [MID-360 仿真说明](src/simulation/MID360.md)。

## 2. 建图

启动 factory1.world、MID-360 原生接口、better_fastlio2 和键盘控制：

```bash
bash scripts/mapping_mini.sh
```

脚本会等待 IMU 静止初始化及首帧建图输出，再启用键盘控制。初始化时保持车辆静止。
方向键行驶和转向，`B` 切换前进/倒车，空格急停，`Q` 或 `Ctrl+C` 退出并关闭建图仿真。
启动前关闭此前的 Gazebo/LIO-SAM，避免同一 ROS 域中出现重复车辆和 TF 发布者。

默认关闭回环；可用 `bash scripts/mapping_mini.sh loop_closure:=true` 开启。
无界面运行可用 `ros2 launch robot_bringup mapping.launch.py gui:=false use_rviz:=false`。
建图模式采用 `map → odom` 恒等变换，FAST-LIO 发布 `odom → base_link`，轮速 EKF 不发布 TF。
回环可能修正车辆位姿；这一启动入口用于建图，不用于同时执行自主导航。

默认会在 `maps/日期_时间/` 写入会话文件；**关闭程序不会自动保存最终地图**，请退出前调用下面的保存服务。

完成环境覆盖后，在另一个已加载 ROS 环境的终端保存地图。先创建地图目录，例如 `mini`：

```bash
mkdir -p maps/mini
ros2 service call /save_map better_fastlio2/srv/SaveMap \
  "{resolution: 0.2, destination: '$PWD/maps/mini'}"
```

保存结果位于 `maps/mini/`：`GlobalMap.pcd` 是关键帧稠密地图，
`filterGlobalMap.pcd`、`SurfMap.pcd` 是指定分辨率的滤波地图，还会输出轨迹和关键帧位姿。
导航至少需要 `GlobalMap.pcd`；后续 `pcd_to_map.sh` 的使用方式不变。
适配细节、测试和限制见 [MID-360 建图说明](src/mapping/better_fastlio2/MID360_MAPPING.md)。

## 3. 生成 2D 地图

首次使用时编译 PCD 转图工具：

```bash
cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build
cmake --build third_party/pcd2pgm/build -j
```

转换指定地图目录：

```bash
bash scripts/pcd_to_map.sh maps/mini
```

会在同一目录生成 `map.pgm` 和 `map.yaml`。

## 4. 自主导航

本项目使用 LIORF、Smac2D 和 NeuPAN 完成自主导航。

### 4.1 LIORF + Smac + NeuPAN

确认 `maps/mini/` 内已有：

```text
GlobalMap.pcd
map.pgm
map.yaml
```

终端 1 启动 Gazebo、liorf 先验地图定位和 Smac2D：

```bash
bash scripts/nav_liorf_neupan.sh maps/mini
```

终端 2 启动 NeuPAN：

```bash
bash scripts/run_neupan.sh
```

在 `http://localhost:3000/onboard` 驾驶舱中修正机器人位置并设置目标点。导航默认不启动 RViz；如需使用 RViz，可以在直接启动导航 launch 时传入 `use_rviz:=true`。

NeuPAN 导航栈的主要链路为：

```text
/goal_pose
    -> smac_neupan_bridge
    -> Nav2 planner_server + SmacPlanner2D
    -> /plan
    -> NeuPAN
    -> cmd_vel_mux → diff_drive_controller
```

其中 `src/planning/smac_neupan_bridge` 负责接收目标点、调用
`/compute_path_to_pose`、发布 `/plan`（执行路径）、`/plan_path`（预览）和全局路径剩余距离；它不是
Smac 规划器本身，也不负责局部控制。

## 5. RobotPilot 网页

首次使用先安装前端依赖，并按第 1 节编译 ROS 工作区：

```bash
cd third_party/RobotPilot/web
npm ci
cd ../../..
bash scripts/run_robotpilot.sh
```

打开 `http://localhost:3000/`。脚本同时启动前端和 ROS 后端（`127.0.0.1:5050`），按 `Ctrl+C` 一起停止。它默认面向本机仿真；建图和导航仍需分别启动。更多说明见 [RobotPilot README](third_party/RobotPilot/README.md)。

## 脚本速查

| 脚本 | 用途 |
|---|---|
| `mapping_mini.sh` | 启动 factory1.world、FAST-LIO 建图和键盘控制 |
| `pcd_to_map.sh maps/<地图名>` | 将 `GlobalMap.pcd` 转为 `map.pgm`、`map.yaml` |
| `nav_liorf_neupan.sh maps/<地图名>` | 启动仿真导航主体：LIORF 定位和 Smac 规划 |
| `run_neupan.sh` | 在另一个终端启动 NeuPAN 局部规划 |
| `run_robotpilot.sh` | 同时启动 RobotPilot 前端和后端 |

以上脚本均从项目根目录以 `bash scripts/<脚本名>` 运行。

## 单独启动仿真

仅启动 Gazebo：

```bash
ros2 launch simulation gazebo.launch.py
```

仅预览机器人模型：

```bash
ros2 launch simulation display.launch.py
```
