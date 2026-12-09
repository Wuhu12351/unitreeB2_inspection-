# unitreeB2_inspection

基于 Unitree B2 四足机器人的智能巡检平台 —— 机器人端边缘计算节点（ROS 2）

## 项目简介

本项目是部署在 Unitree B2 四足机器人上的巡检系统边缘端核心节点。它作为**机器人与云端巡检平台之间的通信枢纽**，通过**类 MQTT 的发布/订阅消息模型**与云平台保持长连接，接收云端下发的建图、定位、多点导航、手动遥控等指令，驱动机器人端 SLAM / Nav2 / 运动控制等 ROS 2 子系统执行任务，并将机器人位姿、里程、电量、传感器数据、故障信息等实时上报云端。

整套系统已在真实机器人上落地运行，支持「无地图先建图 → 重定位 → 多目标点巡检导航 → 一键返航/回充」的完整巡检业务闭环。

## 系统架构

```
┌─────────────────┐   发布/订阅式 JSON 消息协议    ┌──────────────────────────┐
│   云端巡检平台    │ ◄═══════ TCP 长连接 ═══════► │  web_node（本节点, C++）   │
│  (Web / 调度后台) │   path 路由 · 心跳 · 自动重连  │  libhv + nlohmann_json    │
└─────────────────┘                              └────────────┬─────────────┘
                                                              │ ROS 2 (Topic / Service / Action)
        ┌───────────────────┬───────────────────┬────────────┼────────────┬────────────────┐
        ▼                   ▼                   ▼            ▼            ▼                ▼
  ┌───────────┐      ┌────────────┐      ┌───────────┐ ┌──────────┐ ┌───────────┐   ┌────────────┐
  │ SLAM 建图  │      │ 定位/重定位 │      │ Nav2 导航 │ │ 底盘驱动  │ │ 激光雷达   │   │ 超声波传感  │
  │ gmapping  │      │ na_localize│      │ navigate_ │ │ unitree_ │ │ lslidar   │   │ (独立TCP通道)│
  └───────────┘      └────────────┘      │ to_pose   │ │ driver   │ │ + IMU/RTK │   └────────────┘
                                          └───────────┘ └──────────┘ └───────────┘
```

- **上行链路**：机器人状态心跳（5s）、实时点云/栅格地图/全局路径、建图与导航节点状态、目标点到达、任务完成、故障上报/解除。
- **下行链路**：建图启停、地图下载与切换、重定位点下发、多点导航任务、导航启停/暂停/继续、手动遥控、模式切换、最大速度设置、一键返航、回充。
- **本地链路**：通过 ROS 2 Topic / Service / Action 与 SLAM、定位、Nav2、底盘驱动等节点协同，并按业务场景对算法节点做生命周期管理（launch / pkill）。

## 核心功能

| 功能 | 说明 |
| --- | --- |
| 远程建图 | 云端下发 `slam_start` / `slam_stop`，自动启停建图节点，建图产物（PGM/YAML/PCD/位姿）通过 HTTP 上传云端 |
| 地图管理 | 多机器人（SN）× 多地图（mapId）本地存储结构，支持云端下载、切换、编辑地图，`manager.json` 持久化当前地图 |
| 远程重定位 | 接收云端初始位姿，调用定位服务完成重定位并回传成功/失败状态 |
| 多点巡检导航 | `multi_goal` 接收目标点数组（位置/朝向/单点超时），经 Nav2 Action 逐点导航，超时自动跳到下一点，任务持久化到 `navigation_task.json` |
| 导航控制 | 启动 / 停止 / 暂停 / 继续 / 一键返航 / 回充 |
| 手动遥控 | 云端遥杆指令转 `/cmd_vel_key`，并支持 Unitree 运动 API（站立、趴下等）与遥控器按键模拟 |
| 模式切换 | manual / auto / idle 模式切换，联动最大速度设置 |
| 实时数据上传 | 激光点云经 VoxelGrid 降采样后上传文件服务器并推送 URL；实时栅格地图、全局规划路径同步上云 |
| 状态心跳 | 每 5 秒上报位姿、速度、姿态角、里程、模式、SLAM/导航状态、活跃故障列表 |
| 故障管理 | 36 种故障码、三级故障等级、事件队列、文件持久化、自动上报/解除（详见下文） |
| 传感器健康监测 | 200ms 周期检测相机 / 激光雷达（丢帧阈值）/ GPS-RTK / IMU / 电池状态，异常自动生成故障 |
| 节点生命周期管理 | 按业务场景对建图、定位、导航、栅格图等算法节点进行 launch 启动与 pkill 停止 |
| 断线重连 | TCP 自动重连（指数退避 1s~10s），心跳保活 |

## 通信协议（类 MQTT 发布/订阅模型）

设备与云端之间采用与 MQTT 相同的**发布/订阅消息模型**：每条消息为 JSON 报文，通过 `path` 字段标识「主题」，收到消息后按 `path` 路由到对应的处理函数（Handler 注册表）。传输层基于 TCP 长连接实现，支持心跳保活与断线自动重连；协议层与传输层解耦，可平滑迁移至标准 MQTT Broker。

连接建立后设备首先发送注册报文：

```json
{ "path": "connect", "cid": "<设备SN>", "intvl": 60 }
```

### 下行指令（云端 → 机器人）

| path | 功能 |
| --- | --- |
| `slam_start` / `slam_stop` | 开始 / 结束建图 |
| `download_fusion_map` | 下载融合地图 |
| `relocate_pose` | 下发重定位初始位姿 |
| `multi_goal` | 下发多点导航任务（mapId / planId / targetPoints：position + orientation + timeout） |
| `navigation_start` / `navigation_stop` | 启动 / 停止导航 |
| `navigation_pause` / `navigation_continue` | 暂停 / 继续导航 |
| `set_current_map` / `get_current_map` / `edit_current_map` | 设置 / 查询 / 编辑当前地图 |
| `set_nrtk` / `get_nrtk` | 设置 / 查询网络 RTK 融合开关 |
| `set_max_speed` | 设置最大速度 |
| `set_robot_mode` | 模式切换（manual / auto / idle） |
| `manual_control` | 手动遥控（线速度 / 角速度 / 运动 API） |
| `robot_recharge` | 回充 |
| `one_click_return_navigation` | 一键返航 |

### 上行报文（机器人 → 云端）

| path | 功能 |
| --- | --- |
| `connect` | 连接注册（设备 SN + 心跳间隔） |
| `robot_status` | 状态心跳：位姿 / 速度 / 姿态 / 里程 / 模式 / slamStatus / navStatus / faultArray |
| `upload_maps` | 建图产物上传完成通知（pcd / pgm / yaml / txt / path URL） |
| `upload_mapping_status` / `upload_mapping_gridmap_status` | 建图节点 / 栅格地图状态 |
| `upload_location_node_status` / `upload_navigation_status` | 定位节点 / 导航节点状态 |
| `relocalize_status` / `localize_status` | 重定位 / 定位状态 |
| `rtk_fusion_status` | RTK 融合状态 |
| `goal_reached` | 单个目标点到达 |
| `task_completed` | 全部导航任务完成 |
| `upload_path` | 全局规划路径上传 |
| `upload_realtime_point_cloud` / `upload_realtime_map` | 实时点云 / 实时栅格地图（HTTP 上传后推送下载 URL） |
| `fault_report` / `fault_release` | 故障上报 / 故障解除 |

## 故障管理子系统（设计亮点）

故障管理是本项目中较完整的一个子系统，覆盖「检测 → 建模 → 上报 → 持久化 → 恢复」全链路：

- **故障建模**：36 种故障码（F001~F036），每个故障码映射故障等级（轻微 / 严重 / 致命）、所属模块（感知 / 建图定位 / 规划 / 底层硬件等）、具体错误类型与中文故障名称，通过静态映射表集中管理（`robot_status.h`）。
- **事件驱动**：各检测线程调用 `raiseFault` / `clearFault` 产生故障事件，进入待发送队列；由 500ms 定时器统一消费并发送 `fault_report` / `fault_release` 上行报文，检测与上报解耦。
- **线程安全**：故障事件队列使用 `std::mutex` 保护，消费时通过 `vector::swap` 原子性地取走全部事件，锁持有时间最短。
- **故障持久化**：活跃故障实时写入本地文件（CSV：`faultCode,faultId,first_ts`），解除时精确删除对应记录；节点重启后自动从文件恢复未解除的活跃故障，避免故障状态丢失。
- **健康检测**：200ms 周期巡检相机、激光雷达（丢帧阈值判定）、GPS/RTK、IMU、电池等传感器数据流，结合 AMCL 协方差评估定位质量。

故障管理模块核心代码：

![RobotFault 数据结构](web_ros/web_ros/image/01.png)
![FaultEvent 故障事件](web_ros/web_ros/image/02.png)
![故障事件队列原子消费](web_ros/web_ros/image/03.png)
![线程安全的队列操作](web_ros/web_ros/image/04.png)
![故障列表 JSON 序列化上报](web_ros/web_ros/image/05.png)
![启动时从持久化文件恢复故障](web_ros/web_ros/image/06.png)
![定时消费故障事件并上报](web_ros/web_ros/image/07.png)

## 项目结构

```
web_ros/web_ros/
├── keyframe_msgs/                # 自定义 ROS 2 消息包
│   ├── msg/                      # KeyFrame / KeyFramePose(Array) / JoystickState / KeyState
│   │                             # VehicleControlFlags / VehicleDiagnostic / VehicleMotion
│   └── srv/Locate.srv            # 重定位服务定义
│
└── web/                          # 主功能包（边缘通信节点）
    ├── src/
    │   ├── web_node.cpp          # 主入口：配置加载、10Hz 主循环、心跳与导航超时检查
    │   ├── tcpsocket_client.h    # 核心：TCP 长连接 + JSON 消息路由 + 全部业务逻辑（单例）
    │   ├── ultrasonic_tcp_client.h  # 超声波传感器独立 TCP 通道（可选启用）
    │   ├── map_server.h          # MapManager：多机多图管理、manager.json 持久化、地图文件分发
    │   ├── fault_manager.h       # 故障管理：触发 / 解除 / 事件队列 / 重启恢复
    │   ├── fault_persistence.h   # 故障持久化：CSV 追加写入、按 faultId 删除
    │   ├── robot_status.h        # 36 种故障码定义及等级 / 模块 / 类型映射表
    │   ├── device_identifier.h   # 设备唯一标识：硬件指纹哈希（Windows / Linux / ARM 跨平台）
    │   ├── file_update.h         # 文件上传（HTTP multipart）
    │   ├── file_download.h       # 文件下载（HTTP 同步）
    │   └── common.h              # 全局路径与服务器地址配置
    ├── config/
    │   ├── params.yaml           # 节点配置：云平台地址 / 端口 / SN / 区域 ID
    │   ├── tcp.yaml              # 云平台 TCP 接入地址
    │   ├── config.yaml           # 前后摄像头 RTSP 地址
    │   ├── pkg.yaml              # 各算法包路径 / 节点名 / launch 文件（节点生命周期管理依据）
    │   └── ultrasonic_tcp.yaml   # 超声波传感器接入地址
    ├── launch/web_launch.py      # ROS 2 launch 文件
    ├── maps/                     # 本地地图库：<SN>/<mapId>/{map.pgm, map.yaml, cloud_map.pcd, pose.txt}
    │   └── manager.json          # 当前地图与全量地图索引
    ├── database/robot_error.txt  # 活跃故障持久化文件
    └── image/                    # 核心代码截图
```

## ROS 2 接口

**发布（Publishers）**

| Topic | 类型 | 用途 |
| --- | --- | --- |
| `/cmd_vel_key` | `geometry_msgs/Twist` | 手动遥控速度 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | 导航目标点 |
| `/web_loc_goal_pose` | `geometry_msgs/PoseStamped` | 重定位初始位姿 |
| `/conversion` | `std_msgs/Int32` | 模式切换 |
| `/set_max_speed` | `std_msgs/Float32` | 最大速度 |
| `/wirelesscontroller` | `unitree_go/WirelessController` | 遥控器按键模拟 |
| `/api/sport/request` | `unitree_api/Request` | Unitree 运动 API（站立 1002 / 趴下 1005） |

**订阅（Subscriptions）**

| Topic | 类型 | 用途 |
| --- | --- | --- |
| `/odom` | `nav_msgs/Odometry` | 里程计 |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 定位位姿与协方差（定位质量评估） |
| `/map` | `nav_msgs/OccupancyGrid` | 栅格地图（实时上传云端） |
| `/plan` | `nav_msgs/Path` | 全局规划路径（实时上传云端） |
| `/c16/lslidar_point_cloud` | `sensor_msgs/PointCloud2` | 激光点云（降采样上传 + 丢帧检测） |
| `/unitree_camera/front/image_raw` | `sensor_msgs/Image` | 前置相机 |
| `gps/fix` | `sensor_msgs/NavSatFix` | GPS/RTK |
| `/imu/data` | `sensor_msgs/Imu` | IMU |
| `battery_state` | `sensor_msgs/BatteryState` | 电池状态 |
| `/Relocal_flag`、`/Local_flag`、`/GPS_add_flag` | `std_msgs/Bool` | 重定位 / 定位 / RTK 融合状态 |
| `/stop` | `std_msgs/Int8` | 到达目标点 |
| `/task_completed` | `std_msgs/Bool` | 全部导航任务完成 |
| `/mapping_node_ready`、`/localization_node_ready`、`/topogrid_node_ready`、`/navigation_node_ready` | `std_msgs/Bool` | 各算法节点就绪状态 |

**Action / Service 客户端**

- `navigate_to_pose`（`nav2_msgs/action/NavigateToPose`）：导航 Action，含 goal response / feedback / result 全套回调
- `sc_initial_pose`（`nav2_msgs/srv/Locate`）：重定位服务

## 技术栈

- **机器人中间件**：ROS 2（rclcpp / rclcpp_action），Nav2（Action Client、Costmap2D）
- **网络通信**：libhv（TCP 长连接 / HTTP Client），自定义 JSON 应用层协议（nlohmann_json）
- **点云处理**：PCL（VoxelGrid 体素降采样）、pcl_conversions
- **其他**：yaml-cpp（配置）、tf2（位姿变换）、Boost.UUID（故障 ID）、spdlog（日志）、C++17 文件系统

## 关键设计要点

1. **消息路由注册表**：`std::unordered_map<std::string, MsgHandler>` 将 `path` 主题映射到处理 Lambda，新增指令只需注册一个 Handler，符合开闭原则。
2. **单例模式**：通信客户端、地图管理器、设备标识均为单例，全局状态（SN / mapId / planId / taskId）集中管理。
3. **任务持久化与断点执行**：多点导航任务落盘 `navigation_task.json`，单点超时看门狗自动切换到下一目标点，保证巡检任务不中断。
4. **带宽优化**：点云先经 VoxelGrid 降采样、写 PCD 后走 HTTP 文件服务器传输，信令通道只传 URL，避免大流量阻塞控制指令。
5. **跨平台设备指纹**：采集主板 / BIOS / CPU 序列号（Windows wmic、Linux DMI、ARM device-tree）哈希生成设备唯一 ID，用于云端设备识别。
6. **优雅降级与容错**：主循环 try-catch 隔离单次异常，TCP 指数退避自动重连，算法节点按场景启停互斥（建图与导航不共存）。

## 构建与运行

部署环境：机器人端 Linux（Unitree B2  onboard PC），ROS 2，工作空间 `~/web_ws`

```bash
cd ~/web_ws
colcon build --packages-select keyframe_msgs
colcon build --packages-select web
source install/setup.bash
ros2 launch web web_launch.py
```

## 配置说明

| 配置文件 | 说明 |
| --- | --- |
| `config/params.yaml` | 云平台 WebSocket 展示地址、端口、设备 SN、区域 ID |
| `config/tcp.yaml` | 云平台 TCP 服务器 IP / 端口 |
| `config/config.yaml` | 前 / 后摄像头 RTSP 流地址 |
| `config/pkg.yaml` | 各算法包（RTK / 底盘 / 激光雷达 / 建图 / 定位 / 导航）的工作空间路径、节点列表、launch 文件，节点生命周期管理的依据 |
| `config/ultrasonic_tcp.yaml` | 超声波传感器 TCP 接入地址 |

> 注：`src/common.h` 中的地图目录、算法产物目录、文件服务器地址等路径需按实际部署环境调整。
