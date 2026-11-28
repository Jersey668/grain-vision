# 视觉模块对接说明

> 接口版本：**1**（2026-11-28）。对应团队工程 `grain_place_ws` 2026-11-24 交接版的 `grain_interfaces`。
> 读者：任务编排、运动规划、整体启动的负责人。

## 1. 一句话

`grain_vision` 包用腕部 RealSense D435i **按原样实现**团队已定义的两个感知服务，用来替换现在读取仿真真值的模拟节点：

| 服务 | 类型 | 替换谁 |
|---|---|---|
| `/perception/detect_pallet` | `grain_interfaces/srv/DetectPallet` | `pallet_perception`（整个节点） |
| `/perception/detect_bags` | `grain_interfaces/srv/DetectBags` | `perception_sim` 的检测部分 |

**不新增、不修改任何消息或服务定义。** 协调器调用方式不变。

## 2. 接入方法

### 2.1 构建

```bash
cd <团队工作区>/src
git clone <本仓库地址> grain_vision
cd ..
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y   # 会装 realsense2_camera、python3-opencv、python3-skimage 等
colcon build --symlink-install --base-paths src
source install/setup.bash
```

`grain_vision` 依赖团队的 `grain_interfaces`（消息）和 `grain_unloading`（复用 `pallet_observation.assess_pallet` 和 `common.parameters`），所以要和团队工程放在同一个工作区里。

### 2.2 启动

```bash
ros2 launch grain_vision vision.launch.py \
  scene_config:=$PWD/src/grain_unloading/config/eight_layers_fast.yaml
```

这会启动 `realsense2_camera`（D435i 官方驱动）和 `vision_node`。`scene_config` 必须和协调器用的是**同一份**场景 YAML。只想启动视觉节点、相机另行启动时加 `camera:=false`。

**同时不能再启动 `pallet_perception`，也不能让 `perception_sim` 提供检测服务**，否则服务重名（见 §6 第 2 条）。

## 3. 服务行为

### 3.1 共同规则

- 所有位姿在 `base_link`；单位米、弧度、千克。
- 时间戳是**深度图的采集时刻**（`header.stamp`），不是应答时刻。
- **到位门控**与模拟节点相同：关节反馈新鲜，六个关节与配置目标之差 < 0.025 rad，速度低于门限（托盘 0.02 rad/s，粮袋 0.025 rad/s）。不满足时 `success=false`，`message` 写明原因。
- 场景参数读团队的场景 YAML（通过 `grain_unloading.common.parameters`，默认值也与团队一致）。视觉自己的参数在本包 `config/vision.yaml`。
- 失败时一律 `success=false` 并给出 `message`；调用方不要使用失败应答里的位姿。

### 3.2 `/perception/detect_pallet`

节点在机械臂停在 `pallet_observation_joint_target` 期间，以约 10 Hz 对每帧深度图测量托盘，生成团队的 `PalletSample`，**用团队的 `assess_pallet()` 判定**（0.8 s 稳定窗口、≥ 5 个样本、整托在作业区内、倾斜 ≤ 0.035 rad、顶面高度容差、静止阈值，全部沿用 YAML 里的同名参数）。服务调用时直接返回当前判定结果，不额外等待。离开托盘观察位时清空样本。

| 应答字段 | 视觉的取值 |
|---|---|
| `success` / `message` | `assess_pallet()` 的结果；测不到托盘时为测量失败原因（如“作业区内没有托盘”“托盘尺寸与配置不符”） |
| `pallet_id` | 视觉跟踪生成（`pallet_0001` 起）。托盘消失或位移超过 0.10 m / 偏航超过 0.2 rad 时换新 ID |
| `pose` | 托盘**上表面中心**，完整姿态（含倾斜）。偏航按托盘外形确定；方托盘有 90° 歧义、矩形托盘有 180° 歧义，取最接近参数 `pallet_reference_yaw` 的那个 |
| `size` | **配置的名义尺寸**（`pallet_size` + `pallet_height`）。实测长宽与名义差超过 `pallet_size_tolerance`（默认 0.06 m）时该帧判失败，不把噪声尺寸交给码垛配方 |
| `loaded_bags` | 空托为 0；有货时按“层数 × 每层袋数”估计（见 §5 第 2 条） |
| `stationary`、`linear_speed`、`angular_speed` | `assess_pallet()` 的结果 |
| `confidence` | `assess_pallet()` 的结果 × 视觉测量置信度 |

样本中的 `present=true`、`secured=true`、`state=READY/LOADING` 由视觉按“测到了托盘”填写，**不代表工位锁定或叉车状态**；协调器仍应像现在一样另外检查 `/pallet/state` 和 `/forklift/state`。

### 3.3 `/perception/detect_bags`

收到请求后：检查 `observation_id` 合法且机械臂在该观察位静止 → 取请求之后到达的若干帧深度图（默认 3 帧，取中值去噪）→ 检测 → 应答。正常耗时约 0.2–0.5 s，留足协调器“采集年龄 < 1 s”的余量。

| 应答字段 | 视觉的取值 |
|---|---|
| `observation.header` | `frame_id=base_link`，`stamp`=所用最后一帧的采集时刻 |
| `Bag.id` | `v<观察位>_<序号>_<编号>`，**只在本次应答内唯一**，跨观测不保持（见 §6 第 3 条） |
| `Bag.pose` | **袋体中心** = 顶面中心沿顶面法向下移半个袋厚；姿态局部 X 沿袋长、Y 沿袋宽、Z 为顶面法向（朝上）。X 取与 `base_link` X 轴夹角较小的方向 |
| `Bag.size` | 长、宽为实测；厚度取配置 `bag_size[2]` |
| `Bag.mass` | 配置 `bag_mass`（视觉不推断重量） |
| `Bag.confidence` | 0–1，综合尺寸吻合、顶面完整度、平面拟合残差 |
| `Bag.visible` | 恒为 `true`：只返回**整袋落在该观察区域矩形内、顶面未被其他袋压住、周围没有大片看不见区域**的袋，与模拟节点语义一致 |
| `success` | 门控通过且算法正常即为 `true`；有效的空视野返回 `true` + 空数组 |

### 3.4 话题

| 话题 | 类型 | 内容 |
|---|---|---|
| `/perception/bags` | `BagArray` | 10 Hz 重发最近一次 `detect_bags` 结果；机械臂离开该观察位后发空数组 |
| `/perception/active_view` | `std_msgs/UInt32` | 最近一次成功检测的观察位编号 |
| `/perception/obstacle_cloud` | `sensor_msgs/PointCloud2` | **新增**：最近一次粮袋观测的车厢点云（`base_link`，约 2 cm 体素），可接 MoveIt 占据栅格（见 §6 第 1 条） |
| `/perception/markers` | `visualization_msgs/MarkerArray` | **新增**：检测框、托盘框，RViz 调试用 |

### 3.5 TF 要求

视觉按深度图时间戳查询 `base_link → <深度光心坐标系>`，需要：

- 机器人侧：`base_link → tool0`（`robot_state_publisher`，现在已有）；
- 相机安装：`tool0 → camera_link`（见 §6 第 7 条；在 URDF 加好之前，可在 `config/vision.yaml` 里设 `publish_camera_tf: true` 和安装位姿，由视觉节点临时发布静态 TF）；
- 相机内部：`camera_link → camera_depth_optical_frame`（`realsense2_camera` 自动发布）。

## 4. 读取的场景参数

视觉读取团队场景 YAML 中的下列参数（名称、含义与团队代码一致）：

`pallet_observation_joint_target`、`observation_joint_targets`、`observation_view_centers`、`observation_view_half_extents`、`pallet_size`、`pallet_height`、`ground_z`、`pallet_zone_center`、`pallet_zone_size`、`pallet_max_tilt`、`pallet_stability_seconds`、`pallet_detection_min_samples`、`pallet_detection_max_age`、`pallet_detection_max_sample_gap`、`pallet_position_tolerance`、`pallet_yaw_tolerance`、`pallet_max_linear_speed`、`pallet_max_angular_speed`、`pallet_height_tolerance`、`bag_size`、`bag_mass`、`truck_top`。

现场实测后请在场景 YAML 里更新 `ground_z`、`truck_top`、托盘与粮袋尺寸、作业区和观察区域；视觉不另存一份。

## 5. 已知限制（第一版）

1. **算法只在合成数据上测过**，还没有用真实 D435i 数据调参。阈值都在 `config/vision.yaml`，会随真实数据更新。
2. **满托计数**：`loaded_bags` = 每层袋数 ×（层数 − 1）+ 顶层袋数，层数由垛高除以袋厚得到。软袋压实后层高不均，计数可能差 1–2 袋。
3. **粮袋分割**是几何方法（高度图 + 接缝凹陷 + 按高度的分水岭），适合袋间有可见接缝的情况；紧贴无缝、严重交叠时可能把两袋判成一块。这类区域按“不确定”处理，**不返回为候选**（宁可漏检，不误报）。后续视真实数据决定是否加实例分割网络。
4. **只看顶面**：袋厚取配置值；侧面和下层不可见。被压住、只露出一小条的袋子可能连区域都分不出来，它们不会被返回，但点云仍在 `obstacle_cloud` 里。
5. **还没有在 Ubuntu / 真实相机上运行过**，第一次联调按 `docs/hw_tests/01_desk_test.md` 做。

## 6. 需要团队配合的改动

这些改动在团队代码里，视觉不会去改。按影响排序：

| # | 问题 | 现状 | 建议 |
|---|---|---|---|
| 1 | **碰撞场景来源** | 协调器每轮从 `/simulation/remaining_stock` 读车上**全部**剩余袋（含看不见的）建碰撞盒，并做库存守恒核对 | 实机没有这份清单。建议实机模式下改用视觉的 `/perception/obstacle_cloud` 接 MoveIt 占据栅格（Occupancy Map Updater），库存守恒核对只在仿真模式保留 |
| 2 | **服务重名** | 视觉与 `pallet_perception`、`perception_sim` 提供同名服务和话题 | `demo.launch.py` 加 `perception:=sim/real` 开关；`perception_sim` 拆成“模拟世界状态”（`remaining_stock`、`update_bag`、计数、标记）和“模拟检测”两部分，实机只启用前者或都不启用 |
| 3 | **粮袋 ID** | 模拟中 ID 从开机固定；协调器用它调 `/simulation/update_bag` | 实机 ID 只在单次观测内有效；`update_bag` 只在仿真模式调用 |
| 4 | **倾斜粮袋** | 抓取规划只接受倾斜 ≤ 1° 的袋 | 卡车上随机摆放，倾斜袋会很常见。视觉如实给出完整姿态；需要规划侧决定放宽门限、换抓取方式，还是跳过倾斜袋（跳过的话，可能出现“看得见但没得抓”的区域） |
| 5 | **满托计数** | 复核时要求 `loaded_bags` **严格等于**已放数 | 建议改为允许 ±1 袋或只核对层数（§5 第 2 条） |
| 6 | **工位状态** | `PalletState` 的 `present/secured/state` 来自叉车模拟 | 视觉只给测量位姿；工位锁定、叉车在区外仍由工位 / 叉车侧提供 |
| 7 | **相机进机器人模型** | URDF 里没有相机 | 用 RealSense 官方 `realsense2_description` 的 D435i 宏挂到 `tool0`，安装位姿取手眼标定结果；MoveIt 同时得到相机和支架的碰撞体。加好之后视觉不再发布相机静态 TF |
| 8 | **观察位重定** | 现有观察位是在没有相机的仿真里定的 | 初步估算：现有观察位相机离最高袋顶约 0.25 m，只能看到约 0.5 × 0.3 m；看全一个 1.14 × 0.52 m 的观察区域，相机需离袋顶 ≥ 0.6 m（只用深度）到 0.83 m（同时用彩色），精度上不宜超过 1.5 m。需要抬高观察位，抬不到时把观察区域切小、增加观察位 |
| 9 | **托盘静止门限** | `pallet_position_tolerance` 0.005 m、`pallet_yaw_tolerance` 0.01 rad（按无噪声的仿真真值定的） | 合成数据上视觉测量的帧间抖动约 1.5 mm / 0.005 rad，能过；真实 D435i 噪声更大，可能出现“托盘不够静止”。先用真实数据测抖动，必要时把这两个值放宽到约 0.01 m / 0.02 rad |

## 7. 版本记录

| 版本 | 日期 | 内容 |
|---|---|---|
| 1 | 2026-11-28 | 首版：两个服务按团队接口原样实现；新增 `obstacle_cloud`、`markers` 两个话题；列出 9 条待配合改动 |
