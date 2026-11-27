# 成品粮卸车码垛 · 视觉模块规划

> 状态：v0.2（2026-11-27）。已按第一轮回答修订，剩余问题见 §9。
> 仓库名 `grain-vision` 为暂定名。

## 0. 已确认的前提

| 问题 | 结论 | 对规划的影响 |
|---|---|---|
| 相机 | 型号待定，装在机械臂腕部（眼在手上） | 做眼在手上的手眼标定；相机接入先抽象，型号定了再接 |
| 仿真 | 团队用 ROS 2 自带的 RViz2 | RViz2 只是显示工具，不能模拟相机，见 §7 |
| 卡车 | 停靠位置固定 | 不做车厢定位；观察点和车厢区域写死在配置里 |
| 其他模块 | ROS 2 / MoveIt | 视觉对外提供 ROS 2 接口（服务 + 话题）；核心算法库仍不依赖 ROS |
| 选择目标粮袋、计算抓取位姿 | 不归视觉 | 视觉只输出粮袋几何信息，不做抓取位姿 |

## 1. 范围

负责人给视觉模块的定位是“观察托盘，观察粮袋”。本仓库**只做视觉**，任务编排、运动规划、UR12e 驱动、夹爪、抓取位姿、码垛位姿都由其他人负责。

| 在范围内 | 不在范围内（别人负责，只需对接） |
|---|---|
| 相机接入（真机 / 仿真 / 回放） | 状态机与流程编排 |
| 相机内参、手眼标定 | 选择目标粮袋、计算抓取位姿 |
| 托盘检测：有无、位姿、是否空载、是否静止 | 关节求解、轨迹规划、碰撞场景维护 |
| 粮袋检测：可搬运粮袋的顶面位姿、尺寸、是否被压、侧向间隙 | UR12e 运动控制、夹爪控制 |
| 给碰撞场景用的障碍物点云 | 码垛位姿计算（2 横 + 3 竖，相邻层换侧）与计数 |
| 满载复核（码完 40 袋后） | |
| ROS 2 接口包、RViz2 调试显示 | |

不使用具身模型。默认方案是**几何为主的传统视觉**（深度点云 + 已知尺寸）；如果真机数据证明几何方法分不开紧贴的粮袋，再加一个实例分割小网络做补充（§5.3，需负责人同意）。

## 2. 流程图节点与视觉接口的对应

| 流程图节点 | 谁做 | 视觉提供什么 |
|---|---|---|
| 机械臂位于托盘观察点 → 作业区内是否有空载、基本静止的托盘？ | 编排调用视觉 | 服务 `observe_pallet` → `status == READY` 即“是” |
| 等待并继续检测 | 编排 | 重复调用；视觉返回 `MOVING / OCCUPIED / NOT_FOUND` 等原因 |
| 锁定托盘位姿（建立碰撞场景） | 编排 / 规划 | 托盘位姿 + 尺寸 |
| 移动到第一个粮袋观察点 / 切换到下一个观察点 | 编排 | 服务 `get_observation_points` 给出观察点列表（来自视觉配置） |
| 观察当前区域 → 当前区域是否有可搬运粮袋？ | 视觉 | 服务 `observe_bags(region_id)` → 候选列表非空即“是” |
| 选择目标粮袋，计算抓取位姿 | 规划 | 使用视觉给出的粮袋候选 |
| 更新碰撞场景 | 规划 | 话题 `obstacle_cloud`（PointCloud2，可直接接 MoveIt 的 octomap） |
| 根据已放袋数确定码放位姿 | 码垛模块 | 托盘位姿 + §4 的托盘坐标系约定 |
| 放置并释放 → 确认放置成功 | 待确认（暂按夹爪传感器） | 可选：后期提供放置复核 |
| 返回托盘观察点 → 复核托盘位姿与满载状态 | 视觉 | 服务 `check_full_stack` |

## 3. 总体架构

```mermaid
flowchart LR
  subgraph others[其他人负责 · ROS 2 / MoveIt]
    ORCH[任务编排]
    MOVEIT[MoveIt 规划 / 碰撞场景]
    STACK[码垛位姿计算]
    DRV[UR ROS 2 驱动]
  end
  subgraph cam[相机]
    CAMDRV[厂商官方 ROS 2 驱动]
  end
  subgraph vision[视觉模块 grain-vision]
    NODE[grain_vision_ros 节点]
    CORE[grain_vision 核心库<br/>不依赖 ROS]
  end
  ORCH -- "服务调用" --> NODE
  NODE -- "托盘 / 粮袋结果" --> ORCH
  NODE -- "obstacle_cloud" --> MOVEIT
  CAMDRV -- "彩色 + 对齐深度 + 内参" --> NODE
  DRV -- "TF: base_link → tool0" --> NODE
  NODE -- "静态 TF: tool0 → 相机（手眼）" --> MOVEIT
  NODE --> CORE
  ORCH --> STACK
  ORCH --> MOVEIT --> DRV
```

分两层：

- **`grain_vision` 核心库**：纯 Python（numpy / OpenCV / Open3D），输入“图像 + 内参 + 相机位姿”，输出结果。不依赖 ROS，Windows 上能直接开发和测试。
- **`grain_vision_ros` 节点**：薄包装。订阅相机话题、从 TF 查机械臂法兰位姿、调用核心库、以 ROS 2 服务返回结果，并发布障碍点云和 RViz2 调试标记。另有 `grain_vision_interfaces` 包定义消息和服务。

设计原则：

1. **先接口，后算法。** 第一个里程碑就交付消息 / 服务定义 + 返回假结果的节点，别人马上能对接。
2. **相机走厂商官方 ROS 2 驱动。** 不自己写相机驱动；真机、Gazebo、rosbag 回放发出的是同一套话题，节点不用区分。
3. **每次观测都可回放。** Ubuntu 上用 `ros2 bag record` 录；Windows 上用纯 Python 的 `rosbags` 库直接读 bag，不装 ROS 也能复现、调参、做回归测试。
4. **能量化就量化。** 合成数据带真值，算法改动用指标说话。

## 4. 坐标系与单位约定（写进 INTERFACE.md，作为与其他人的契约）

- 单位：米、弧度；ROS 消息里的时间用 `header.stamp`。
- **输出坐标系 = MoveIt 的规划坐标系**，可配置，默认 `base_link`。所有位姿消息都带 `header.frame_id`。
  - 注意：UR 的 ROS 描述里 `base_link` 和 `base` 绕 z 轴相差 180°，必须和规划侧用同一个。
- 法兰：`tool0`。节点按图像时间戳从 TF 查 `base_link → tool0`，**机械臂在观察点必须静止**。夹爪的 TCP 偏移与视觉无关，换夹爪不影响手眼标定。
- 相机：手眼标定结果以静态 TF `tool0 → 相机根坐标系` 发布，相机内部各光心坐标系由厂商驱动发布。
- `pallet`：原点在托盘上表面中心；z 竖直向上；x 沿托盘长边，取远离机器人基座的方向；y = z × x。码垛模块在这个坐标系里算 2 横 + 3 竖的放置位。
- `bag`：原点在粮袋顶面中心；z 为顶面法向（朝上）；x 沿粮袋长轴，取与输出坐标系 x 轴点积为正的方向（规划侧可按需要翻转 180°）。

## 5. 功能设计

### 5.1 托盘观察 `observe_pallet`

机械臂停在托盘观察点后调用。节点在约 1 s 内取 N 帧（默认 5）。

算法（纯几何，不依赖托盘颜色）：

1. 深度图 → 点云 → 转到输出坐标系，裁剪到配置里的托盘作业区。
2. 地面：用配置的地面高度做先验，RANSAC 拟合确认。
3. 取托盘面高度带内的点，投影成俯视占据栅格（约 5 mm/格），闭运算补上铺板缝隙，取最大轮廓 → 最小外接矩形 → 中心、朝向、长宽。
4. 与托盘规格比对，尺寸不符 → `NOT_FOUND` 或 `OCCLUDED`。
5. 空载判断：托盘投影内缩 30 mm 的区域里，高于托盘面 30 mm 的点超过阈值 → `OCCUPIED`，并报告 `load_height`。
6. 静止判断：N 帧之间、以及与上一次调用相比，位移 < 10 mm 且转角 < 1° 才算静止；否则 `MOVING`（叉车还在动或刚放下）。
7. 朝向 180° 歧义按 §4 的约定消除。

### 5.2 粮袋观察 `observe_bags`

机械臂停在某个粮袋观察点后调用，参数是该观察点对应的 `region_id`。

几何基线算法：

1. 取 1–3 帧，深度做时域中值去噪；点云转到输出坐标系，裁剪到该区域。
2. 生成俯视高度图（每格取最高点）。斜视造成的遮挡阴影标为“未知”，不当作空位。
3. 单袋分割：粮袋是“枕头形”，中间高、接缝处低。平滑高度图后以局部极大值为种子做分水岭，再结合法向变化（接缝处曲率大）和彩色图里的接缝暗线修正。
4. 用粮袋尺寸先验修正：面积约为 2 袋的区域按长轴拆分，过小的碎片丢弃。
5. 每块：RANSAC 拟合顶面得法向；最小外接矩形得中心、朝向、长宽。
6. 判断是否被压：顶面是否被相邻更高的袋子盖住（邻域高度检查）；同时算出四个方向的侧向间隙，供规划判断夹爪能否下去。
7. 默认按“先高后低、同高先近后远”排序输出（仅供参考，最终选哪袋由规划决定）。
8. 同时发布下采样障碍点云，供规划更新碰撞场景。

视觉**不输出抓取位姿**，只输出粮袋几何；夹爪定型后，由规划根据这些几何信息算抓取位姿。

### 5.3 可选升级：实例分割网络

粮袋同色、紧贴、印刷图案多，纯几何在“没有缝”的情况下可能把两袋分成一块。若真机数据证明如此：

- 用 RGB（或 RGB + 深度）训练实例分割小网络，只负责分出每一袋的掩码，位姿仍由深度几何计算。
- 训练数据：合成 / 仿真图像自动出真值 + 少量真机人工标注。
- 许可证：Ultralytics YOLO 是 AGPL-3.0，若项目商用需选 Apache / MIT 许可的实现或购买授权。
- 需确认工控机是否有 GPU。

这属于感知网络，不是具身模型，但仍建议先征得负责人同意。

### 5.4 满载复核 `check_full_stack`

在托盘观察点观察码好的垛：垛顶高度 ≈ 托盘面 + 8 × 袋高（容差内）、顶层可见 5 袋、外伸不超出托盘边缘、无明显倾斜。返回是否合格、垛高、估计层数、顶层袋数、最大外伸、最大倾角。

### 5.5 标定

- 内参：用厂商驱动发布的出厂内参，棋盘格复核。
- 手眼（眼在手上）：ChArUco 标定板固定放置，机械臂换 15–25 个姿态拍照，同时从 TF 读 `base_link → tool0`；`cv2.calibrateHandEye` 求解（Tsai / Park 对比），“戳点”验证，目标误差 ≤ 3 mm。结果写入配置并以静态 TF 发布。
- 工作区：托盘作业区、各观察点对应的车厢区域、地面高度，写入配置文件（卡车位置固定，标一次即可）。

## 6. 接口草案

### 6.1 ROS 2 服务与话题（对其他模块）

由 `grain_vision_interfaces` 包定义（字段可能随讨论微调）：

| 名称 | 类型 | 请求 | 响应 / 内容 |
|---|---|---|---|
| `~/observe_pallet` | 服务 | `n_frames` | `PalletObservation` |
| `~/observe_bags` | 服务 | `region_id` | `BagObservation` |
| `~/check_full_stack` | 服务 | 托盘位姿、`expected_layers`（默认 8） | `StackCheck` |
| `~/get_observation_points` | 服务 | — | `ObservationPoint[]`：id、建议的 `tool0` 位姿、对应区域 |
| `~/obstacle_cloud` | 话题 | — | `sensor_msgs/PointCloud2`，最近一次观测的障碍点云 |
| `~/markers` | 话题 | — | `visualization_msgs/MarkerArray`，在 RViz2 里显示托盘框、粮袋框和坐标轴 |
| `tool0 → 相机` | 静态 TF | — | 手眼标定结果 |

主要消息：

```
# PalletObservation.msg
uint8 READY=0
uint8 NOT_FOUND=1
uint8 OCCUPIED=2
uint8 MOVING=3
uint8 OCCLUDED=4
uint8 ERROR=5
uint8 status
string message                        # 人可读的原因
geometry_msgs/PoseStamped pose        # pallet 坐标系，见 §4
geometry_msgs/Vector3 size            # 长、宽、高 (m)
float64 load_height                   # 托盘面以上最高点 (m)，空载约 0
float64 confidence
string debug_id                       # 对应的调试记录，可回放

# BagCandidate.msg
geometry_msgs/Pose pose               # bag 坐标系，见 §4
geometry_msgs/Vector3 size            # 估计长、宽、高 (m)
float64 top_z
bool exposed                          # 顶面未被压住
float64[4] side_clearance             # +x, -x, +y, -y 方向间隙 (m)
float64 confidence

# BagObservation.msg
uint8 OK=0
uint8 NO_BAGS=1
uint8 OCCLUDED=2
uint8 ERROR=3
std_msgs/Header header                # frame_id = 输出坐标系
uint8 status
string message
string region_id
BagCandidate[] candidates             # 默认排序：先高后低、同高先近后远
string debug_id
```

### 6.2 核心库 Python 接口（对节点和离线工具）

```python
class VisionCore:
    def __init__(self, config: dict): ...
    def observe_pallet(self, frames: list[RGBDFrame], T_out_cam: np.ndarray,
                       prev: PalletObservation | None = None) -> PalletObservation: ...
    def observe_bags(self, frames: list[RGBDFrame], T_out_cam: np.ndarray,
                     region_id: str) -> BagObservation: ...
    def check_full_stack(self, frames: list[RGBDFrame], T_out_cam: np.ndarray,
                         pallet: PalletObservation, expected_layers: int = 8) -> StackCheck: ...
```

`RGBDFrame` = 彩色图 + 对齐到彩色的深度图 + 内参 + 时间戳。核心库的结果类型与 ROS 消息一一对应，节点里只做转换。

### 6.3 给集成方的替身

- **假结果模式**：节点用参数切换，按配置返回合理的托盘 / 粮袋结果，不需要相机。M0 就交付，团队能在现有 RViz2 仿真里先把流程跑通。
- **真值模式**：从团队仿真里读托盘 / 粮袋的真实位姿，按同样的消息格式返回。需要知道仿真里这些物体是怎么发布的（见 §9）。

## 7. 仿真与数据

**RViz2 只是显示工具，不模拟传感器**，所以在团队现有的 RViz2 仿真里拿不到腕部相机的彩色图和深度图。要在仿真里产生相机数据，常见做法是用 Gazebo 在腕部挂一个 RGB-D 传感器，再用 `ros_gz_bridge` 把图像和点云转成 ROS 2 话题。UR 官方有 `ur_simulation_gz` 包，支持 Humble，带 MoveIt 启动文件。

视觉模块的仿真策略：

| 数据源 | 用途 | 真值 | 何时 |
|---|---|---|---|
| 合成场景生成器（我们自己写，纯 Python） | 算法开发、单元测试、指标评估；Windows 上就能跑 | 有，精确 | M1 起 |
| 团队 RViz2 仿真 + 假结果 / 真值模式 | 让编排和规划在没有视觉算法时先联调 | 有 | M0 起 |
| Gazebo + 腕部 RGB-D 传感器（可选） | 端到端“相机 → 视觉 → 规划”联调 | 有 | M4 前后，需团队同意 |
| 真机 rosbag 录制（Ubuntu） | 调参、回归测试、最终验收 | 少量人工标注 | 相机到货后 |

Gazebo 是可选项：仿真深度图干净、没有真实噪声，对算法调参的帮助有限；它主要价值在于让整条链路在仿真里闭环。是否值得搭，等团队需求明确再定。

建议验收指标（需按夹爪容差和负责人商定）：

| 项目 | 建议值 |
|---|---|
| 托盘位置误差 / 朝向误差 | ≤ 10 mm / ≤ 1° |
| 空载 / 非空载判断 | 测试集上 100% 正确 |
| 顶层粮袋检出率 | ≥ 95% |
| 被压住的袋子误报为可搬运 | 0 |
| 粮袋顶面中心误差 / 朝向误差 / 法向误差 | ≤ 15 mm / ≤ 3° / ≤ 3° |
| 单次观测耗时（含取图） | ≤ 1 s（CPU，几何方案） |
| 手眼标定误差 | ≤ 3 mm |

## 8. 里程碑

| 阶段 | 交付物 | 完成标准 |
|---|---|---|
| **M0 仓库与接口** | 仓库骨架、`AGENTS.md`、`INTERFACE.md`、`grain_vision_interfaces`（消息 / 服务）、假结果模式的节点 | 负责人确认接口；团队在 RViz2 仿真里能调用并拿到假结果 |
| **M1 数据管线** | 核心库数据类型、合成场景生成器、rosbag 读取、评估脚本 | 合成场景一键出指标报告 |
| **M2 托盘观察** | `observe_pallet` 几何实现 | 合成数据达到 §7 指标 |
| **M3 粮袋观察** | `observe_bags` 几何基线、障碍点云、`check_full_stack` | 合成数据达到 §7 指标 |
| **M4 真机** | 接相机官方 ROS 2 驱动、内参与手眼标定工具、硬件测试清单、录制真机数据 | 标定误差达标；录满一批数据 |
| **M5 调优与集成** | 真机调参；必要时加实例分割；与编排 / MoveIt 联调 | 真机全流程跑通 40 袋 |

M0–M3 不需要相机，可以和相机选型并行。

## 9. 还需要确认的问题

1. **ROS 2 版本**：是 Humble 吗？MoveIt 的规划坐标系叫什么（`base_link` 还是 `world`）？
2. **团队 RViz2 仿真里的托盘和粮袋是怎么发布的？** 例如 `MarkerArray` 话题、MoveIt 规划场景里的碰撞物体，还是别的？话题名是什么？（做真值模式要用）
3. **规格**：托盘尺寸与材质、粮袋尺寸 / 重量 / 材质、卡车类型、车厢内粮袋怎么码。
4. **观察点由谁定义？** 建议由视觉配置给出 `tool0` 位姿（视觉最清楚视场覆盖），编排按顺序移动过去；观察时相机要能俯视到袋子顶面。
5. **“确认放置成功”归谁？** 暂按夹爪传感器处理，视觉可后期补一个放置复核。
6. **算力**：工控机有没有 GPU？允不允许用实例分割网络做感知？
7. **相机选型**：见 §10 的建议，定型后视觉需要先拿到样机录数据。

## 10. 风险与相机建议

| 风险 | 应对 |
|---|---|
| 粮袋紧贴无缝，几何分割合并 | 尺寸先验拆分；必要时加实例分割（§5.3） |
| 垛高、斜视造成遮挡 | 观察点要求俯视；遮挡区标“未知”不当作空位 |
| 车厢内暗、车外阳光强 | 选主动双目类深度相机，算法不依赖彩色 |
| 粮食粉尘污染镜头 | 相机加防护罩，定期检查深度有效率 |
| 手眼标定误差传到抓取 | 戳点验证，误差纳入验收 |
| `base_link` / `base` 坐标系混用 | 所有位姿消息带 `frame_id`，接口文档写死约定 |
| 仿真与真机差距 | 尽早录真机数据，指标以真机为准 |

相机建议：主动双目或结构光 RGB-D，工作距离覆盖 0.5–3 m，1.5 m 处深度误差尽量 ≤ 5 mm，车外作业要抗阳光（主动双目优于纯结构光），**厂商要有官方 ROS 2 驱动**。例如 Orbbec Gemini 335L 一类（我们熟悉 Orbbec SDK）；精度要求更高时考虑工业结构光相机。

## 11. 协作方式（GitHub）

| 机器 | 角色 | 主要负责 |
|---|---|---|
| Windows 开发机（Claude Code） | 主开发 | 核心库、接口定义、测试、文档 |
| 另一台 Windows（Google Antigravity） | 并行开发 | 低耦合的独立部分，例如合成场景生成器、可视化调试工具、标定工具 |
| Ubuntu 机器 | ROS 2 与硬件 | 编译运行 ROS 2 包、和团队联调、接相机和机械臂、跑硬件测试清单、录 rosbag |

两台 Windows 都没有 ROS 2：ROS 2 相关代码（`ros2/` 目录）只能在 Ubuntu 上编译验证，所以这部分代码保持很薄，改动后附测试清单。

具体规则见仓库根目录 `AGENTS.md`。

## 12. 计划的仓库结构

```
grain-vision/
├── README.md
├── AGENTS.md                     # 两个 AI 共用的协作规则
├── CLAUDE.md                     # 指向 AGENTS.md
├── pyproject.toml                # 核心库，可 pip 安装
├── config/
│   └── default.yaml              # 相机、标定、作业区、观察点、托盘 / 粮袋规格、阈值
├── docs/
│   ├── PLAN.md                   # 本文件
│   ├── INTERFACE.md              # 对外接口契约
│   ├── STATUS.md                 # 交接记录
│   └── hw_tests/                 # Ubuntu 测试清单
├── grain_vision/                 # 核心库（不依赖 ROS）
│   ├── types.py
│   ├── geometry.py               # 点云、坐标变换
│   ├── pallet.py
│   ├── bags.py
│   ├── stack.py
│   ├── calib/                    # 内参、手眼
│   └── io/                       # rosbag 读取、调试记录
├── ros2/                         # 只在 Ubuntu 上编译
│   ├── grain_vision_interfaces/  # msg / srv
│   └── grain_vision_ros/         # 节点：订阅相机、查 TF、提供服务
├── tools/                        # 标定、回放、评估等命令行工具
└── tests/
    ├── synthetic/                # 合成场景生成器
    └── test_*.py
```

技术栈：Python 3.10（与 Ubuntu 22.04 / Humble 一致），numpy、OpenCV、Open3D、PyYAML、rosbags。
