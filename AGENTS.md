# 协作规则（Claude Code 与 Google Antigravity 共用）

开始任何工作前先读本文件、`docs/PLAN.md` 和 `docs/STATUS.md` 的最新几条。

## 项目是什么

UR12e 机械臂从卡车上搬粮袋、码到旁边的托盘上。**本仓库只做视觉模块**：用腕部 RealSense D435i 观察托盘和粮袋。

团队的主工程 `grain_place_ws`（ROS 2 Jazzy + MoveIt 2）已经定义了感知接口并用模拟节点跑通：

- `/perception/detect_pallet`（`grain_interfaces/srv/DetectPallet`）
- `/perception/detect_bags`（`grain_interfaces/srv/DetectBags`）

视觉的任务是**用真实相机按原样实现这两个服务**，替换模拟节点。字段语义以团队代码为准，摘要见 `docs/PLAN.md` §3。

- **不修改团队代码**（`grain_interfaces`、`grain_unloading` 等）。需要团队改的地方写进 `docs/INTERFACE.md`，由用户转交。
- 编排、MoveIt 规划、抓取位姿、码垛、夹爪、叉车都不归视觉，不要在本仓库实现。

## 三台机器

| 机器 | 能做什么 | 不能做什么 |
|---|---|---|
| Windows 开发机（Claude Code） | `grain_vision/core/` 开发与测试、离线取图、文档 | 没有 ROS 2 |
| Windows 开发机（Antigravity） | 同上 | 同上 |
| Ubuntu 24.04（ROS 2 Jazzy） | 构建团队工作区 + 本包、跑 `realsense-ros`、上机测试、录 rosbag、跑 `docs/hw_tests/` 清单 | — |

用户在各机器之间用 GitHub 同步，并负责 push / pull。

## 代码规则

1. `grain_vision/core/` **不得 import `rclpy` 或任何 ROS 包**，必须在没有 ROS 的 Windows 上可运行、可测试。ROS 相关代码只放在 `grain_vision/ros/`，保持很薄（订阅、TF、到位门控、消息转换、服务）。
2. 能用官方的就不自己写：相机驱动用 `realsense-ros`，深度滤波用 librealsense 后处理，相机模型用 `realsense2_description`。
3. 坐标系一律 `base_link`；单位米、弧度、千克；时间戳是图像采集时刻。
4. 场景参数（观察位、托盘、粮袋尺寸等）读团队的场景 YAML，不在本仓库重复定义；视觉自己的参数放 `config/vision.yaml`。
5. 新算法必须附带测试（`tests/`）；调参与验收用真实 D435i 数据，合成数据只做单元测试。
6. 代码要能在 Python 3.10–3.12 上运行（Jazzy 是 3.12；Windows 开发机的 venv 可能是 3.10）。Windows 上跑测试：`.\.venv\Scripts\python.exe -m pytest -q`（安装方法见 README）。
7. 文档用中文；代码标识符用英文，注释中英文均可。
8. 文本文件统一 LF 换行（`.gitattributes` 已设置）。
9. 录制数据、模型权重、团队交接包等大文件不进 git，仓库里只放说明。

## 分支与分工

- `main` 保持可运行。每项工作开分支：Claude Code 用 `claude/<主题>`，Antigravity 用 `ag/<主题>`，完成后合并回 `main`。
- **两个 AI 同一时间不改同一批文件。** 开工前在 `docs/STATUS.md` 的“进行中”表里登记要改的目录；要改对方登记的目录，先在 STATUS 里说明并等用户协调。
- 需要 Ubuntu 验证的改动（`grain_vision/ros/`、`launch/`、相机、标定），在 `docs/hw_tests/` 写好测试清单，由 Ubuntu 机器执行后回填结果。

## 每次工作结束

在 `docs/STATUS.md` 顶部追加一条交接记录：日期、谁（Claude Code / Antigravity / Ubuntu）、做了什么、**没验证什么**、下一步。
