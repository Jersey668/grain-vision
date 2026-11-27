# 协作规则（Claude Code 与 Google Antigravity 共用）

开始任何工作前先读本文件、`docs/PLAN.md` 和 `docs/STATUS.md` 的最新几条。

## 项目是什么

UR12e 机械臂从卡车上搬粮袋、码到旁边的托盘上（每托 40 袋，8 层）。**本仓库只做视觉模块**：观察托盘、观察粮袋、相机标定、满载复核。
任务编排、MoveIt 规划、UR 驱动、夹爪、抓取位姿、码垛位姿都由其他人负责，他们用 ROS 2 / MoveIt。不要在本仓库里实现这些功能；碰到边界上的事，做成接口并在 `docs/STATUS.md` 里写明待确认。

## 三台机器

| 机器 | 能做什么 | 不能做什么 |
|---|---|---|
| Windows 开发机（Claude Code） | 核心库开发、单元测试、文档 | 没有 ROS 2，不能编译 `ros2/` |
| Windows 开发机（Antigravity） | 同上 | 同上 |
| Ubuntu 22.04 | 编译运行 ROS 2 包、接相机和机械臂、录 rosbag、跑 `docs/hw_tests/` 清单 | — |

用户在各机器之间用 GitHub 同步，并负责 push / pull。

## 代码规则

1. `grain_vision/`（核心库）**不得 import `rclpy` 或任何 ROS 包**，必须在没有 ROS 的 Windows 上可运行、可测试。ROS 相关代码只放在 `ros2/`，并保持很薄（订阅、TF、消息转换、服务）。
2. 能用厂商官方 SDK / 官方 ROS 2 驱动的地方，不要自己写驱动。
3. 单位一律米、弧度；坐标系约定以 `docs/PLAN.md` §4 和 `docs/INTERFACE.md` 为准。
4. 新算法必须附带合成数据测试（`tests/`），能量化的给出指标。
5. Python 3.10 语法（与 Ubuntu 22.04 / ROS 2 Humble 一致）。
6. 文档用中文；代码标识符用英文，注释中英文均可。
7. 文本文件统一 LF 换行（`.gitattributes` 已设置）。
8. 录制数据、模型权重等大文件不进 git，仓库里只放下载说明。

## 接口改动

`ros2/grain_vision_interfaces/` 下的消息 / 服务和 `docs/INTERFACE.md` 是和其他团队的契约：

- 改动前先在 `docs/STATUS.md` 写明原因，等用户确认；
- 改动时同步更新 `docs/INTERFACE.md`，并提升其中的接口版本号。

## 分支与分工

- `main` 保持可运行。每项工作开分支：Claude Code 用 `claude/<主题>`，Antigravity 用 `ag/<主题>`，完成后合并回 `main`。
- **两个 AI 同一时间不改同一批文件。** 开工前在 `docs/STATUS.md` 的“进行中”表里登记自己要改的目录；要改对方登记的目录，先在 STATUS 里说明并等用户协调。
- 修改了需要 Ubuntu 验证的东西（`ros2/`、相机、标定），在 `docs/hw_tests/` 里写好测试清单，由 Ubuntu 机器执行后回填结果。

## 每次工作结束

在 `docs/STATUS.md` 顶部追加一条交接记录：日期、谁（Claude Code / Antigravity / Ubuntu）、做了什么、**没验证什么**、下一步。
