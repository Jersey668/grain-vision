# 进度与交接记录

## 进行中（开工前登记，完工后删除）

| 谁 | 分支 | 正在改的目录 / 文件 |
|---|---|---|
| — | — | — |

## 交接记录（新的写在最上面）

### 2026-11-30（下午）· Claude Code

- 工控机确认是 Ubuntu 24.04，视觉直接在工控机上测试。
- `docs/INTERFACE.md` 改成可以直接发给团队的完整对接文档：加了一页概览（进度表、需要团队做的三件事）、视觉在系统里的位置、负责人确认问题（§7，相机支架由谁做等 6 条）、视觉下一步（§8）、相机支架要求（附录 A）。接口本身不变（仍是接口版本 1）。
- README 顶部指向对接文档。

### 2026-11-30 · Claude Code

- 仓库已发布：`https://github.com/Jersey668/grain-vision`（私有），`main` 与本地同步。
- 新信息：真机 UR12e 随时可用；工控机有 RTX 5070。已写进 `docs/PLAN.md` §0、§6.4、§8、§10。
- 待确认：用户问 Ubuntu 20.04 能否代替 24.04——Jazzy 只支持 24.04，20.04 只能用 Docker；需要确认哪台机器是 20.04、工控机是什么系统。
- 下一步：上机准备（手眼标定工具、上机测试清单），等用户确认后开始。

### 2026-11-28（晚）· Claude Code

- 做了：
  - `docs/INTERFACE.md`：给团队的对接说明（接口版本 1），9 条需要团队配合的改动。
  - `grain_vision` 包（ament_python）：`core/` 几何算法（托盘单帧测量 + ID 跟踪、粮袋分割与候选判定、满托袋数估计、到位门控、合成场景）；`ros/vision_node.py` 按团队 `DetectPallet` / `DetectBags` 原样提供服务，托盘稳定性复用团队的 `assess_pallet()`；`launch/vision.launch.py`；`config/vision.yaml`、`config/desk_test.yaml`。
  - 工具：`tools/capture_realsense.py`（pyrealsense2 取图，不用 ROS）、`tools/detect_offline.py`（离线检测并出图）。
  - 测试清单 `docs/hw_tests/01_desk_test.md`。
- 验证：Windows 上 31 个单元测试通过（Python 3.10 venv，合成数据）；`vision_node.py`、启动文件只做了语法编译和 pyflakes。
- **没验证**：没有在 Ubuntu / Jazzy 上构建和运行过；没有用真实 D435i 跑过；`capture_realsense.py` 没连过相机。算法阈值都是合成数据上的初值。
- 设计要点：粮袋分割 = 高度图 + 接缝凹陷（闭运算核 = 0.8 × 袋宽）+ 距离变换取种子 + scikit-image 按高度分水岭；不确定的一律不作为候选。新增依赖 `python3-skimage`。
- 下一步：Ubuntu 上按 `01_desk_test.md` B 部分跑；用 D435i 拍替代物数据（A 部分）调参；把 INTERFACE.md 交给团队确认。

### 2026-11-28（下午）· Claude Code

- 做了：读了团队交接包 `grain_place_ws_团队交接_20261124`（源码和文档解压到本机临时目录阅读，交接包本身已加入 `.gitignore`）。按此重写 `docs/PLAN.md` 为 v0.4：视觉改为按团队已定义的 `DetectPallet` / `DetectBags` 原样实现、替换模拟感知节点；废弃 v0.2–v0.3 自定义接口和假结果模式；托盘稳定性复用团队的 `assess_pallet()`；列出 8 条需要团队配合的改动（§4，最重要的是实机没有“全量库存”来建碰撞场景）。
- 新信息：ROS 2 Jazzy（需 Ubuntu 24.04 / Python 3.12）；卡车无顶棚、粮袋随机摆放；D435i 已到手；暂无真粮袋和托盘，用替代物。
- 估算（未验证）：按团队配置，现有观察位离袋顶约 0.25 m，D435i 看不全观察区域，观察位需抬高或切小区域。
- 没做：仍没有代码；§4 的改动未经团队确认。
- 下一步：M0（`docs/INTERFACE.md` + 包骨架 + 到位门控）；M1 可立即用 D435i 在 Windows 上录替代物数据。

### 2026-11-28 · Claude Code

- 做了：按第二轮信息把 `docs/PLAN.md` 更新到 v0.3。相机定为 RealSense D435i（腕部）；仿真只用于理解概念，视觉直接按实机开发（去掉 Gazebo 和仿真真值模式）；粮袋约 20 kg 蛇皮袋。新增 §5.0：按 D435i 精度定观察距离 0.6–1.5 m、取图设置、精度检查、USB 3 走线；按“2 横 + 3 竖”推算满袋约 600 × 400 mm（待实测）。M1 改为用三脚架先录真实数据，不等机械臂。
- 提醒：UR12e 额定负载 12.5 kg，20 kg 粮袋加夹爪已超出，已写进 §9 请负责人确认（不归视觉）。
- 没做：仍没有代码；接口草案未经负责人确认。
- 下一步：M0（`INTERFACE.md`、`grain_vision_interfaces`、假结果模式节点）；同时等 §9 的回复和 D435i 到位情况。

### 2026-11-27 · Claude Code

- 做了：写出规划 `docs/PLAN.md` v0.2（已按第一轮回答修订：相机装腕部、团队用 ROS 2 / MoveIt、仿真是 RViz2、卡车位置固定、抓取位姿不归视觉）；建立仓库和协作规则 `AGENTS.md`。
- 查证：RViz2 只是显示工具，不能模拟相机，团队现有仿真里拿不到腕部相机图像。规划改为用自写的合成场景生成器开发算法，并给团队提供“假结果 / 真值”两种替身模式；Gazebo 作为可选项。
- 没做：还没有任何代码；接口只是 `PLAN.md` §6 里的草案，未经负责人确认。
- 下一步：等 `PLAN.md` §9 的问题回复；开始 M0（`INTERFACE.md`、`grain_vision_interfaces` 消息 / 服务、假结果模式节点）。
