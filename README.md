# grain-vision

成品粮卸车码垛项目的**视觉模块**：用 UR12e 腕部的 RealSense D435i 观察托盘和车厢里的粮袋，按团队工程 `grain_place_ws`（ROS 2 Jazzy）已定义的接口实现 `/perception/detect_pallet` 和 `/perception/detect_bags`，替换现有的模拟感知节点。

> **团队同事请先看 [docs/INTERFACE.md](docs/INTERFACE.md)**：一页概览、接入方法、服务行为、需要团队配合的改动和待确认问题都在里面。

**状态（2026-11-30）**：第一版代码完成——几何算法、ROS 2 节点、取图和离线检测工具；31 个单元测试在合成数据上通过。**还没有在 Ubuntu 上构建过，也没有用真实 D435i 和真机测过**（见 [docs/hw_tests/01_desk_test.md](docs/hw_tests/01_desk_test.md)）。

| 文档 | 内容 |
|---|---|
| [docs/INTERFACE.md](docs/INTERFACE.md) | **给团队的对接说明**：概览、接入、服务行为、需要团队配合的改动、待负责人确认的问题、相机支架要求 |
| [docs/PLAN.md](docs/PLAN.md) | 规划：算法、替代物数据、里程碑、风险 |
| [docs/STATUS.md](docs/STATUS.md) | 进度与交接记录 |
| [docs/hw_tests/](docs/hw_tests/) | Ubuntu / 硬件测试清单 |
| [AGENTS.md](AGENTS.md) | 协作规则（Claude Code 与 Antigravity 共用） |

## 目录

```
grain_vision/core/     纯算法（numpy / OpenCV / scikit-image），不依赖 ROS，Windows 可测
  geometry.py          坐标变换、深度转点云、平面拟合、栅格
  pallet.py            单帧托盘测量 + 托盘 ID 跟踪
  bags.py              粮袋分割与候选判定
  stack.py             满托袋数估计
  gating.py            机械臂到位判定
  synthetic.py         合成深度场景（单元测试用）
  io.py                .npz 单帧格式
grain_vision/ros/      ROS 2 节点 vision_node（只在 Ubuntu 上运行）
launch/vision.launch.py  realsense2_camera + vision_node
config/vision.yaml     视觉参数；config/desk_test.yaml 桌面测试覆盖参数
tools/                 capture_realsense.py（D435i 取图，不用 ROS）、detect_offline.py（离线检测出图）
tests/                 单元测试
```

## Windows 开发（不需要 ROS）

```powershell
py -3.12 -m venv .venv      # 或 Python 3.10+
.\.venv\Scripts\python.exe -m pip install numpy opencv-python-headless scikit-image pytest pyyaml pyflakes pyrealsense2
.\.venv\Scripts\python.exe -m pytest -q
```

## Ubuntu 24.04 + ROS 2 Jazzy

本仓库 clone 到团队工作区的 `src/grain_vision`，与 `grain_interfaces`、`grain_unloading` 一起构建：

```bash
cd <工作区>/src && git clone https://github.com/Jersey668/grain-vision.git grain_vision && cd ..
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install --base-paths src && source install/setup.bash
ros2 launch grain_vision vision.launch.py \
  scene_config:=$PWD/src/grain_unloading/config/eight_layers_fast.yaml
```

启动视觉时不要再启动团队的 `pallet_perception`，也不要让 `perception_sim` 提供检测服务（详见 INTERFACE.md）。
