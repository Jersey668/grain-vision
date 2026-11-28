# grain-vision

成品粮卸车码垛项目的**视觉模块**：用 UR12e 腕部的 RealSense D435i 观察托盘和车厢里的粮袋，按团队工程 `grain_place_ws`（ROS 2 Jazzy）已定义的接口实现 `/perception/detect_pallet` 和 `/perception/detect_bags`，替换现有的模拟感知节点。

当前状态：规划阶段，还没有代码。

| 文档 | 内容 |
|---|---|
| [docs/PLAN.md](docs/PLAN.md) | 规划：接口契约、需要团队配合的改动、算法、替代物数据、里程碑 |
| [docs/STATUS.md](docs/STATUS.md) | 进度与交接记录 |
| [AGENTS.md](AGENTS.md) | 协作规则（Claude Code 与 Antigravity 共用） |
