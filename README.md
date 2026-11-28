# grain-vision

成品粮卸车码垛项目的**视觉模块**：UR12e 腕部的 RealSense D435i 相机观察托盘（有无、位姿、是否空载、是否静止）和车厢里的粮袋（可搬运粮袋的顶面位姿、尺寸），并在码满后复核垛形。其他模块（编排、MoveIt 规划、驱动、夹爪）由其他人负责，通过 ROS 2 服务和话题对接。

当前状态：规划阶段，还没有代码。

| 文档 | 内容 |
|---|---|
| [docs/PLAN.md](docs/PLAN.md) | 规划：范围、算法、接口草案、里程碑、待确认问题 |
| [docs/STATUS.md](docs/STATUS.md) | 进度与交接记录 |
| [AGENTS.md](AGENTS.md) | 协作规则（Claude Code 与 Antigravity 共用） |
