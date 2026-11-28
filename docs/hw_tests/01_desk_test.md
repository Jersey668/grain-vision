# 硬件测试 01：D435i 与视觉节点桌面测试（不需要机械臂）

> 执行机器：A 部分任意电脑（Windows 也行）；B 部分 Ubuntu 24.04 + ROS 2 Jazzy。
> 执行完把结果填在每步的“结果”处，提交到仓库（或发给 Claude Code / Antigravity）。

## A. 相机检查与离线取图（不用 ROS）

1. **连接**：D435i 用 USB 3 线接电脑，打开 RealSense Viewer，确认左上角显示 USB 3.x、固件版本。
   - 结果：USB ____，固件 ____，序列号 ____
2. **深度精度**：Viewer 里打开 Depth Quality Tool（或 Viewer 的“Depth Quality”），相机正对一面平墙 1.0 m，读 RMS 误差（Subpixel / Fill rate）。误差明显偏大时按官方说明做一次 On-Chip Calibration。
   - 结果：1.0 m 处 RMS ____ mm，填充率 ____ %，是否做了自校准 ____
3. **离线取图**：
   ```bash
   pip install pyrealsense2 numpy opencv-python scikit-image
   python tools/capture_realsense.py --out captures/<日期> --name pile --note "5 袋编织袋 2 层，1.0 m 俯拍"
   ```
   按 `docs/PLAN.md` §7 的场景表拍：袋堆（随机、倾斜、交叠、紧贴）、托盘（空、1 层、2 层），距离 0.6 / 1.0 / 1.5 m。
   - 结果：拍了 ____ 组，启动时是否提示“不是 USB 3”____，加速度计是否“有”____
4. **离线检测**：
   ```bash
   python tools/detect_offline.py captures/<日期>/pile_000.npz --bag-size <长> <宽> <厚>
   python tools/detect_offline.py captures/<日期>/pallet_000.npz --pallet <长> <宽> <高>
   ```
   打开生成的 `*_bags.png`：绿框 = 可搬运，红框 = 拒绝（终端里有原因），白线 = 区域分界。
   - 结果（每张图一行）：实际可抓袋数 ____ / 检出 ____ / 误报 ____；主要拒绝原因 ____

把 `captures/` 打包放网盘（不进 git），在 `docs/STATUS.md` 写上链接。

## B. 视觉节点（Ubuntu 24.04 + Jazzy）

前提：团队工作区已恢复（`交接说明.md`），本仓库 clone 在 `<工作区>/src/grain_vision`。

1. **构建**
   ```bash
   cd <工作区>
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
   colcon build --symlink-install --base-paths src
   source install/setup.bash
   colcon test --packages-select grain_vision && colcon test-result --verbose
   ```
   - 结果：构建 ____，测试 ____ 个通过 / ____ 个失败
2. **只启动机器人仿真**（提供 `/joint_states` 和 TF，机械臂停在 HOME）：
   ```bash
   ros2 launch grain_robot_config sim.launch.py rviz:=true
   ```
3. **另一个终端启动视觉**（桌面测试配置）：
   ```bash
   ros2 launch grain_vision vision.launch.py \
     scene_config:=$PWD/src/grain_unloading/config/eight_layers_fast.yaml \
     vision_config:=$PWD/src/grain_vision/config/desk_test.yaml
   ```
   日志应出现 `grain_vision ready: 2 bag views ...`。
   - 结果：____
4. **话题与 TF**：
   ```bash
   ros2 topic hz /camera/camera/depth/image_rect_raw      # 约 30 Hz
   ros2 run tf2_ros tf2_echo base_link camera_depth_optical_frame
   ```
   - 结果：深度帧率 ____ Hz，TF 是否有输出 ____
5. **相机朝向与桌面高度**：相机在三脚架上离桌面约 1 m、镜头朝下，桌上放替代粮袋。调用一次粮袋检测，在 RViz 里添加 `/perception/obstacle_cloud`（PointCloud2）和 `/perception/markers`（MarkerArray）：
   ```bash
   ros2 service call /perception/detect_bags grain_interfaces/srv/DetectBags "{observation_id: 0}"
   ```
   点云应在 `tool0` 正下方。若点云方向不对，改 `desk_test.yaml` 的 `camera_mount_rpy`；读出桌面的 z 值，填到 `truck_top` 和 `ground_z`，重启视觉节点。
   - 结果：桌面 z = ____，最终 `camera_mount_rpy` = ____
6. **粮袋检测**：重复第 5 步的服务调用。
   - 结果：`success` ____，候选数 ____（实际可抓 ____），RViz 里绿框位置是否对得上 ____，`message` ____
7. **托盘检测**：桌上换成替代托盘（尺寸填进 `desk_test.yaml`），静止 2 秒后：
   ```bash
   ros2 service call /perception/detect_pallet grain_interfaces/srv/DetectPallet "{require_empty: true}"
   ```
   - 结果：`success` ____，`message` ____，`loaded_bags` ____；托盘上放 1 层后用 `require_empty: false` 再调一次：`loaded_bags` ____
8. **门控**：在 RViz 的 MotionPlanning 面板把机械臂拖离 HOME 并执行，再调用第 6 步，应返回 `Camera observation requires a valid, fresh, stationary configured view pose`。
   - 结果：____
9. **时间戳**：第 6 步若报“深度图采集时刻与 ROS 时钟相差 … s”，记录数值；这说明相机时间戳不在系统时钟域，需要检查 `realsense2_camera` 的时间设置。
   - 结果：____

## C. 上机（M4，机械臂到位后另行编写）

手眼标定、相机写入 URDF、重定观察位并核对视场、真实托盘 / 粮袋精度评估。
