<div align="center">
  <h1>SCAN-Planner ROS 2</h1>
  <h2>面向路线引导四足长程导航的空间碰撞感知局部规划器</h2>
  <a href="https://arxiv.org/abs/2606.19555"><img alt="论文" src="https://img.shields.io/badge/论文-arXiv-b31b1b?logo=arxiv&logoColor=white"/></a>
  <a href="https://www.bilibili.com/video/BV15a7P6UEXb/"><img alt="视频" src="https://img.shields.io/badge/视频-Bilibili-FB7299?logo=bilibili&logoColor=white"/></a>
  <a href="https://wuyi2121.github.io/SCAN-Planner/"><img alt="项目主页" src="https://img.shields.io/badge/项目主页-Website-4A90E2?logo=googlechrome&logoColor=white"/></a>
</div>

SCAN-Planner 是一款面向四足机器人导航的空间碰撞感知局部规划器。本分支是原生 ROS 2 自移植版本，适配 Ubuntu 22.04、ROS 2 Humble、C++17 和 `colcon` 构建系统。

本仓库是 [wuyi2121/SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的衍生 ROS 2 移植版。核心算法、项目设计与原始研究工作归功于 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin；ROS 2 适配由本仓库维护者完成，不代表原作者的官方发布或认可。

## 构建

安装 ROS 2 Humble 及包依赖后，在工作空间根目录下执行构建：

```bash
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## dog3 模式3：只输出局部路径

dog3 的部署入口为：

```bash
./1_run_scanplanner.sh
```

该脚本在未显式设置 `ROS_DOMAIN_ID` 时默认使用 Domain 0，与普通
`ros2 bag play` 和 dog3 厂家节点保持一致；如需其他 Domain，可在启动前显式
设置，脚本会保留该值。

只检查环境和安装文件、不启动节点：

```bash
./1_run_scanplanner.sh --check
```

该启动文件始终启动 `scan_planner_node`，不启动 SCAN 自带控制器、仿真器或
`robot_state_publisher`。在 PC 上还可由 `planner_params.yaml` 中的
`visualization.use_rviz` 控制是否同时启动独立的 RViz2 节点；dog3 环境会强制
关闭 RViz。它没有可传入的 launch 参数，以下内容全部且仅由
`src/planner/plan_manage/config/planner_params.yaml` 提供：

- 固定 `fsm.navi_mode: 3`
- 本机 RViz 开关 `visualization.use_rviz`
- 输入和输出话题
- 规划及传感器坐标系
- 局部地图、FSM、规划管理器和优化器参数

默认订阅 `/relocalizing/map_frame/odometry`、`/map_frame/global_path` 和
`/lidar_points`，发布 `/map_frame/local_path`（`nav_msgs/msg/Path`）以及
`/planning/bspline`（`scan_planner_msgs/msg/Bspline`）。修改部署接口时只修改
`planner_params.yaml` 并重启节点，不要在启动命令中追加参数覆盖。

模式3专用 RViz 配置使用 `map_frame` 作为 Fixed Frame，并显示：

- `/map_frame/global_path`
- `/map_frame/local_path`
- `/lidar_points`

由于 dog3 点云消息使用 `vita_lidar`，而定位使用 `lidar_frame`，且这两个名称
表示同一物理坐标系，PC 上启用 RViz 时会按
`visualization.republish_point_cloud_for_rviz` 自动启动点云帧别名节点：它订阅
原始 `/lidar_points`，只修改副本的 `header.frame_id`，再发布到
`/lidar_points_rviz` 供 RViz 显示。原始点云和真机 TF 树不会被修改，该节点在
dog3 环境中也不会启动。

本机 RViz 模式还会按 `visualization.use_sim_time` 让规划器和 RViz 跟随录包
中的 `/clock`，从而正确处理 `ros2 bag play --loop` 每轮结束时的时间回跳。
dog3 环境仍使用公共参数 `use_sim_time: false`。

## 配置与接口

模式3部署参数位于
`src/planner/plan_manage/config/planner_params.yaml`。控制器参数位于
`src/planner/plan_manage/config/controllers.yaml`；`planner.yaml` 仅保留给旧版接口和测试使用。

ROS 2 参数名称使用点号分隔，例如 `grid_map.resolution`。预设路径点是由 xyz 三元组组成的浮点数组：

```yaml
scan_planner_node:
  ros__parameters:
    fsm.navi_mode: 2
    fsm.waypoints: [0.0, 0.0, 0.3, 5.0, 1.0, 0.3]
```

自定义消息类型为 `scan_planner_msgs/msg/Bspline` 和 `scan_planner_msgs/msg/DataDisp`。规划器相关话题均为相对话题，支持重映射，核心输出话题包括 `planning/bspline`、`planning/data_display` 和 `planning/go2_execution_frozen`。

关键点记录器现在是原生的 `rclpy` 可执行程序：

```bash
ros2 run scan_planner keypoint_recorder.py --output keypoints.yaml
```

## 致谢

首先感谢原项目 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 的作者 Han Zheng、Zhe Chen、Yiwen Fu、Ming Yang 和 Tong Qin 开源其研究成果与实现。本仓库在保留原项目 Apache-2.0 许可证的前提下完成 ROS 2 移植，完整署名见 [NOTICE](NOTICE)。

SCAN-Planner 的实现借鉴了 EGO-Planner、ROG-Map、MARSIM、Mockamap 和 Leg-KILO 的算法思路与开源代码，真实机器人定位方案基于 Elevator-LIO / FAST-LIO2 实现。

## 许可证

本仓库遵循 [Apache License 2.0](LICENSE)。分发或派生本项目时，请保留 [NOTICE](NOTICE) 中的原项目署名与许可证信息。
