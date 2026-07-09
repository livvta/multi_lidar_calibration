# multi_lidar_calibration

基于点云配准的多激光雷达外参标定工具，支持两路 LiDAR 点云同步、ROI 过滤、初值外参优化与标定结果可视化。

本仓库源自 ROS 1 版 `multi_lidar_calibration`，当前已移植到 ROS 2 Humble。当前实现使用 Open3D point-to-plane ICP 对两路点云进行逐帧配准优化。

参考: https://github.com/HanWangyang/multi_lidar_calibration

## 功能

- 订阅 parent/child 两路 `sensor_msgs/msg/PointCloud2`
- 基于 `message_filters.ApproximateTimeSynchronizer` 按 `header.stamp` 近似同步
- 初始外参输入: `x/y/z/yaw/pitch/roll`
- 前方、左侧、右侧 ROI 过滤
- 使用 Open3D point-to-plane ICP 优化 `^parent T_child`
- 输出 xyz、RPY、4x4 矩阵、fitness、RMSE
- 发布 `/points_calibrated` 和调试 TF

## 依赖

ROS 2 依赖：

- `rclpy`
- `sensor_msgs`
- `sensor_msgs_py`
- `geometry_msgs`
- `tf2_ros`
- `message_filters`
- `python3-numpy`

Python 运行依赖：

- `open3d`
- `ros2_numpy`


## 参数说明

- `points_parent_src`: 参考点云 topic
- `points_child_src`: 待标定点云 topic
- `initial_x/y/z`: `^parent T_child` 初始平移，单位 m
- `initial_yaw/pitch/roll`: `^parent T_child` 初始旋转
- `init_degrees`: 旋转输入是否为角度，默认 `true`
- `voxel_size`: child 点云体素降采样大小，默认 `0.1`
- `ndt_resolution`: ICP 最大对应距离和法向量估计半径基准，默认 `1.0`
- `ndt_epsilon`: ICP 收敛阈值，默认 `0.01`
- `ndt_iterations`: ICP 最大迭代次数，默认 `100`
- `roi_front`: 前方 ROI，`0.0` 表示关闭
- `roi_left`: 左侧 ROI，`0.0` 表示关闭
- `roi_right`: 右侧 ROI，`0.0` 表示关闭
