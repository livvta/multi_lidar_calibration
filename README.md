# multi_lidar_calibration

基于点云配准的多激光雷达外参标定工具，支持两路 LiDAR 点云同步、ROI 过滤、初值外参优化与标定结果可视化。

基于 `ROS 2 Humble` 开发。使用 `Open3D point-to-plane ICP` 对两路点云进行逐帧配准优化。

<table width="80%">
<tr>
  <td width="100%" align="center">
    <img src="img/rviz_screenshot_2026_07_23-07_04_38.png" width="100%">
</tr>
</table>


## 功能

- 订阅 parent/child 两路 `sensor_msgs/msg/PointCloud2`
- 支持按 `header.stamp` 近似同步，或按接收顺序 FIFO 配对
- 初始外参输入: `x/y/z/yaw/pitch/roll`
- 前方、左侧、右侧 ROI 过滤
- 使用 Open3D point-to-plane ICP 优化 `^parent T_child`
- 输出 xyz、RPY、4x4 矩阵、fitness、RMSE
- 发布 `/points_calibrated` 和调试 TF
- 支持将两路已知相对外参的点云变换到同一坐标系、融合后作为一路点云继续标定

## 两路点云融合后标定

当两路 LiDAR 的相对外参已经确定时，`pointcloud_pair_fuser` 可将第二路点云变换到第一路
点云坐标系，并发布融合后的 XYZ 点云。融合点云随后可作为 child，与第三路参考点云进行
常规 ICP 标定。

坐标关系为：先提供 `^source1 T_source2` 给融合节点；第二阶段标定输出
`^reference T_source1`。如需将最终结果写回共同基准坐标系，可按以下方式合成：

```text
^base T_source2 = ^base T_source1 * ^source1 T_source2
```

使用 `fuse_points12_calibrate_to_rslidar.launch.py` 时，以下参数均可覆盖，因此不依赖
特定传感器名称或固定外参：

```bash
ros2 launch multi_lidar_calibration fuse_points12_calibrate_to_rslidar.launch.py \
  reference_topic:=/reference/points \
  source1_topic:=/source1/points \
  source2_topic:=/source2/points \
  fused_topic:=/points_fused \
  fused_frame:=source1_frame \
  source2_to_source1_x:=<x> \
  source2_to_source1_y:=<y> \
  source2_to_source1_z:=<z> \
  source2_to_source1_yaw:=<yaw> \
  source2_to_source1_pitch:=<pitch> \
  source2_to_source1_roll:=<roll> \
  initial_x:=<x> initial_y:=<y> initial_z:=<z> \
  initial_yaw:=<yaw> initial_pitch:=<pitch> initial_roll:=<roll>
```

其中 `source2_to_source1_*` 是融合所需的 `^source1 T_source2`，`initial_*` 是第二阶段
的 `^reference T_source1` 粗初值，单位为米和弧度。`fused_frame` 应设置为第一路点云的
实际 frame ID。

普通数据应显式使用 `header` 模式，按 `header.stamp` 同步：

```bash
fusion_sync_mode:=header calibration_sync_mode:=header
```

若输入数据的 header 时间戳无效或不在同一时间基准，可改用按接收顺序 FIFO 配对的
`arrival` 模式：

```bash
fusion_sync_mode:=arrival calibration_sync_mode:=arrival
```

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
