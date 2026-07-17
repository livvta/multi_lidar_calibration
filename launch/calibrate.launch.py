from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("points_parent_src", default_value="/sensing/lidar/top/pointcloud_raw_ex_fields"),
        DeclareLaunchArgument("points_child_src", default_value="/sensing/lidar/down/pointcloud_raw_ex_fields"),
        DeclareLaunchArgument("voxel_size", default_value="0.1"),
        DeclareLaunchArgument("ndt_resolution", default_value="1.0"),
        DeclareLaunchArgument("ndt_epsilon", default_value="0.01"),
        DeclareLaunchArgument("ndt_iterations", default_value="100"),
        DeclareLaunchArgument("initial_x", default_value="0.0"),
        DeclareLaunchArgument("initial_y", default_value="0.0"),
        DeclareLaunchArgument("initial_z", default_value="0.0"),
        DeclareLaunchArgument("initial_yaw", default_value="0.0"),
        DeclareLaunchArgument("initial_pitch", default_value="0.0"),
        DeclareLaunchArgument("initial_roll", default_value="0.0"),
        DeclareLaunchArgument("init_degrees", default_value="true"),
        DeclareLaunchArgument("roi_front", default_value="0.0"),
        DeclareLaunchArgument("roi_left", default_value="0.0"),
        DeclareLaunchArgument("roi_right", default_value="0.0"),
        DeclareLaunchArgument("sync_mode", default_value="header"),
        DeclareLaunchArgument("sync_queue_size", default_value="10"),
        DeclareLaunchArgument("sync_slop_sec", default_value="0.1"),
        Node(
            package="multi_lidar_calibration",
            executable="ndp_multi_lidar_calibrator",
            name="multi_lidar_calibrator",
            output="screen",
            parameters=[{
                "points_parent_src": LaunchConfiguration("points_parent_src"),
                "points_child_src": LaunchConfiguration("points_child_src"),
                "voxel_size": LaunchConfiguration("voxel_size"),
                "ndt_resolution": LaunchConfiguration("ndt_resolution"),
                "ndt_epsilon": LaunchConfiguration("ndt_epsilon"),
                "ndt_iterations": LaunchConfiguration("ndt_iterations"),
                "initial_x": LaunchConfiguration("initial_x"),
                "initial_y": LaunchConfiguration("initial_y"),
                "initial_z": LaunchConfiguration("initial_z"),
                "initial_yaw": LaunchConfiguration("initial_yaw"),
                "initial_pitch": LaunchConfiguration("initial_pitch"),
                "initial_roll": LaunchConfiguration("initial_roll"),
                "init_degrees": LaunchConfiguration("init_degrees"),
                "roi_front": LaunchConfiguration("roi_front"),
                "roi_left": LaunchConfiguration("roi_left"),
                "roi_right": LaunchConfiguration("roi_right"),
                "sync_mode": LaunchConfiguration("sync_mode"),
                "sync_queue_size": LaunchConfiguration("sync_queue_size"),
                "sync_slop_sec": LaunchConfiguration("sync_slop_sec"),
            }],
        ),
    ])
