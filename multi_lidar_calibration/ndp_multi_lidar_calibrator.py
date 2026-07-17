#!/usr/bin/env python3
"""
ROS 2 port of Autoware multi-lidar NDT calibrator.
Uses Open3D point-to-plane ICP (functionally equivalent to PCL NDT).

原 ROS 1: https://github.com/HanWangyang/multi_lidar_calibration
算法: NDT 两点云配准 → 移植为 Open3D ICP
"""

import math
from collections import deque
import numpy as np
import open3d as o3d
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import ros2_numpy as rnp
from message_filters import ApproximateTimeSynchronizer, Subscriber


def euler_to_quaternion(yaw, pitch, roll):
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def euler_to_matrix(x, y, z, yaw, pitch, roll):
    R = o3d.geometry.get_rotation_matrix_from_zyx((yaw, pitch, roll))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def matrix_to_xyz_rpy(T):
    x, y, z = T[:3, 3]
    R = T[:3, :3]
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return x, y, z, roll, pitch, yaw


class NDTMultiLidarCalibrator(Node):
    def __init__(self):
        super().__init__("multi_lidar_calibrator")

        self.declare_parameter("points_parent_src", "/sensing/lidar/top/pointcloud_raw_ex_fields")
        self.declare_parameter("points_child_src", "/sensing/lidar/down/pointcloud_raw_ex_fields")
        self.declare_parameter("voxel_size", 0.1)
        self.declare_parameter("ndt_resolution", 1.0)
        self.declare_parameter("ndt_epsilon", 0.01)
        self.declare_parameter("ndt_iterations", 100)
        self.declare_parameter("initial_x", 0.0)
        self.declare_parameter("initial_y", 0.0)
        self.declare_parameter("initial_z", 0.0)
        self.declare_parameter("initial_yaw", 0.0)
        self.declare_parameter("initial_pitch", 0.0)
        self.declare_parameter("initial_roll", 0.0)
        self.declare_parameter("init_degrees", True)
        self.declare_parameter("roi_front", 0.0)
        self.declare_parameter("roi_left", 0.0)
        self.declare_parameter("roi_right", 0.0)
        self.declare_parameter("sync_mode", "header")
        self.declare_parameter("sync_queue_size", 10)
        self.declare_parameter("sync_slop_sec", 0.1)

        parent_topic = self.get_parameter("points_parent_src").value
        child_topic = self.get_parameter("points_child_src").value
        self.voxel_size = self.get_parameter("voxel_size").value
        self.ndt_resolution = self.get_parameter("ndt_resolution").value
        self.ndt_epsilon = self.get_parameter("ndt_epsilon").value
        self.ndt_iterations = self.get_parameter("ndt_iterations").value
        self.init_degrees = self.get_parameter("init_degrees").value
        self.roi_front = self.get_parameter("roi_front").value
        self.roi_left = self.get_parameter("roi_left").value
        self.roi_right = self.get_parameter("roi_right").value
        self.sync_mode = self.get_parameter("sync_mode").value
        self.sync_queue_size = self.get_parameter("sync_queue_size").value
        self.sync_slop_sec = self.get_parameter("sync_slop_sec").value

        if self.sync_mode not in ("header", "arrival"):
            raise ValueError("sync_mode must be 'header' or 'arrival'")

        ix = self.get_parameter("initial_x").value
        iy = self.get_parameter("initial_y").value
        iz = self.get_parameter("initial_z").value
        iyaw = self.get_parameter("initial_yaw").value
        ipitch = self.get_parameter("initial_pitch").value
        iroll = self.get_parameter("initial_roll").value

        if self.init_degrees:
            iyaw, ipitch, iroll = map(math.radians, (iyaw, ipitch, iroll))

        self.init_guess = euler_to_matrix(ix, iy, iz, iyaw, ipitch, iroll)
        self.current_guess = self.init_guess.copy()

        if self.sync_mode == "header":
            self.parent_sub = Subscriber(
                self, PointCloud2, parent_topic, qos_profile=qos_profile_sensor_data
            )
            self.child_sub = Subscriber(
                self, PointCloud2, child_topic, qos_profile=qos_profile_sensor_data
            )
            self.sync = ApproximateTimeSynchronizer(
                [self.parent_sub, self.child_sub],
                queue_size=self.sync_queue_size,
                slop=self.sync_slop_sec,
            )
            self.sync.registerCallback(self.points_callback)
        else:
            self.parent_arrival_queue = deque(maxlen=self.sync_queue_size)
            self.child_arrival_queue = deque(maxlen=self.sync_queue_size)
            self.parent_sub = self.create_subscription(
                PointCloud2, parent_topic, self.parent_arrival_callback,
                qos_profile_sensor_data,
            )
            self.child_sub = self.create_subscription(
                PointCloud2, child_topic, self.child_arrival_callback,
                qos_profile_sensor_data,
            )

        self.calib_pub = self.create_publisher(PointCloud2, "/points_calibrated", 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.parent_cloud = None
        self.child_cloud = None
        self.child_filtered = None
        self.parent_frame = ""
        self.child_frame = ""

        self.get_logger().info(
            f"Ready. parent={parent_topic}, child={child_topic}, sync={self.sync_mode}"
        )
        self.get_logger().info(
            f"Init guess: xyz=({ix:.3f},{iy:.3f},{iz:.3f}) rpy=({iroll:.4f},{ipitch:.4f},{iyaw:.4f})"
        )

    def filter_roi(self, xyz):
        mask = np.isfinite(xyz).all(axis=1)
        if self.roi_front > 0.0:
            mask &= (xyz[:, 0] >= 0.0) & (xyz[:, 0] <= self.roi_front)
        if self.roi_left > 0.0:
            mask &= xyz[:, 1] <= self.roi_left
        if self.roi_right > 0.0:
            mask &= xyz[:, 1] >= -self.roi_right
        return xyz[mask]

    def parent_arrival_callback(self, message):
        self.parent_arrival_queue.append(message)
        self.try_arrival_pair()

    def child_arrival_callback(self, message):
        self.child_arrival_queue.append(message)
        self.try_arrival_pair()

    def try_arrival_pair(self):
        """Pair streams in receive order for bags with invalid header timestamps."""
        while self.parent_arrival_queue and self.child_arrival_queue:
            self.points_callback(
                self.parent_arrival_queue.popleft(),
                self.child_arrival_queue.popleft(),
            )

    def points_callback(self, parent_msg, child_msg):
        parent_np = rnp.numpify(parent_msg)
        child_np = rnp.numpify(child_msg)
        parent_xyz = parent_np["xyz"].reshape(-1, 3).astype(np.float64)
        child_xyz = child_np["xyz"].reshape(-1, 3).astype(np.float64)
        parent_raw_count = len(parent_xyz)
        child_raw_count = len(child_xyz)
        parent_xyz = self.filter_roi(parent_xyz)
        child_xyz = self.filter_roi(child_xyz)

        self.parent_cloud = o3d.geometry.PointCloud()
        self.parent_cloud.points = o3d.utility.Vector3dVector(parent_xyz)
        orig_child = o3d.geometry.PointCloud()
        orig_child.points = o3d.utility.Vector3dVector(child_xyz)
        self.child_filtered = orig_child.voxel_down_sample(self.voxel_size)
        self.child_cloud = orig_child
        self.parent_frame = parent_msg.header.frame_id
        self.child_frame = child_msg.header.frame_id

        self.get_logger().info(
            f"Clouds: parent={parent_raw_count}->{len(parent_xyz)} "
            f"child={child_raw_count}->{len(child_xyz)}->{len(self.child_filtered.points)}"
        )
        self.run_calibration()

    def run_calibration(self):
        if self.parent_cloud is None or self.child_filtered is None:
            return

        self.parent_cloud.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(radius=self.ndt_resolution * 3, max_nn=30)
        )

        reg = o3d.pipelines.registration.registration_icp(
            self.child_filtered, self.parent_cloud,
            self.ndt_resolution, self.current_guess,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(
                relative_fitness=self.ndt_epsilon,
                relative_rmse=self.ndt_epsilon,
                max_iteration=self.ndt_iterations,
            ),
        )

        self.current_guess = reg.transformation
        x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(self.current_guess)

        self.get_logger().info(f"Converged: fitness={reg.fitness:.4f} rmse={reg.inlier_rmse:.4f}")
        self.get_logger().info(f"{self.child_frame} → {self.parent_frame}:")
        self.get_logger().info(f"  xyz = ({x:.6f}, {y:.6f}, {z:.6f})")
        self.get_logger().info(f"  rpy = ({roll:.6f}, {pitch:.6f}, {yaw:.6f}) rad")
        self.get_logger().info(f"  rpy = ({math.degrees(roll):.4f}, {math.degrees(pitch):.4f}, {math.degrees(yaw):.4f}) deg")
        self.get_logger().info(f"\n{self.current_guess}")
        self.get_logger().info("=" * 72)

        # Publish calibrated cloud (use standard create_cloud_xyz32)
        calib_cloud = o3d.geometry.PointCloud(self.child_cloud)
        calib_cloud.transform(self.current_guess)
        calib_np = np.asarray(calib_cloud.points).astype(np.float32)
        import sensor_msgs_py.point_cloud2 as pc2
        h = Header(stamp=self.get_clock().now().to_msg(), frame_id=self.parent_frame)
        msg = pc2.create_cloud_xyz32(h, calib_np)
        msg.header.frame_id = self.parent_frame
        self.calib_pub.publish(msg)

        # Broadcast TF
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.parent_frame
        t.child_frame_id = self.child_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        qx, qy, qz, qw = euler_to_quaternion(yaw, pitch, roll)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = NDTMultiLidarCalibrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
