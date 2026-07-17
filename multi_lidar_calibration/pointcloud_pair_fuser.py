#!/usr/bin/env python3
"""Synchronize, transform, and merge two PointCloud2 streams into one frame."""

import math
from collections import deque

import numpy as np
import rclpy
import ros2_numpy as rnp
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def rotation_matrix_from_ypr(yaw, pitch, roll):
    """Return the active Z-Y-X rotation matrix for the supplied Euler angles."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


class PointCloudPairFuser(Node):
    """Fuse source2 into source1's frame using a fixed source1<-source2 transform."""

    def __init__(self):
        super().__init__("pointcloud_pair_fuser")

        self.declare_parameter("source1_topic", "/rslidar_points1")
        self.declare_parameter("source2_topic", "/rslidar_points2")
        self.declare_parameter("output_topic", "/rslidar_points12_fused")
        self.declare_parameter("output_frame", "rslidar1_link")
        self.declare_parameter("sync_queue_size", 10)
        self.declare_parameter("sync_slop_sec", 0.1)
        self.declare_parameter("sync_mode", "header")
        self.declare_parameter("source2_to_source1_x", -2.64744413)
        self.declare_parameter("source2_to_source1_y", 2.47252833)
        self.declare_parameter("source2_to_source1_z", -0.18256506)
        self.declare_parameter("source2_to_source1_yaw", 1.590497)
        self.declare_parameter("source2_to_source1_pitch", 0.037030)
        self.declare_parameter("source2_to_source1_roll", -0.059873)

        source1_topic = self.get_parameter("source1_topic").value
        source2_topic = self.get_parameter("source2_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.output_frame = self.get_parameter("output_frame").value
        sync_queue_size = self.get_parameter("sync_queue_size").value
        sync_slop_sec = self.get_parameter("sync_slop_sec").value
        self.sync_mode = self.get_parameter("sync_mode").value
        if self.sync_mode not in ("header", "arrival"):
            raise ValueError("sync_mode must be 'header' or 'arrival'")
        translation = np.array([
            self.get_parameter("source2_to_source1_x").value,
            self.get_parameter("source2_to_source1_y").value,
            self.get_parameter("source2_to_source1_z").value,
        ], dtype=np.float64)
        self.rotation = rotation_matrix_from_ypr(
            self.get_parameter("source2_to_source1_yaw").value,
            self.get_parameter("source2_to_source1_pitch").value,
            self.get_parameter("source2_to_source1_roll").value,
        )
        self.translation = translation

        if self.sync_mode == "header":
            self.source1_sub = Subscriber(
                self, PointCloud2, source1_topic, qos_profile=qos_profile_sensor_data
            )
            self.source2_sub = Subscriber(
                self, PointCloud2, source2_topic, qos_profile=qos_profile_sensor_data
            )
            self.sync = ApproximateTimeSynchronizer(
                [self.source1_sub, self.source2_sub],
                queue_size=sync_queue_size,
                slop=sync_slop_sec,
            )
            self.sync.registerCallback(self.callback)
        else:
            self.source1_arrival_queue = deque(maxlen=sync_queue_size)
            self.source2_arrival_queue = deque(maxlen=sync_queue_size)
            self.source1_sub = self.create_subscription(
                PointCloud2, source1_topic, self.source1_arrival_callback,
                qos_profile_sensor_data,
            )
            self.source2_sub = self.create_subscription(
                PointCloud2, source2_topic, self.source2_arrival_callback,
                qos_profile_sensor_data,
            )
        self.publisher = self.create_publisher(PointCloud2, output_topic, 10)
        self.fused_count = 0

        self.get_logger().info(
            f"Fusing {source1_topic} + {source2_topic} into {output_topic}; "
            f"frame={self.output_frame}, sync={self.sync_mode}, "
            f"source1<-source2 xyz={translation.tolist()}"
        )

    @staticmethod
    def xyz_from_message(message):
        xyz = rnp.numpify(message)["xyz"].reshape(-1, 3).astype(np.float64)
        return xyz[np.isfinite(xyz).all(axis=1)]

    def source1_arrival_callback(self, message):
        self.source1_arrival_queue.append(message)
        self.try_arrival_pair()

    def source2_arrival_callback(self, message):
        self.source2_arrival_queue.append(message)
        self.try_arrival_pair()

    def try_arrival_pair(self):
        while self.source1_arrival_queue and self.source2_arrival_queue:
            self.callback(
                self.source1_arrival_queue.popleft(),
                self.source2_arrival_queue.popleft(),
            )

    def callback(self, source1_msg, source2_msg):
        source1_xyz = self.xyz_from_message(source1_msg)
        source2_xyz = self.xyz_from_message(source2_msg)
        source2_in_source1 = source2_xyz @ self.rotation.T + self.translation
        fused_xyz = np.concatenate((source1_xyz, source2_in_source1), axis=0)

        # Keep source1's original stamp so the next calibration stage can match it
        # directly to the reference cloud using header timestamps.
        header = Header(stamp=source1_msg.header.stamp, frame_id=self.output_frame)
        self.publisher.publish(
            point_cloud2.create_cloud_xyz32(header, fused_xyz.astype(np.float32))
        )
        self.fused_count += 1
        if self.fused_count % 10 == 0:
            self.get_logger().info(
                f"Published {self.fused_count} fused clouds; "
                f"points={len(fused_xyz)}"
            )


def main():
    rclpy.init()
    node = PointCloudPairFuser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
