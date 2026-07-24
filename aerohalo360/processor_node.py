"""
processor_node.py — ROS 2 感知处理节点。

数据来源: mavlink_node 转发的飞控状态 (不依赖 MAVROS)
姿态和地速用于管线增强 (姿态补偿 / 速度自适应 / 姿态联动自屏蔽)。

订阅:
  /livox/lidar/pointcloud   (PointCloud2)                — Mid-360 原始点云
  /aerohalo/attitude        (Vector3)                    — pitch,roll,yaw (deg)
  /aerohalo/groundspeed     (Float32MultiArray)          — 地速 (m/s)

发布:
  /aerohalo/distances        (Float32MultiArray[72])      — 障碍距离 (m)
  /aerohalo/filtered_cloud   (PointCloud2, 调试)          — 过滤后点云
  /aerohalo/status           (String)                     — 状态文本 + 统计
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Float32MultiArray, String, Header
from geometry_msgs.msg import Vector3

import numpy as np

from aerohalo360.pipeline import AeroHaloPipeline, FlightState, MAX_DISTANCE_M, NUM_SECTORS
from aerohalo360.config import load_config


class ProcessorNode(Node):
    """感知处理节点 — 把原始点云变成 72 个距离值。"""

    def __init__(self, config_path: str | None = None):
        super().__init__('aerohalo_processor')

        config = load_config(config_path)
        self._pipeline = AeroHaloPipeline.from_config(config)
        self._debug = config.get('debug', {})

        # QoS: livox_ros_driver2 默认 BEST_EFFORT
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10,
        )

        # ── 订阅 ──

        # 点云 (Livox)
        self._cloud_sub = self.create_subscription(
            PointCloud2, '/livox/lidar/pointcloud',
            self._cloud_callback, sensor_qos,
        )

        # 姿态 (来自 mavlink_node, 不依赖 MAVROS)
        self._att_sub = self.create_subscription(
            Vector3, '/aerohalo/attitude',
            self._attitude_callback, 10,
        )

        # 地速 (来自 mavlink_node)
        self._gs_sub = self.create_subscription(
            Float32MultiArray, '/aerohalo/groundspeed',
            self._groundspeed_callback, 10,
        )

        # ── 发布 ──

        self._dist_pub = self.create_publisher(
            Float32MultiArray, '/aerohalo/distances', 10,
        )

        if self._debug.get('publish_filtered_cloud', False):
            self._filtered_pub = self.create_publisher(
                PointCloud2, '/aerohalo/filtered_cloud', 10,
            )
        else:
            self._filtered_pub = None

        self._status_pub = self.create_publisher(
            String, '/aerohalo/status', 10,
        )

        # 状态
        self._flight_state = FlightState()
        self._last_cloud_time = self.get_clock().now()

        self.get_logger().info("AeroHalo360 ProcessorNode started")
        self.get_logger().info(
            f"  adaptive range: {config.get('speed_adaptive', {}).get('enable', True)}"
        )
        self.get_logger().info(
            f"  attitude compensation: "
            f"{config.get('attitude_compensation', {}).get('enable', True)}"
        )
        self.get_logger().info(
            f"  tag filter: {config.get('tag_filter', {}).get('enable', True)}"
        )

    # ── 回调: 飞控状态 (来自 mavlink_node) ─────────────

    def _attitude_callback(self, msg: Vector3):
        """姿态更新: msg.x=pitch_deg, msg.y=roll_deg, msg.z=yaw_deg。"""
        self._flight_state.pitch_deg = msg.x
        self._flight_state.roll_deg = msg.y

    def _groundspeed_callback(self, msg: Float32MultiArray):
        """地速更新: msg.data[0]=groundspeed (m/s)。"""
        if len(msg.data) > 0:
            self._flight_state.groundspeed_ms = float(msg.data[0])

    # ── 回调: 点云 ─────────────────────────────────────

    def _cloud_callback(self, msg: PointCloud2):
        """处理每一帧点云。"""
        t_start = time.perf_counter()

        # 更新管线状态
        self._pipeline.update_state(self._flight_state)

        # PointCloud2 → numpy
        try:
            field_names = ['x', 'y', 'z']
            has_tag = 'tag' in {f.name for f in msg.fields}
            if has_tag:
                field_names.append('tag')

            gen = pc2.read_points(msg, field_names=field_names, skip_nans=True)

            if has_tag:
                pts_list, tag_list = [], []
                for p in gen:
                    pts_list.append([p[0], p[1], p[2]])
                    tag_list.append(p[3])
                points = np.array(pts_list, dtype=np.float32)
                tag = np.array(tag_list, dtype=np.uint8)
            else:
                points = np.array([p[:3] for p in gen], dtype=np.float32)
                tag = None
        except Exception as e:
            self.get_logger().error(f"Failed to parse point cloud: {e}")
            return

        # 运行管线
        try:
            filtered = self._pipeline.filter(points, tag)
            distances = self._pipeline.process(filtered)
        except Exception as e:
            self.get_logger().error(f"Pipeline error: {e}", throttle_duration_sec=5)
            return

        elapsed_ms = (time.perf_counter() - t_start) * 1000
        self._pipeline.stats.processing_time_ms = elapsed_ms
        self._last_cloud_time = self.get_clock().now()

        # 发布距离
        dist_msg = Float32MultiArray()
        dist_msg.data = distances.tolist()
        self._dist_pub.publish(dist_msg)

        # 发布过滤后点云 (调试)
        if self._filtered_pub is not None and len(filtered) > 0:
            header = Header()
            header.stamp = msg.header.stamp
            header.frame_id = msg.header.frame_id
            filtered_cloud = pc2.create_cloud_xyz32(header, filtered.tolist())
            self._filtered_pub.publish(filtered_cloud)

        # 发布状态
        stats = self._pipeline.stats
        status = (
            f"OK | raw={stats.raw_points} filtered={stats.filtered_points} "
            f"obstacles_in={stats.sectors_with_obstacle}/{NUM_SECTORS} sectors "
            f"time={elapsed_ms:.1f}ms "
            f"range={self._pipeline.current_max_range:.1f}m "
            f"gs={self._flight_state.groundspeed_ms:.1f}m/s "
            f"att={'Y' if stats.attitude_compensated else 'N'}"
        )
        self._status_pub.publish(String(data=status))
        self.get_logger().debug(status)


def main(args=None):
    rclpy.init(args=args)
    node = ProcessorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
