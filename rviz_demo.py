#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Header, ColorRGBA
from geometry_msgs.msg import Pose, Point, Quaternion, Vector3, TransformStamped
from visualization_msgs.msg import Marker
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

import tf2_ros


class RvizGuaranteedDemo(Node):
    def __init__(self):
        super().__init__('rviz_guaranteed_demo')

        # ---- Publishers ----
        # Marker: default reliable QoS (good for RViz)
        self.marker_pub = self.create_publisher(Marker, 'demo/marker', 10)
        # PointCloud2: sensor-data QoS (best effort) – matches typical sensor streams
        self.pc_pub = self.create_publisher(PointCloud2, 'demo/points', qos_profile_sensor_data)

        # ---- Static TF: map -> demo (identity) so Fixed Frame 'map' is valid ----
        self.tf_static = tf2_ros.StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'demo'
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_static.sendTransform(t)

        # ---- Timer (10 Hz) ----
        self.timer = self.create_timer(0.1, self._on_timer)

        # Prebuild PointCloud2 fields (x,y,z float32)
        self.pc_fields = [
            PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
        ]

        self.get_logger().info(
            "Publishing Marker on /demo/marker and PointCloud2 on /demo/points "
            "(frame: demo; static TF map->demo published). Set RViz Fixed Frame to 'map'."
        )

    def _on_timer(self):
        now = self.get_clock().now().to_msg()

        # -------- Marker: big green cube at origin of 'demo' --------
        marker = Marker()
        marker.header.frame_id = 'demo'
        marker.header.stamp = now
        marker.ns = 'demo'
        marker.id = 1
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = Pose(
            position=Point(x=0.0, y=0.0, z=0.5),
            orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
        )
        marker.scale = Vector3(x=1.0, y=1.0, z=1.0)
        marker.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=0.9)
        self.marker_pub.publish(marker)

        # -------- PointCloud2: spinning cube of points around origin --------
        t = self.get_clock().now().nanoseconds * 1e-9
        N = 12           # 12^3 = 1728 pts (bump up if you want denser)
        span = 0.6       # cube side length around origin
        pts = []
        cs, sn = math.cos(0.5 * t), math.sin(0.5 * t)
        for i in range(N):
            x0 = (i / (N - 1) - 0.5) * span
            for j in range(N):
                y0 = (j / (N - 1) - 0.5) * span
                for k in range(N):
                    z0 = (k / (N - 1) - 0.5) * span
                    # slow spin about Z so you notice motion
                    xr = cs * x0 - sn * y0
                    yr = sn * x0 + cs * y0
                    pts.append((xr, yr, z0))

        header = Header(stamp=now, frame_id='demo')
        pc_msg = point_cloud2.create_cloud(header, self.pc_fields, pts)
        self.pc_pub.publish(pc_msg)


def main():
    rclpy.init()
    node = RvizGuaranteedDemo()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
