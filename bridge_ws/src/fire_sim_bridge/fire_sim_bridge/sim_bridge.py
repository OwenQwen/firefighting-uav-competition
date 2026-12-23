import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class FireSimBridge(Node):
    def __init__(self):
        super().__init__('fire_sim_bridge')

        self.lidar_offset = np.array([0.0, 0.0, 0.12], dtype=np.float64)
        self.latest_odom = None
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Odometry,
            '/sim/odom',
            self.odom_callback,
            20
        )

        self.create_subscription(
            PointCloud2,
            '/sim/mid360/points',
            self.cloud_callback,
            qos_profile_sensor_data
        )

        self.odom_pub = self.create_publisher(
            Odometry,
            '/drone_0_visual_slam/odom',
            20
        )

        self.cloud_pub = self.create_publisher(
            PointCloud2,
            '/drone_0_pcl_render_node/cloud',
            10
        )

        self.get_logger().info(
            'Fire simulation bridge started: '
            '/sim/odom + /sim/mid360/points -> EGO topics'
        )

    def odom_callback(self, msg):
        self.latest_odom = msg
        self.odom_pub.publish(msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = 'world'
        tf_msg.child_frame_id = 'base_link'

        tf_msg.transform.translation.x = msg.pose.pose.position.x
        tf_msg.transform.translation.y = msg.pose.pose.position.y
        tf_msg.transform.translation.z = msg.pose.pose.position.z
        tf_msg.transform.rotation = msg.pose.pose.orientation

        self.tf_broadcaster.sendTransform(tf_msg)

    @staticmethod
    def quat_to_rot(q):
        x = q.x
        y = q.y
        z = q.z
        w = q.w

        return np.array([
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w)
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w)
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y)
            ]
        ], dtype=np.float64)

    def cloud_callback(self, msg):
        if self.latest_odom is None:
            return

        try:
            points = point_cloud2.read_points_numpy(
                msg,
                field_names=['x', 'y', 'z'],
                skip_nans=True
            )

            if len(points) == 0:
                return

            points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
            points = points[np.isfinite(points).all(axis=1)]

            if len(points) == 0:
                return

            pose = self.latest_odom.pose.pose
            rotation = self.quat_to_rot(pose.orientation)

            translation = np.array([
                pose.position.x,
                pose.position.y,
                pose.position.z
            ], dtype=np.float64)

            # code is written by cjlu_AirSport_mc_24oyld
            points_body = points + self.lidar_offset
            points_world = points_body @ rotation.T + translation

            header = Header()
            header.stamp = msg.header.stamp
            header.frame_id = 'world'

            cloud_world = point_cloud2.create_cloud_xyz32(
                header,
                points_world.astype(np.float32)
            )

            self.cloud_pub.publish(cloud_world)

        except Exception as exc:
            self.get_logger().error(
                f'Point cloud transform failed: {exc}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = FireSimBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
