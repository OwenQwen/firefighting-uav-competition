import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
    qos_profile_sensor_data,
)

from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry


class LioPx4Bridge(Node):

    def __init__(self):
        super().__init__('lio_px4_bridge')

        self.declare_parameter('input_topic', '/Odometry')
        self.declare_parameter(
            'output_topic',
            '/fmu/in/vehicle_visual_odometry'
        )

        self.declare_parameter('default_position_variance', 0.02)
        self.declare_parameter('default_orientation_variance', 0.01)
        self.declare_parameter('default_velocity_variance', 0.05)

        input_topic = self.get_parameter(
            'input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.publisher = self.create_publisher(
            VehicleOdometry,
            output_topic,
            px4_qos,
        )

        self.subscription = self.create_subscription(
            Odometry,
            input_topic,
            self.odom_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'FAST-LIO -> PX4 bridge: '
            f'{input_topic} -> {output_topic}'
        )

    def variance_or_default(self, value, default):
        if math.isfinite(value) and value > 0.0:
            return float(value)
        return float(default)

    def odom_callback(self, odom):
        msg = VehicleOdometry()

        # PX4 ROS 2 examples use ROS clock converted to microseconds.
        # Use bridge receive time for both fields to avoid mixing
        # FAST-LIO/Livox and PX4 clock domains.
        now_us = self.get_clock().now().nanoseconds // 1000

        msg.timestamp = now_us
        msg.timestamp_sample = now_us

        # FAST-LIO / ROS body/world convention:
        #   X forward, Y left, Z up
        #
        # PX4 external odometry:
        #   X forward, Y right, Z down
        #
        # FLU -> FRD:
        #   x' =  x
        #   y' = -y
        #   z' = -z
        msg.pose_frame = VehicleOdometry.POSE_FRAME_FRD

        msg.position = [
            float(odom.pose.pose.position.x),
            float(-odom.pose.pose.position.y),
            float(-odom.pose.pose.position.z),
        ]

        # ROS quaternion order: x, y, z, w
        # PX4 order:            w, x, y, z
        #
        # Changing both world and body basis FLU -> FRD:
        # q_frd = [w, x, -y, -z]
        q = odom.pose.pose.orientation

        msg.q = [
            float(q.w),
            float(q.x),
            float(-q.y),
            float(-q.z),
        ]

        # nav_msgs/Odometry twist is expressed in child_frame_id.
        # Convert body FLU velocity to body FRD.
        msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD

        msg.velocity = [
            float(odom.twist.twist.linear.x),
            float(-odom.twist.twist.linear.y),
            float(-odom.twist.twist.linear.z),
        ]

        msg.angular_velocity = [
            float(odom.twist.twist.angular.x),
            float(-odom.twist.twist.angular.y),
            float(-odom.twist.twist.angular.z),
        ]

        pos_default = self.get_parameter(
            'default_position_variance'
        ).value

        ori_default = self.get_parameter(
            'default_orientation_variance'
        ).value

        vel_default = self.get_parameter(
            'default_velocity_variance'
        ).value

        pcov = odom.pose.covariance
        tcov = odom.twist.covariance

        msg.position_variance = [
            self.variance_or_default(pcov[0], pos_default),
            self.variance_or_default(pcov[7], pos_default),
            self.variance_or_default(pcov[14], pos_default),
        ]

        msg.orientation_variance = [
            self.variance_or_default(pcov[21], ori_default),
            self.variance_or_default(pcov[28], ori_default),
            self.variance_or_default(pcov[35], ori_default),
        ]

        msg.velocity_variance = [
            self.variance_or_default(tcov[0], vel_default),
            self.variance_or_default(tcov[7], vel_default),
            self.variance_or_default(tcov[14], vel_default),
        ]

        msg.reset_counter = 0
        msg.quality = 100

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = LioPx4Bridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
