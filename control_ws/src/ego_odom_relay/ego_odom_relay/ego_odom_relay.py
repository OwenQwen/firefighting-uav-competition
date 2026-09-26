import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry


class EgoOdomRelay(Node):

    def __init__(self):
        super().__init__('ego_odom_relay')

        self.declare_parameter('input_topic', '/Odometry')
        self.declare_parameter(
            'output_topic',
            '/drone_0_visual_slam/odom'
        )

        input_topic = self.get_parameter(
            'input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.publisher = self.create_publisher(
            Odometry,
            output_topic,
            20,
        )

        self.subscription = self.create_subscription(
            Odometry,
            input_topic,
            self.callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'EGO odom relay: {input_topic} -> {output_topic}'
        )

    def callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = EgoOdomRelay()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
