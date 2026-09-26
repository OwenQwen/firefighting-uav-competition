import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import PointCloud2


class EgoCloudRelay(Node):

    def __init__(self):
        super().__init__('ego_cloud_relay')

        self.declare_parameter(
            'input_topic',
            '/cloud_registered'
        )

        self.declare_parameter(
            'output_topic',
            '/drone_0_pcl_render_node/cloud'
        )

        input_topic = self.get_parameter(
            'input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.publisher = self.create_publisher(
            PointCloud2,
            output_topic,
            10,
        )

        self.subscription = self.create_subscription(
            PointCloud2,
            input_topic,
            self.callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f'EGO cloud relay: {input_topic} -> {output_topic}'
        )

    def callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = EgoCloudRelay()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
