import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)


class HoverTest(Node):

    def __init__(self):
        super().__init__('px4_hover_test')

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.local_pos = None
        self.home = None

        self.counter = 0
        self.command_sent = False

        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            qos
        )

        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos
        )

        self.command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            qos
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.local_position_callback,
            qos
        )

        # 20 Hz
        self.timer = self.create_timer(
            0.05,
            self.timer_callback
        )

        self.get_logger().info(
            'PX4 HOVER TEST started. Waiting for valid local position...'
        )

    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def local_position_callback(self, msg):
        self.local_pos = msg

        if self.home is None:
            if (
                msg.xy_valid and
                msg.z_valid and
                msg.v_xy_valid and
                msg.v_z_valid
            ):
                self.home = (
                    float(msg.x),
                    float(msg.y),
                    float(msg.z)
                )

                self.get_logger().info(
                    f'Captured PX4 home NED: '
                    f'N={msg.x:.3f}, '
                    f'E={msg.y:.3f}, '
                    f'D={msg.z:.3f}'
                )

    def publish_offboard_mode(self):
        msg = OffboardControlMode()

        msg.timestamp = self.now_us()

        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.thrust_and_torque = False
        msg.direct_actuator = False

        self.offboard_pub.publish(msg)

    # code is written by cjlu_AirSport_mc_24oyld
    def publish_hover_setpoint(self):
        if self.home is None:
            return

        n, e, d = self.home

        msg = TrajectorySetpoint()

        msg.timestamp = self.now_us()

        # 保持水平位置，只上升 0.5 m
        msg.position = [
            n,
            e,
            d - 0.5
        ]

        msg.velocity = [
            math.nan,
            math.nan,
            math.nan
        ]

        msg.acceleration = [
            math.nan,
            math.nan,
            math.nan
        ]

        msg.jerk = [
            math.nan,
            math.nan,
            math.nan
        ]

        # 第一次测试不控制航向
        msg.yaw = math.nan
        msg.yawspeed = math.nan

        self.setpoint_pub.publish(msg)

    def send_vehicle_command(
        self,
        command,
        param1=0.0,
        param2=0.0
    ):
        msg = VehicleCommand()

        msg.timestamp = self.now_us()

        msg.param1 = float(param1)
        msg.param2 = float(param2)

        msg.command = command

        msg.target_system = 1
        msg.target_component = 1

        msg.source_system = 1
        msg.source_component = 1

        msg.from_external = True

        self.command_pub.publish(msg)

    def timer_callback(self):

        if self.home is None:
            return

        # 从一开始就持续发 proof-of-life + setpoint
        self.publish_offboard_mode()
        self.publish_hover_setpoint()

        self.counter += 1

        # 20Hz × 40 = 2秒
        if self.counter == 40 and not self.command_sent:

            self.get_logger().info(
                '2 s setpoint stream complete -> requesting OFFBOARD'
            )

            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                1.0,
                6.0
            )

        # 再等约0.5秒再arm
        if self.counter == 50 and not self.command_sent:

            self.get_logger().info(
                'Requesting ARM'
            )

            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                1.0,
                0.0
            )

            self.command_sent = True


def main(args=None):
    rclpy.init(args=args)

    node = HoverTest()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
