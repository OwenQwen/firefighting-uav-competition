import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import TrajectorySetpoint


def wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class EgoPx4Adapter(Node):

    def __init__(self):
        super().__init__('ego_px4_adapter')

        self.world_home = None
        self.px4_home = None

        self.latest_odom = None
        self.latest_px4 = None
        self.latest_cmd = None

        px4_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.create_subscription(
            Odometry,
            '/drone_0_visual_slam/odom',
            self.odom_callback,
            10
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.px4_callback,
            px4_qos
        )

        self.create_subscription(
            PositionCommand,
            '/drone_0_planning/pos_cmd',
            self.cmd_callback,
            10
        )

        # 这里只发布“预览”，绝不会控制 PX4
        self.preview_pub = self.create_publisher(
            TrajectorySetpoint,
            '/ego_px4_adapter/trajectory_setpoint_preview',
            10
        )

        self.timer = self.create_timer(0.02, self.timer_callback)

        self.print_counter = 0

        self.get_logger().info(
            'EGO-PX4 adapter started in PREVIEW ONLY mode.'
        )

    def odom_callback(self, msg):
        self.latest_odom = msg

        if self.world_home is None:
            p = msg.pose.pose.position
            self.world_home = (p.x, p.y, p.z)

            self.get_logger().info(
                f'World home captured: '
                f'ENU=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})'
            )

    def px4_callback(self, msg):
        self.latest_px4 = msg

        if not msg.xy_valid or not msg.z_valid:
            return

        if self.px4_home is None:
            self.px4_home = (msg.x, msg.y, msg.z)

            self.get_logger().info(
                f'PX4 home captured: '
                f'NED=({msg.x:.3f}, {msg.y:.3f}, {msg.z:.3f})'
            )

    def cmd_callback(self, msg):
        self.latest_cmd = msg

    def timer_callback(self):
        if self.world_home is None:
            return

        if self.px4_home is None:
            return

        if self.latest_cmd is None:
            return

        cmd = self.latest_cmd

        wx0, wy0, wz0 = self.world_home
        px0, py0, pz0 = self.px4_home

        # code is written by cjlu_AirSport_mc_24oyld
        # EGO world ENU displacement
        de = cmd.position.x - wx0
        dn = cmd.position.y - wy0
        du = cmd.position.z - wz0

        # ENU -> NED
        ned_x = px0 + dn
        ned_y = py0 + de
        ned_z = pz0 - du

        vel_n = cmd.velocity.y
        vel_e = cmd.velocity.x
        vel_d = -cmd.velocity.z

        acc_n = cmd.acceleration.y
        acc_e = cmd.acceleration.x
        acc_d = -cmd.acceleration.z

        # ENU yaw:
        # 0 = East, positive CCW
        #
        # PX4 NED yaw:
        # 0 = North
        yaw_ned = wrap_pi(math.pi / 2.0 - cmd.yaw)
        yawspeed_ned = -cmd.yaw_dot

        msg = TrajectorySetpoint()

        msg.position = [
            float(ned_x),
            float(ned_y),
            float(ned_z)
        ]

        msg.velocity = [
            float(vel_n),
            float(vel_e),
            float(vel_d)
        ]

        msg.acceleration = [
            float(acc_n),
            float(acc_e),
            float(acc_d)
        ]

        msg.yaw = float(yaw_ned)
        msg.yawspeed = float(yawspeed_ned)

        self.preview_pub.publish(msg)

        self.print_counter += 1

        if self.print_counter >= 50:
            self.print_counter = 0

            self.get_logger().info(
                '\n'
                f'EGO world ENU : '
                f'({cmd.position.x:.3f}, '
                f'{cmd.position.y:.3f}, '
                f'{cmd.position.z:.3f})\n'
                f'Relative ENU  : '
                f'E={de:.3f}, N={dn:.3f}, U={du:.3f}\n'
                f'PX4 target NED: '
                f'N={ned_x:.3f}, E={ned_y:.3f}, D={ned_z:.3f}\n'
                f'Yaw ENU={cmd.yaw:.3f} '
                f'-> NED={yaw_ned:.3f}'
            )


def main(args=None):
    rclpy.init(args=args)

    node = EgoPx4Adapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
