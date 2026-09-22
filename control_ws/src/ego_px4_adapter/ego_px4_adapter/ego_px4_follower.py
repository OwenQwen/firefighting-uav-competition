#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)

from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger

from quadrotor_msgs.msg import PositionCommand

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)


class EgoPx4Follower(Node):

    def __init__(self):
        super().__init__('ego_px4_follower')

        # =========================
        # Parameters
        # =========================
        self.declare_parameter(
            'ego_cmd_topic',
            '/drone_0_planning/pos_cmd'
        )

        self.declare_parameter(
            'world_odom_topic',
            '/sim/odom'
        )

        self.declare_parameter(
            'cmd_timeout',
            0.5
        )

        self.declare_parameter(
            'prestream_time',
            2.0
        )

        self.ego_cmd_topic = self.get_parameter(
            'ego_cmd_topic'
        ).value

        self.world_odom_topic = self.get_parameter(
            'world_odom_topic'
        ).value

        self.cmd_timeout = float(
            self.get_parameter('cmd_timeout').value
        )

        self.prestream_time = float(
            self.get_parameter('prestream_time').value
        )

        # =========================
        # PX4 QoS
        # =========================
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # =========================
        # Subscribers
        # =========================
        self.create_subscription(
            Odometry,
            self.world_odom_topic,
            self.odom_callback,
            10,
        )

        self.create_subscription(
            PositionCommand,
            self.ego_cmd_topic,
            self.ego_cmd_callback,
            10,
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.local_position_callback,
            px4_qos,
        )

        self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v1',
            self.vehicle_status_callback,
            px4_qos,
        )

        # =========================
        # Publishers
        # =========================
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            10,
        )

        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            10,
        )

        self.command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            10,
        )

        # =========================
        # Services
        # =========================
        self.create_service(
            Trigger,
            '/ego_px4_follower/start',
            self.start_callback,
        )

        self.create_service(
            Trigger,
            '/ego_px4_follower/abort',
            self.abort_callback,
        )

        # =========================
        # Runtime state
        # =========================
        self.state = 'IDLE'

        self.odom = None
        self.local_pos = None
        self.vehicle_status = None
        self.ego_cmd = None

        self.last_ego_cmd_time = None

        # Gazebo / EGO world frame origin at START
        self.world_home = None

        # PX4 local NED origin at START
        self.px4_home = None

        self.prestream_start = None

        self.last_target = None

        # PX4 requires continuous offboard messages.
        # 50 Hz is conservative and well above the required minimum.
        self.timer = self.create_timer(
            0.02,
            self.timer_callback,
        )

        self.get_logger().info(
            'EGO PX4 follower started.'
        )

        self.get_logger().info(
            'State = IDLE. Waiting for /ego_px4_follower/start'
        )

    # ============================================================
    # Callbacks
    # ============================================================

    def odom_callback(self, msg):
        self.odom = msg

    def local_position_callback(self, msg):
        self.local_pos = msg

    def vehicle_status_callback(self, msg):
        self.vehicle_status = msg

    def ego_cmd_callback(self, msg):
        self.ego_cmd = msg
        self.last_ego_cmd_time = self.get_clock().now()

    # ============================================================
    # Utility
    # ============================================================

    def timestamp_us(self):
        return int(
            self.get_clock().now().nanoseconds / 1000
        )

    def px4_position_valid(self):

        if self.local_pos is None:
            return False

        return (
            self.local_pos.xy_valid
            and self.local_pos.z_valid
            and self.local_pos.v_xy_valid
            and self.local_pos.v_z_valid
            and not self.local_pos.dead_reckoning
        )

    def ego_cmd_is_fresh(self):

        if self.ego_cmd is None:
            return False

        if self.last_ego_cmd_time is None:
            return False

        dt = (
            self.get_clock().now()
            - self.last_ego_cmd_time
        ).nanoseconds * 1e-9

        return dt < self.cmd_timeout

    # ============================================================
    # Coordinate conversion
    #
    # EGO / Gazebo:
    #   ENU
    #   x = East
    #   y = North
    #   z = Up
    #
    # PX4:
    #   NED
    #   x = North
    #   y = East
    #   z = Down
    #
    # Hence:
    #
    #   N = +ENU_y
    #   E = +ENU_x
    #   D = -ENU_z
    #
    # Both origins are locked at START.
    # ============================================================

    def ego_to_px4(self, cmd):

        wx, wy, wz = self.world_home
        pn0, pe0, pd0 = self.px4_home

        # Position relative to takeoff/start point
        east = cmd.position.x - wx
        north = cmd.position.y - wy
        up = cmd.position.z - wz

        pn = pn0 + north
        pe = pe0 + east
        pd = pd0 - up

        # Velocity ENU -> NED
        vn = cmd.velocity.y
        ve = cmd.velocity.x
        vd = -cmd.velocity.z

        # Acceleration ENU -> NED
        an = cmd.acceleration.y
        ae = cmd.acceleration.x
        ad = -cmd.acceleration.z

        return (
            pn, pe, pd,
            vn, ve, vd,
            an, ae, ad,
        )

    # ============================================================
    # PX4 publishers
    # ============================================================

    def publish_offboard_mode(self):

        msg = OffboardControlMode()

        msg.timestamp = self.timestamp_us()

        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False

        # Some px4_msgs versions contain these fields.
        if hasattr(msg, 'thrust_and_torque'):
            msg.thrust_and_torque = False

        if hasattr(msg, 'direct_actuator'):
            msg.direct_actuator = False

        self.offboard_pub.publish(msg)

    def publish_setpoint(
        self,
        pn,
        pe,
        pd,
        vn=math.nan,
        ve=math.nan,
        vd=math.nan,
        an=math.nan,
        ae=math.nan,
        ad=math.nan,
    ):

        msg = TrajectorySetpoint()

        msg.timestamp = self.timestamp_us()

        msg.position = [
            float(pn),
            float(pe),
            float(pd),
        ]

        msg.velocity = [
            float(vn),
            float(ve),
            float(vd),
        ]

        msg.acceleration = [
            float(an),
            float(ae),
            float(ad),
        ]

        # We deliberately do not control yaw yet.
        msg.yaw = math.nan
        msg.yawspeed = math.nan

        self.setpoint_pub.publish(msg)

        self.last_target = (
            pn,
            pe,
            pd,
        )

    def publish_vehicle_command(
        self,
        command,
        param1=0.0,
        param2=0.0,
    ):

        msg = VehicleCommand()

        msg.timestamp = self.timestamp_us()

        msg.param1 = float(param1)
        msg.param2 = float(param2)

        msg.command = command

        msg.target_system = 1
        msg.target_component = 1

        msg.source_system = 1
        msg.source_component = 1

        msg.from_external = True

        self.command_pub.publish(msg)

    def enter_offboard(self):

        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            1.0,
            6.0,
        )

    def arm(self):

        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            1.0,
            0.0,
        )

    def land(self):

        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
        )

    # ============================================================
    # Services
    # ============================================================

    def start_callback(self, request, response):

        if self.state != 'IDLE':
            response.success = False
            response.message = (
                f'Follower state is {self.state}, not IDLE.'
            )
            return response

        if self.odom is None:
            response.success = False
            response.message = 'No /sim/odom received.'
            return response

        if not self.px4_position_valid():
            response.success = False
            response.message = (
                'PX4 local position invalid or dead reckoning.'
            )
            return response

        p = self.odom.pose.pose.position

        self.world_home = (
            float(p.x),
            float(p.y),
            float(p.z),
        )

        self.px4_home = (
            float(self.local_pos.x),
            float(self.local_pos.y),
            float(self.local_pos.z),
        )

        self.prestream_start = self.get_clock().now()

        self.state = 'PRESTREAM'

        self.get_logger().info(
            '=============================='
        )

        self.get_logger().info(
            f'WORLD HOME ENU = '
            f'({self.world_home[0]:.3f}, '
            f'{self.world_home[1]:.3f}, '
            f'{self.world_home[2]:.3f})'
        )

        self.get_logger().info(
            f'PX4 HOME NED = '
            f'({self.px4_home[0]:.3f}, '
            f'{self.px4_home[1]:.3f}, '
            f'{self.px4_home[2]:.3f})'
        )

        self.get_logger().info(
            'PRESTREAM started.'
        )

        response.success = True
        response.message = (
            'EGO follower PRESTREAM started.'
        )

        return response

    def abort_callback(self, request, response):

        if self.state == 'IDLE':
            response.success = True
            response.message = 'Already IDLE.'
            return response

        self.get_logger().warn(
            'ABORT requested -> PX4 NAV_LAND'
        )

        self.land()

        self.state = 'LANDING'

        response.success = True
        response.message = 'NAV_LAND requested.'

        return response

    # ============================================================
    # Main loop
    # ============================================================

    def timer_callback(self):

        if self.state == 'IDLE':
            return

        if self.state == 'LANDING':
            return

        self.publish_offboard_mode()

        # --------------------------------------------------------
        # PRESTREAM
        #
        # Hold current PX4 position for 2 seconds before requesting
        # Offboard and arming.
        # --------------------------------------------------------

        if self.state == 'PRESTREAM':

            pn, pe, pd = self.px4_home

            self.publish_setpoint(
                pn,
                pe,
                pd,
            )

            elapsed = (
                self.get_clock().now()
                - self.prestream_start
            ).nanoseconds * 1e-9

            if elapsed >= self.prestream_time:

                self.get_logger().info(
                    'PRESTREAM complete.'
                )

                self.get_logger().info(
                    'Requesting OFFBOARD + ARM.'
                )

                self.enter_offboard()
                self.arm()

                self.state = 'FOLLOW'

                self.get_logger().info(
                    'State = FOLLOW'
                )

            return

        # --------------------------------------------------------
        # FOLLOW
        # --------------------------------------------------------

        if self.state == 'FOLLOW':

            if not self.px4_position_valid():

                self.get_logger().error(
                    'PX4 local position invalid. '
                    'Requesting LAND.'
                )

                self.land()
                self.state = 'LANDING'
                return

            if self.ego_cmd_is_fresh():

                (
                    pn, pe, pd,
                    vn, ve, vd,
                    an, ae, ad,
                ) = self.ego_to_px4(
                    self.ego_cmd
                )

                self.publish_setpoint(
                    pn,
                    pe,
                    pd,
                    vn,
                    ve,
                    vd,
                    an,
                    ae,
                    ad,
                )

            else:
		# If EGO has finished publishing the trajectory,
    		# hold the final commanded target.
    		if self.last_target is not None:

        	    pn, pe, pd = self.last_target

    		else：

        	    # No EGO trajectory has ever been received:
        	    # simply hold the current aircraft position.
        	    pn = float(self.local_pos.x)
        	    pe = float(self.local_pos.y)
        	    pd = float(self.local_pos.z)

    		self.publish_setpoint(
        	    pn,
        	    pe,
        	    pd,
    		)


def main(args=None):

    rclpy.init(args=args)

    node = EgoPx4Follower()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
