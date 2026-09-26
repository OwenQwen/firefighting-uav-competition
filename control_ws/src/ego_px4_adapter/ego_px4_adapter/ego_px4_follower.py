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

        self.declare_parameter(
            'takeoff_height',
            0.5
        )

        self.declare_parameter(
            'takeoff_tolerance',
            0.08
        )

        self.declare_parameter(
            'takeoff_xy_tolerance',
            0.15
        )

        self.declare_parameter(
            'takeoff_stable_time',
            1.0
        )

        self.declare_parameter(
            'offboard_arm_timeout',
            5.0
        )

        self.declare_parameter(
            'vehicle_local_position_topic',
            '/fmu/out/vehicle_local_position'
        )

        self.declare_parameter(
            'vehicle_status_topic',
            '/fmu/out/vehicle_status_v1'
        )

        self.declare_parameter(
            'offboard_control_mode_topic',
            '/fmu/in/offboard_control_mode'
        )

        self.declare_parameter(
            'trajectory_setpoint_topic',
            '/fmu/in/trajectory_setpoint'
        )

        self.declare_parameter(
            'vehicle_command_topic',
            '/fmu/in/vehicle_command'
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

        self.takeoff_height = float(
            self.get_parameter('takeoff_height').value
        )

        self.takeoff_tolerance = float(
            self.get_parameter('takeoff_tolerance').value
        )

        self.takeoff_xy_tolerance = float(
            self.get_parameter('takeoff_xy_tolerance').value
        )

        self.takeoff_stable_time = float(
            self.get_parameter('takeoff_stable_time').value
        )

        self.offboard_arm_timeout = float(
            self.get_parameter('offboard_arm_timeout').value
        )

        self.vehicle_local_position_topic = self.get_parameter(
            'vehicle_local_position_topic'
        ).value

        self.vehicle_status_topic = self.get_parameter(
            'vehicle_status_topic'
        ).value

        self.offboard_control_mode_topic = self.get_parameter(
            'offboard_control_mode_topic'
        ).value

        self.trajectory_setpoint_topic = self.get_parameter(
            'trajectory_setpoint_topic'
        ).value

        self.vehicle_command_topic = self.get_parameter(
            'vehicle_command_topic'
        ).value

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
            self.vehicle_local_position_topic,
            self.local_position_callback,
            px4_qos,
        )

        self.create_subscription(
            VehicleStatus,
            self.vehicle_status_topic,
            self.vehicle_status_callback,
            px4_qos,
        )

        # =========================
        # Publishers
        # =========================
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            self.offboard_control_mode_topic,
            10,
        )

        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            self.trajectory_setpoint_topic,
            10,
        )

        self.command_pub = self.create_publisher(
            VehicleCommand,
            self.vehicle_command_topic,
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

        # Latched PX4 position used when EGO command stream is lost.
        self.failsafe_hold_target = None

        self.offboard_arm_start = None
        self.takeoff_target = None
        self.takeoff_reached_since = None

        # trajectory_id which existed before takeoff completed.
        # WAIT_EGO will ignore it and wait for a NEW trajectory.
        self.wait_trajectory_id = None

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

    def px4_armed(self):

        if self.vehicle_status is None:
            return False

        return (
            self.vehicle_status.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

    def px4_offboard(self):

        if self.vehicle_status is None:
            return False

        return (
            self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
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

    def disarm(self):

        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            0.0,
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
            response.message = (
                f'No odometry received on {self.world_odom_topic}.'
            )
            return response

        if not self.px4_position_valid():
            response.success = False
            response.message = (
                'PX4 local position invalid or dead reckoning.'
            )
            return response

        if self.vehicle_status is None:
            response.success = False
            response.message = 'No PX4 VehicleStatus received.'
            return response

        if getattr(self.vehicle_status, 'failsafe', False):
            response.success = False
            response.message = 'PX4 failsafe is active.'
            return response

        if (
            hasattr(self.vehicle_status, 'pre_flight_checks_pass')
            and not self.vehicle_status.pre_flight_checks_pass
        ):
            response.success = False
            response.message = 'PX4 preflight checks have not passed.'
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

        self.failsafe_hold_target = None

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

            # Keep sending the current position while PX4 receives
            # the required Offboard setpoint stream.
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
                    'PRESTREAM complete -> requesting OFFBOARD + ARM.'
                )

                self.enter_offboard()
                self.arm()

                self.offboard_arm_start = self.get_clock().now()
                self.state = 'WAIT_OFFBOARD_ARM'

                self.get_logger().info(
                    'State = WAIT_OFFBOARD_ARM'
                )

            return

        # --------------------------------------------------------
        # WAIT_OFFBOARD_ARM
        #
        # Do not assume that command transmission means success.
        # VehicleStatus must explicitly confirm both states.
        # --------------------------------------------------------

        if self.state == 'WAIT_OFFBOARD_ARM':

            pn, pe, pd = self.px4_home

            self.publish_setpoint(
                pn,
                pe,
                pd,
            )

            if self.px4_armed() and self.px4_offboard():

                pn0, pe0, pd0 = self.px4_home

                self.takeoff_target = (
                    pn0,
                    pe0,
                    pd0 - self.takeoff_height,
                )

                self.takeoff_reached_since = None

                self.state = 'TAKEOFF'

                self.get_logger().info(
                    'PX4 confirmed ARMED + OFFBOARD.'
                )

                self.get_logger().info(
                    f'State = TAKEOFF, height = '
                    f'{self.takeoff_height:.2f} m'
                )

                return

            elapsed = (
                self.get_clock().now()
                - self.offboard_arm_start
            ).nanoseconds * 1e-9

            if elapsed > self.offboard_arm_timeout:

                self.get_logger().error(
                    'OFFBOARD/ARM confirmation timeout.'
                )

                if self.px4_armed():
                    self.disarm()

                self.state = 'IDLE'
                return

            return

        # --------------------------------------------------------
        # TAKEOFF
        # --------------------------------------------------------

        if self.state == 'TAKEOFF':

            if not self.px4_position_valid():

                self.get_logger().error(
                    'PX4 local position invalid during TAKEOFF.'
                )

                self.land()
                self.state = 'LANDING'
                return

            if (
                self.vehicle_status is not None
                and self.vehicle_status.failsafe
            ):

                self.get_logger().error(
                    'PX4 failsafe during TAKEOFF.'
                )

                self.land()
                self.state = 'LANDING'
                return

            pn, pe, pd = self.takeoff_target

            self.publish_setpoint(
                pn,
                pe,
                pd,
            )

            z_error = abs(
                float(self.local_pos.z) - pd
            )

            xy_error = math.hypot(
                float(self.local_pos.x) - pn,
                float(self.local_pos.y) - pe,
            )

            reached = (
                z_error <= self.takeoff_tolerance
                and xy_error <= self.takeoff_xy_tolerance
            )

            if reached:

                if self.takeoff_reached_since is None:
                    self.takeoff_reached_since = (
                        self.get_clock().now()
                    )

                stable_elapsed = (
                    self.get_clock().now()
                    - self.takeoff_reached_since
                ).nanoseconds * 1e-9

                if stable_elapsed >= self.takeoff_stable_time:

                    if self.ego_cmd is not None:
                        self.wait_trajectory_id = getattr(
                            self.ego_cmd,
                            'trajectory_id',
                            None,
                        )
                    else:
                        self.wait_trajectory_id = None

                    self.state = 'WAIT_EGO'

                    self.get_logger().info(
                        'TAKEOFF complete and stable.'
                    )

                    self.get_logger().info(
                        'State = WAIT_EGO'
                    )

                    self.get_logger().info(
                        'Now set a NEW goal in RViz.'
                    )

                    self.get_logger().info(
                        f'Ignoring old trajectory_id = '
                        f'{self.wait_trajectory_id}'
                    )

                    return

            else:
                self.takeoff_reached_since = None

            return

        # --------------------------------------------------------
        # WAIT_EGO
        #
        # Hold takeoff position until a NEW trajectory_id appears.
        # This prevents an old ground-level trajectory from being
        # followed immediately after takeoff.
        # --------------------------------------------------------

        if self.state == 'WAIT_EGO':

            if not self.px4_position_valid():

                self.get_logger().error(
                    'PX4 local position invalid in WAIT_EGO.'
                )

                self.land()
                self.state = 'LANDING'
                return

            pn, pe, pd = self.takeoff_target

            self.publish_setpoint(
                pn,
                pe,
                pd,
            )

            if self.ego_cmd_is_fresh():

                trajectory_id = getattr(
                    self.ego_cmd,
                    'trajectory_id',
                    None,
                )

                is_new_trajectory = (
                    self.wait_trajectory_id is None
                    or trajectory_id != self.wait_trajectory_id
                )

                if is_new_trajectory:

                    # Reject obviously ground-level trajectories.
                    commanded_up = (
                        float(self.ego_cmd.position.z)
                        - self.world_home[2]
                    )

                    if commanded_up < 0.25:

                        self.get_logger().error(
                            'New EGO trajectory is below safe '
                            f'height: {commanded_up:.3f} m. '
                            'Holding takeoff position.'
                        )

                        # Mark it as consumed so the warning is not
                        # printed continuously at 50 Hz.
                        self.wait_trajectory_id = trajectory_id
                        return

                    self.failsafe_hold_target = None

                    self.state = 'FOLLOW'

                    self.get_logger().info(
                        f'New EGO trajectory_id = '
                        f'{trajectory_id}'
                    )

                    self.get_logger().info(
                        'State = FOLLOW'
                    )

                    return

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

            if (
                self.vehicle_status is not None
                and self.vehicle_status.failsafe
            ):

                self.get_logger().error(
                    'PX4 failsafe active. Requesting LAND.'
                )

                self.land()
                self.state = 'LANDING'
                return

            if self.ego_cmd_is_fresh():

                # Prevent EGO from commanding an unsafe
                # ground-level trajectory.
                commanded_up = (
                    float(self.ego_cmd.position.z)
                    - self.world_home[2]
                )

                if commanded_up < 0.25:

                    if self.failsafe_hold_target is None:

                        self.failsafe_hold_target = (
                            float(self.local_pos.x),
                            float(self.local_pos.y),
                            float(self.local_pos.z),
                        )

                        self.get_logger().error(
                            'EGO command below 0.25 m -> HOLD.'
                        )

                    pn, pe, pd = self.failsafe_hold_target

                    self.publish_setpoint(
                        pn,
                        pe,
                        pd,
                    )

                    return

                self.failsafe_hold_target = None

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

                return

            # PositionCommand stream lost.
            if self.failsafe_hold_target is None:

                self.failsafe_hold_target = (
                    float(self.local_pos.x),
                    float(self.local_pos.y),
                    float(self.local_pos.z),
                )

                self.get_logger().warn(
                    'EGO command timeout -> HOLD current PX4 position.'
                )

            pn, pe, pd = self.failsafe_hold_target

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
