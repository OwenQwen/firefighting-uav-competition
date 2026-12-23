import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)


class PresetMission(Node):

    TIMER_HZ = 20.0
    DT = 1.0 / TIMER_HZ

    # Setpoint 本身的移动速度限制
    XY_SPEED = 0.30       # m/s
    Z_SPEED = 0.20        # m/s

    XY_ACCEL =0.20
    Z_ACCEL = 0.15
    # 起点基础上上升高度
    CRUISE_HEIGHT = 0.70  # m

    # 到点判定
    XY_TOL = 0.15
    Z_TOL = 0.10

    # 必须连续稳定这么久才认为到达
    STABLE_TIME = 0.75

    def __init__(self):
        super().__init__('preset_mission')

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.world_home = None
        self.px4_home = None

        self.local_pos = None

        # 当前发给 PX4 的平滑 setpoint
        self.sp_n = None
        self.sp_e = None
        self.sp_d = None

        self.waypoints = []

        self.wp_index = 0
        self.stable_ticks = 0
        self.dwell_ticks = 0

        self.state = 'WAIT_HOME'
        self.stream_ticks = 0

        self.land_sent = False

        # -----------------------------
        # Subscribers
        # -----------------------------

        self.create_subscription(
            Odometry,
            '/drone_0_visual_slam/odom',
            self.world_odom_callback,
            qos
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.local_position_callback,
            qos
        )

        # -----------------------------
        # Publishers
        # -----------------------------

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

        self.timer = self.create_timer(
            self.DT,
            self.timer_callback
        )

        self.get_logger().info(
            '======================================'
        )
        self.get_logger().info(
            ' PRESET MISSION NODE STARTED'
        )
        self.get_logger().info(
            ' Active obstacle avoidance: DISABLED'
        )
        self.get_logger().info(
            '======================================'
        )

    # =========================================================
    # Time
    # =========================================================

    def now_us(self):
        return int(
            self.get_clock().now().nanoseconds / 1000
        )

    # =========================================================
    # Home capture
    # =========================================================

    def world_odom_callback(self, msg):
        if self.world_home is not None:
            return

        p = msg.pose.pose.position

        self.world_home = (
            float(p.x),
            float(p.y),
            float(p.z)
        )

        self.get_logger().info(
            f'WORLD HOME captured: '
            f'ENU=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})'
        )

    def local_position_callback(self, msg):
        self.local_pos = msg

        if self.px4_home is not None:
            return

        if not (
            msg.xy_valid
            and msg.z_valid
            and msg.v_xy_valid
            and msg.v_z_valid
        ):
            return

        self.px4_home = (
            float(msg.x),
            float(msg.y),
            float(msg.z)
        )

        self.sp_n = float(msg.x)
        self.sp_e = float(msg.y)
        self.sp_d = float(msg.z)

        self.get_logger().info(
            f'PX4 HOME captured: '
            f'NED=({msg.x:.3f}, '
            f'{msg.y:.3f}, '
            f'{msg.z:.3f})'
        )

    # =========================================================
    # Coordinate conversion
    # =========================================================

    def world_to_ned(self, wx, wy, wz):
        """
        Gazebo/EGO:
            world ENU

        PX4:
            local NED

        PX4 target =
            captured PX4 home
            +
            displacement from captured world home
        """

        wx0, wy0, wz0 = self.world_home
        pn0, pe0, pd0 = self.px4_home

        de = wx - wx0
        dn = wy - wy0
        du = wz - wz0

        return (
            pn0 + dn,
            pe0 + de,
            pd0 - du
        )

    # =========================================================
    # Mission definition
    # =========================================================

    def build_mission(self):

        hx, hy, hz = self.world_home

        z = hz + self.CRUISE_HEIGHT

        #
        # 当前 fire_rescue_arena_demo 的第一版安全航线
        #
        # 每项:
        # (name, world_x, world_y, world_z, dwell_seconds)
        #

        self.waypoints = [

            (
                'TAKEOFF',
                hx,
                hy,
                z,
                1.0
            ),

            (
                'P1_CORRIDOR',
                0.00,
                -2.10,
                z,
                0.5
            ),

            (
                'P2_CENTER',
                1.40,
                0.00,
                z,
                0.5
            ),

            (
                'P3_DANGER_CHECK',
                0.00,
                1.70,
                z,
                0.5
            ),

            (
                'P4_BACK_CENTER',
                0.00,
                -1.70,
                z,
                0.5
            ),

            (
                'P5_TASK_POINT_START',
                1.30,
                0.00,
                z,
                1.0
            ),

            (
                'P6_TASK_POINT1',
                0.00,
                0.30,
                z,
                1.0
            ),

            (
                'P7_TASK_POINT2',
                0.00,
                0.80,
                z,
                1.0
            ),

            (
                'P8_TASK_POINT3',
                0.00,
                -1.70,
                z,
                1.0
            ),


            # ------------------------
            # Return along same route
            # ------------------------

            (
                'R1_READY',
                -0.70,
                0.40,
                z,
                0.5
            ),

            (
                'R2_CORRIDOR',
                -2.00,
                0.00,
                z,
                0.5
            ),

            (
                'R3_H',
                0.10,
                2.20,
                z,
                0.5
            ),

            (
                'HOME_HOVER',
                hx,
                hy,
                z,
                1.5
            ),
        ]

        self.get_logger().info(
            'Mission route loaded:'
        )

        for i, wp in enumerate(self.waypoints):
            name, x, y, zz, dwell = wp

            self.get_logger().info(
                f'  {i:02d} {name}: '
                f'({x:.2f}, {y:.2f}, {zz:.2f}) '
                f'dwell={dwell:.1f}s'
            )

    # =========================================================
    # PX4 publishers
    # =========================================================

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
    def publish_setpoint(self):

        msg = TrajectorySetpoint()

        msg.timestamp = self.now_us()

        msg.position = [
            float(self.sp_n),
            float(self.sp_e),
            float(self.sp_d)
        ]

        # 第一版只做 position control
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

        # 暂不控制 yaw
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

    # =========================================================
    # Smooth setpoint generator
    # =========================================================

    def move_setpoint_toward(self, target):

        tn, te, td = target

        # =============================
        # Horizontal
        # =============================

        dn = tn - self.sp_n
        de = te - self.sp_e

        dist_xy = math.hypot(dn, de)

        if dist_xy > 1e-6:

            # 根据剩余距离自动减速
            brake_speed = math.sqrt(
                2.0 * self.XY_ACCEL * dist_xy
            )

            cmd_speed = min(
                self.XY_SPEED,
                brake_speed
            )

            step = cmd_speed * self.DT

            if dist_xy > step:

                self.sp_n += dn / dist_xy * step
                self.sp_e += de / dist_xy * step

            else:
                self.sp_n = tn
                self.sp_e = te

        # =============================
        # Vertical
        # =============================

        dd = td - self.sp_d
        dist_z = abs(dd)

        if dist_z > 1e-6:

            brake_speed_z = math.sqrt(
                2.0 * self.Z_ACCEL * dist_z
            )

            cmd_speed_z = min(
                self.Z_SPEED,
                brake_speed_z
            )

            step_z = cmd_speed_z * self.DT

            if dist_z > step_z:

                self.sp_d += math.copysign(
                    step_z,
                    dd
                )

            else:
                self.sp_d = td


    def reached_waypoint(self, target):

        if self.local_pos is None:
            return False

        tn, te, td = target

        err_xy = math.hypot(
            self.local_pos.x - tn,
            self.local_pos.y - te
        )

        err_z = abs(
            self.local_pos.z - td
        )

        # 同时要求“移动目标”本身已经到最终 waypoint
        sp_xy = math.hypot(
            self.sp_n - tn,
            self.sp_e - te
        )

        sp_z = abs(
            self.sp_d - td
        )

        if (
            err_xy < self.XY_TOL
            and err_z < self.Z_TOL
            and sp_xy < 0.02
            and sp_z < 0.02
        ):
            self.stable_ticks += 1
        else:
            self.stable_ticks = 0

        required = int(
            self.STABLE_TIME * self.TIMER_HZ
        )

        return self.stable_ticks >= required

    # =========================================================
    # Main state machine
    # =========================================================

    def timer_callback(self):

        # -----------------------------------------------------
        # WAIT_HOME
        # -----------------------------------------------------

        if self.state == 'WAIT_HOME':

            if (
                self.world_home is None
                or self.px4_home is None
            ):
                return

            self.build_mission()

            self.state = 'PRESTREAM'
            self.stream_ticks = 0

            self.get_logger().info(
                'Homes valid -> start Offboard pre-stream.'
            )

            return

        # -----------------------------------------------------
        # PRESTREAM
        # -----------------------------------------------------

        if self.state == 'PRESTREAM':

            self.publish_offboard_mode()
            self.publish_setpoint()

            self.stream_ticks += 1

            # 2.0 seconds
            if self.stream_ticks == 40:

                self.get_logger().info(
                    'Requesting OFFBOARD mode...'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    1.0,
                    6.0
                )

            # 2.5 seconds
            if self.stream_ticks == 50:

                self.get_logger().info(
                    'Requesting ARM...'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    1.0,
                    0.0
                )

                self.wp_index = 0
                self.stable_ticks = 0
                self.dwell_ticks = 0

                self.state = 'MISSION'

                self.get_logger().info(
                    'ARM command sent -> starting mission.'
                )

            return

        # -----------------------------------------------------
        # MISSION
        # -----------------------------------------------------

        if self.state == 'MISSION':

            self.publish_offboard_mode()

            if self.wp_index >= len(self.waypoints):

                self.state = 'LAND'

                self.get_logger().info(
                    'All waypoints complete -> LAND.'
                )

                return

            wp = self.waypoints[self.wp_index]

            name, wx, wy, wz, dwell = wp

            target_ned = self.world_to_ned(
                wx,
                wy,
                wz
            )

            self.move_setpoint_toward(
                target_ned
            )

            self.publish_setpoint()

            if self.reached_waypoint(target_ned):

                self.dwell_ticks += 1

                dwell_required = int(
                    dwell * self.TIMER_HZ
                )

                if self.dwell_ticks >= dwell_required:

                    self.get_logger().info(
                        f'Waypoint reached: '
                        f'{self.wp_index:02d} {name}'
                    )

                    self.wp_index += 1

                    self.stable_ticks = 0
                    self.dwell_ticks = 0

                    if self.wp_index < len(
                        self.waypoints
                    ):

                        next_name = self.waypoints[
                            self.wp_index
                        ][0]

                        self.get_logger().info(
                            f'Next waypoint: {next_name}'
                        )

            return

        # -----------------------------------------------------
        # LAND
        # -----------------------------------------------------

        if self.state == 'LAND':

            if not self.land_sent:

                self.get_logger().info(
                    'Requesting PX4 AUTO LAND...'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_NAV_LAND
                )

                self.land_sent = True
                self.state = 'LANDING'

            return

        # -----------------------------------------------------
        # LANDING
        #
        # 不再发送 Offboard heartbeat，
        # 让 PX4 AUTO LAND 接管。
        # -----------------------------------------------------

        if self.state == 'LANDING':
            return


def main(args=None):

    rclpy.init(args=args)

    node = PresetMission()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
