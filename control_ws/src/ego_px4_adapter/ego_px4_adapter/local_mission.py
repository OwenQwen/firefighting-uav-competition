import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)


class LocalMission(Node):

    TIMER_HZ = 20.0
    DT = 1.0 / TIMER_HZ

    def __init__(self):

        super().__init__('local_mission')

        root = os.environ.get('FIRE_UAV_ROOT', os.path.expanduser('~/firefighting_uav'))
        self.mission_file = os.path.join(root, 'config', 'mission.yaml')

        self.waypoints = []

        self.latest_sim_odom = None
        self.local_pos = None

        # 起飞时才锁定
        self.world_home = None
        self.px4_home = None
        self.home_locked = False

        self.sp_n = None
        self.sp_e = None
        self.sp_d = None

        self.wp_index = 0
        self.stable_ticks = 0
        self.dwell_ticks = 0
        self.stream_ticks = 0

        self.state = 'WAIT_HOME'

        self.preview_counter = 0
        self.land_sent = False

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        # ==============================
        # Subscribers
        # ==============================

        self.create_subscription(
            Odometry,
            '/sim/odom',
            self.sim_odom_callback,
            qos
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position',
            self.local_position_callback,
            qos
        )

        # ==============================
        # Publishers
        # ==============================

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

        self.preview_pub = self.create_publisher(
            Path,
            '/fire_mission/preview_path',
            10
        )

        # ==============================
        # Services
        # ==============================

        self.create_service(
            Trigger,
            '/fire_mission/start',
            self.start_callback
        )

        self.create_service(
            Trigger,
            '/fire_mission/reload',
            self.reload_callback
        )

        self.create_service(
            Trigger,
            '/fire_mission/abort',
            self.abort_callback
        )

        self.load_mission()

        self.timer = self.create_timer(
            self.DT,
            self.timer_callback
        )

        self.get_logger().info(
            'LOCAL MISSION started.'
        )

        self.get_logger().info(
            'TAKEOFF_LOCAL origin = (0,0,0)'
        )

        self.get_logger().info(
            'Mission will NOT arm automatically.'
        )

        self.get_logger().info(
            'Preview first, then call /fire_mission/start.'
        )

    # ==========================================================
    # YAML
    # ==========================================================

    def load_mission(self):

        with open(self.mission_file, 'r') as f:
            data = yaml.safe_load(f)

        motion = data.get('motion', {})

        self.xy_speed = float(
            motion.get('xy_speed', 0.15)
        )

        self.z_speed = float(
            motion.get('z_speed', 0.10)
        )

        self.xy_accel = float(
            motion.get('xy_accel', 0.15)
        )

        self.z_accel = float(
            motion.get('z_accel', 0.10)
        )

        self.xy_tol = float(
            motion.get('xy_tolerance', 0.12)
        )

        self.z_tol = float(
            motion.get('z_tolerance', 0.08)
        )

        self.stable_time = float(
            motion.get('stable_time', 1.0)
        )

        self.waypoints = []

        for wp in data.get('waypoints', []):

            self.waypoints.append({
                'name': str(wp['name']),
                'x': float(wp['x']),
                'y': float(wp['y']),
                'z': float(wp['z']),
                'dwell': float(wp.get('dwell', 0.5)),
            })

        self.get_logger().info(
            f'Loaded {len(self.waypoints)} waypoints.'
        )

        for i, wp in enumerate(self.waypoints):

            self.get_logger().info(
                f'{i:02d} {wp["name"]}: '
                f'LOCAL '
                f'({wp["x"]:.2f}, '
                f'{wp["y"]:.2f}, '
                f'{wp["z"]:.2f})'
            )

    # ==========================================================
    # Callbacks
    # ==========================================================

    def sim_odom_callback(self, msg):
        self.latest_sim_odom = msg

    def local_position_callback(self, msg):
        self.local_pos = msg

    # ==========================================================
    # Position validity
    # ==========================================================

    def position_valid(self):

        if self.local_pos is None:
            return False

        return (
            self.local_pos.xy_valid
            and self.local_pos.z_valid
            and self.local_pos.v_xy_valid
            and self.local_pos.v_z_valid
            and not self.local_pos.dead_reckoning
        )

    # ==========================================================
    # Services
    # ==========================================================

    def start_callback(self, request, response):

        if self.state != 'READY':

            response.success = False
            response.message = (
                f'Cannot start. State={self.state}'
            )

            return response

        if not self.position_valid():

            response.success = False
            response.message = (
                'PX4 position invalid or dead reckoning.'
            )

            return response

        if self.latest_sim_odom is None:

            response.success = False
            response.message = 'No Gazebo odometry.'

            return response

        # --------------------------------------
        # 在真正按 START 的这一刻锁定起飞点
        # --------------------------------------

        p = self.latest_sim_odom.pose.pose.position

        self.world_home = (
            float(p.x),
            float(p.y),
            float(p.z)
        )

        self.px4_home = (
            float(self.local_pos.x),
            float(self.local_pos.y),
            float(self.local_pos.z)
        )

        self.sp_n = self.local_pos.x
        self.sp_e = self.local_pos.y
        self.sp_d = self.local_pos.z

        self.home_locked = True

        self.wp_index = 0
        self.stable_ticks = 0
        self.dwell_ticks = 0
        self.stream_ticks = 0
        self.land_sent = False

        self.state = 'PRESTREAM'

        self.get_logger().info(
            '================================='
        )

        self.get_logger().info(
            'TAKEOFF_LOCAL HOME LOCKED'
        )

        self.get_logger().info(
            f'Gazebo world home: '
            f'({p.x:.3f}, {p.y:.3f}, {p.z:.3f})'
        )

        self.get_logger().info(
            f'PX4 NED home: '
            f'({self.local_pos.x:.3f}, '
            f'{self.local_pos.y:.3f}, '
            f'{self.local_pos.z:.3f})'
        )

        self.get_logger().info(
            'Starting Offboard pre-stream...'
        )

        response.success = True
        response.message = 'Mission started.'

        return response

    def reload_callback(self, request, response):

        if self.state not in ('READY', 'WAIT_HOME'):

            response.success = False
            response.message = (
                'Cannot reload during flight.'
            )

            return response

        try:
            self.load_mission()

            response.success = True
            response.message = 'Mission reloaded.'

        except Exception as e:

            response.success = False
            response.message = str(e)

        return response

    def abort_callback(self, request, response):

        if self.state in (
            'MISSION',
            'PRESTREAM'
        ):

            self.get_logger().error(
                'ABORT requested -> LAND'
            )

            self.send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_NAV_LAND
            )

            self.state = 'LANDING'

            response.success = True
            response.message = 'Landing requested.'

        else:

            response.success = False
            response.message = (
                f'No active mission. State={self.state}'
            )

        return response

    # ==========================================================
    # LOCAL -> PX4 NED
    #
    # TAKEOFF_LOCAL:
    #
    # x = Gazebo / field +X
    # y = Gazebo / field +Y
    # z = UP
    #
    # PX4:
    #
    # N = +local_y
    # E = +local_x
    # D = -local_z
    # ==========================================================

    # code is written by cjlu_AirSport_mc_24oyld
    def local_to_ned(self, x, y, z):

        hn, he, hd = self.px4_home

        return (
            hn + y,
            he + x,
            hd - z
        )

    # ==========================================================
    # Preview
    # ==========================================================

    def publish_preview(self):

        if self.latest_sim_odom is None:
            return

        if self.home_locked:
            hx, hy, hz = self.world_home
        else:
            p = self.latest_sim_odom.pose.pose.position
            hx, hy, hz = p.x, p.y, p.z

        path = Path()

        path.header.stamp = (
            self.get_clock().now().to_msg()
        )

        path.header.frame_id = 'world'

        # Start point
        start = PoseStamped()
        start.header = path.header
        start.pose.position.x = hx
        start.pose.position.y = hy
        start.pose.position.z = hz
        start.pose.orientation.w = 1.0

        path.poses.append(start)

        for wp in self.waypoints:

            pose = PoseStamped()

            pose.header = path.header

            pose.pose.position.x = (
                hx + wp['x']
            )

            pose.pose.position.y = (
                hy + wp['y']
            )

            pose.pose.position.z = (
                hz + wp['z']
            )

            pose.pose.orientation.w = 1.0

            path.poses.append(pose)

        self.preview_pub.publish(path)

    # ==========================================================
    # PX4 output
    # ==========================================================

    def now_us(self):

        return int(
            self.get_clock().now().nanoseconds / 1000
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

    def publish_setpoint(self):

        msg = TrajectorySetpoint()

        msg.timestamp = self.now_us()

        msg.position = [
            float(self.sp_n),
            float(self.sp_e),
            float(self.sp_d)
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

        # 当前不控制航向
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

    # ==========================================================
    # Smooth movement
    # ==========================================================

    def move_setpoint_toward(self, target):

        tn, te, td = target

        dn = tn - self.sp_n
        de = te - self.sp_e

        dist_xy = math.hypot(dn, de)

        if dist_xy > 1e-6:

            brake_speed = math.sqrt(
                2.0 * self.xy_accel * dist_xy
            )

            speed = min(
                self.xy_speed,
                brake_speed
            )

            step = speed * self.DT

            if dist_xy > step:

                self.sp_n += dn / dist_xy * step
                self.sp_e += de / dist_xy * step

            else:

                self.sp_n = tn
                self.sp_e = te

        dd = td - self.sp_d
        dist_z = abs(dd)

        if dist_z > 1e-6:

            brake_speed = math.sqrt(
                2.0 * self.z_accel * dist_z
            )

            speed = min(
                self.z_speed,
                brake_speed
            )

            step = speed * self.DT

            if dist_z > step:

                self.sp_d += math.copysign(
                    step,
                    dd
                )

            else:

                self.sp_d = td

    # ==========================================================
    # Arrival
    # ==========================================================

    def reached(self, target):

        tn, te, td = target

        err_xy = math.hypot(
            self.local_pos.x - tn,
            self.local_pos.y - te
        )

        err_z = abs(
            self.local_pos.z - td
        )

        sp_xy = math.hypot(
            self.sp_n - tn,
            self.sp_e - te
        )

        sp_z = abs(
            self.sp_d - td
        )

        if (
            err_xy < self.xy_tol
            and err_z < self.z_tol
            and sp_xy < 0.02
            and sp_z < 0.02
        ):
            self.stable_ticks += 1

        else:
            self.stable_ticks = 0

        required = int(
            self.stable_time * self.TIMER_HZ
        )

        return self.stable_ticks >= required

    # ==========================================================
    # Main FSM
    # ==========================================================

    def timer_callback(self):

        # Preview continually
        self.preview_counter += 1

        if self.preview_counter >= 20:
            self.preview_counter = 0
            self.publish_preview()

        # --------------------------------------
        # Waiting for sensors
        # --------------------------------------

        if self.state == 'WAIT_HOME':

            if (
                self.latest_sim_odom is not None
                and self.position_valid()
            ):

                self.state = 'READY'

                self.get_logger().info(
                    '================================='
                )

                self.get_logger().info(
                    'MISSION READY'
                )

                self.get_logger().info(
                    'Review /fire_mission/preview_path'
                )

                self.get_logger().info(
                    'Then call /fire_mission/start'
                )

            return

        # --------------------------------------
        # READY
        # --------------------------------------

        if self.state == 'READY':
            return

        # --------------------------------------
        # Safety guard
        # --------------------------------------

        if self.state in (
            'PRESTREAM',
            'MISSION'
        ):

            if not self.position_valid():

                self.get_logger().error(
                    'PX4 POSITION LOST -> ABORT LAND'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_NAV_LAND
                )

                self.state = 'LANDING'

                return

        # --------------------------------------
        # PRESTREAM
        # --------------------------------------

        if self.state == 'PRESTREAM':

            self.publish_offboard_mode()
            self.publish_setpoint()

            self.stream_ticks += 1

            if self.stream_ticks == 40:

                self.get_logger().info(
                    'Requesting OFFBOARD...'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    1.0,
                    6.0
                )

            if self.stream_ticks == 50:

                self.get_logger().info(
                    'Requesting ARM...'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    1.0,
                    0.0
                )

                self.state = 'MISSION'

                self.get_logger().info(
                    'MISSION EXECUTION STARTED'
                )

            return

        # --------------------------------------
        # MISSION
        # --------------------------------------

        if self.state == 'MISSION':

            self.publish_offboard_mode()

            if self.wp_index >= len(
                self.waypoints
            ):

                self.get_logger().info(
                    'Mission complete -> AUTO LAND'
                )

                self.send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_NAV_LAND
                )

                self.state = 'LANDING'

                return

            wp = self.waypoints[self.wp_index]

            target = self.local_to_ned(
                wp['x'],
                wp['y'],
                wp['z']
            )

            self.move_setpoint_toward(
                target
            )

            self.publish_setpoint()

            if self.reached(target):

                self.dwell_ticks += 1

                required = int(
                    wp['dwell'] * self.TIMER_HZ
                )

                if self.dwell_ticks >= required:

                    self.get_logger().info(
                        f'REACHED {wp["name"]}'
                    )

                    self.wp_index += 1
                    self.stable_ticks = 0
                    self.dwell_ticks = 0

            return

        # --------------------------------------
        # LANDING
        # --------------------------------------

        if self.state == 'LANDING':
            return


def main(args=None):

    rclpy.init(args=args)

    node = LocalMission()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
