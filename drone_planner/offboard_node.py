"""Streams position setpoints to PX4 and takes care of offboard mode + arming."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)

# PX4 topic names are versioned in newer releases. If the status callback
# never fires, check `ros2 topic list | grep vehicle_status`.
STATUS_TOPIC = '/fmu/out/vehicle_status_v4'
ODOMETRY_TOPIC = '/fmu/out/vehicle_odometry'

OFFBOARD_NAV_STATE = 14
LOOP_PERIOD = 0.1          # 10 Hz; PX4 drops offboard below 2 Hz
WARMUP_CYCLES = 20         # 2 s of setpoints before asking for offboard
RETRY_CYCLES = 10          # re-send mode/arm every 1 s until PX4 accepts


class OffboardControl(Node):
    def __init__(self):
        super().__init__('offboard_control')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.create_subscription(
            VehicleOdometry, ODOMETRY_TOPIC, self.odom_callback, qos)
        self.create_subscription(
            VehicleStatus, STATUS_TOPIC, self.status_callback, qos)

        self.position = [0.0, 0.0, 0.0]
        self.nav_state = 0
        self.armed = False
        self.target = [0.0, 0.0, -2.0]
        self.counter = 0

        self.create_timer(LOOP_PERIOD, self.timer_callback)
        self.get_logger().info('Offboard control node started')

    # ---- callbacks -------------------------------------------------------

    def odom_callback(self, msg):
        self.position = [float(msg.position[i]) for i in range(3)]

    def status_callback(self, msg):
        self.nav_state = msg.nav_state
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED

    # ---- helpers used by the planner ------------------------------------

    def set_target(self, x, y, z):
        self.target = [float(x), float(y), float(z)]

    def reached_target(self, threshold=0.8):
        return math.dist(self.position, self.target) < threshold

    # ---- PX4 commands ----------------------------------------------------

    def arm(self):
        self.send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Arm command sent')

    def set_offboard_mode(self):
        self.send_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Offboard mode command sent')

    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.command_pub.publish(msg)

    # ---- main loop -------------------------------------------------------

    def timer_callback(self):
        self.publish_heartbeat()
        self.publish_setpoint()

        if self.counter >= WARMUP_CYCLES and self.counter % RETRY_CYCLES == 0:
            if self.nav_state != OFFBOARD_NAV_STATE:
                self.set_offboard_mode()
            if not self.armed:
                self.arm()

        if self.counter % 20 == 0:
            self.get_logger().info(
                f'Nav state: {self.nav_state}, Armed: {self.armed}')

        self.counter += 1

    def publish_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.offboard_pub.publish(msg)

    def publish_setpoint(self):
        nan = float('nan')
        msg = TrajectorySetpoint()
        msg.position = [float(v) for v in self.target]
        msg.velocity = [nan, nan, nan]
        msg.acceleration = [nan, nan, nan]
        msg.yaw = 0.0
        msg.timestamp = self._now_us()
        self.setpoint_pub.publish(msg)

    def _now_us(self):
        return self.get_clock().now().nanoseconds // 1000


def main(args=None):
    rclpy.init(args=args)
    node = OffboardControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
