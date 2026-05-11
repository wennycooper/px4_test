#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)

class FlyTest(Node):
    def __init__(self):
        super().__init__('fly_test')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.local_position_cb, qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v4',
            self.vehicle_status_cb, qos)

        self.timer = self.create_timer(0.1, self.timer_cb)

        self.counter = 0
        self.armed = False
        self.current_z = 0.0
        self.state = 'INIT'

        self.get_logger().info('FlyTest node started')

    def local_position_cb(self, msg):
        self.current_z = msg.z

    def vehicle_status_cb(self, msg):
        self.armed = (msg.arming_state == 2)

    def publish_offboard_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_pub.publish(msg)

    def publish_trajectory(self, x, y, z, yaw=0.0):
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.yaw = float(yaw)
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_pub.publish(msg)

    def send_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = float(0)
        msg.param4 = float(0)
        msg.param5 = float(0)
        msg.param6 = float(0)
        msg.param7 = float(0)
        msg.target_system = int(1)
        msg.target_component = int(1)
        msg.source_system = int(1)
        msg.source_component = int(1)
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.command_pub.publish(msg)

    def arm(self):
        self.send_vehicle_command(400, param1=1.0, param2=21196.0)
        self.get_logger().info('Arm command sent')

    def land(self):
        self.send_vehicle_command(21)
        self.get_logger().info('Land command sent')

    def timer_cb(self):
        self.publish_offboard_mode()
        self.publish_trajectory(0.0, 0.0, -5.0)

        if self.state == 'INIT':
            if self.counter == 10:
                self.send_vehicle_command(
                    176, param1=1.0, param2=6.0)
                self.get_logger().info('Switching to Offboard mode')
            if self.counter == 15:
                self.arm()
                self.state = 'ARMING'

        elif self.state == 'ARMING':
            if self.armed:
                self.get_logger().info('Armed! Taking off...')
                self.state = 'TAKEOFF'
                self.counter = 0

        elif self.state == 'TAKEOFF':
            self.publish_trajectory(0.0, 0.0, -5.0)
            if self.counter > 50 and self.current_z < -4.0:
                self.get_logger().info(f'Reached {-self.current_z:.1f}m, moving forward')
                self.state = 'FLY'
                self.counter = 0

        elif self.state == 'FLY':
            self.publish_trajectory(10.0, 0.0, -5.0)
            if self.counter > 50:
                self.get_logger().info('Landing...')
                self.state = 'LAND'

        elif self.state == 'LAND':
            self.land()
            self.state = 'DONE'

        elif self.state == 'DONE':
            self.get_logger().info('Mission complete!')
            rclpy.shutdown()

        self.counter += 1

def main():
    rclpy.init()
    node = FlyTest()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
