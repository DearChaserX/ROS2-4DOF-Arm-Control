#!/usr/bin/env python3
import math
import time
import serial
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory


class ESP8266SerialBridge(Node):
    def __init__(self):
        super().__init__('esp8266_serial_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('joint1_name', 'joint1')
        self.declare_parameter('joint2_name', 'joint2')

        self.port = self.get_parameter('port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.joint1_name = self.get_parameter('joint1_name').get_parameter_value().string_value
        self.joint2_name = self.get_parameter('joint2_name').get_parameter_value().string_value

        self.ser = None
        self.last_sent = None
        self.connect_serial()

        self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )
        self.create_timer(0.1, self.read_serial_feedback)

    def connect_serial(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
            time.sleep(2.0)  # Allow ESP8266 boot message to settle
            self.get_logger().info(
                f'Connected to ESP8266MOD on {self.port} @ {self.baudrate} baud'
            )
        except serial.SerialException as e:
            self.ser = None
            self.get_logger().error(
                f'Could not open {self.port}: {e}. '
                'Check USB cable and dialout permissions.'
            )

    @staticmethod
    def rad_to_servo_deg(rad: float) -> int:
        # 0.0 rad -> 90 deg neutral center; clamped to [0, 180]
        deg = int(round(math.degrees(rad) + 90.0))
        return max(0, min(180, deg))

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            return

        # Use the target waypoint (final point in the trajectory)
        target_point = msg.points[-1]
        name_to_pos = dict(zip(msg.joint_names, target_point.positions))

        if self.joint1_name not in name_to_pos or self.joint2_name not in name_to_pos:
            self.get_logger().warn(
                f'Trajectory missing {self.joint1_name} or {self.joint2_name}'
            )
            return

        deg1 = self.rad_to_servo_deg(name_to_pos[self.joint1_name])
        deg2 = self.rad_to_servo_deg(name_to_pos[self.joint2_name])

        if (deg1, deg2) == self.last_sent:
            return

        packet = f'{deg1},{deg2}\n'
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(packet.encode('utf-8'))
                self.last_sent = (deg1, deg2)
                self.get_logger().info(f'Sent to ESP8266: {packet.strip()}')
            except serial.SerialException as e:
                self.get_logger().error(f'Serial write error: {e}')
        else:
            self.get_logger().warn(f'Serial disconnected; would send: {packet.strip()}')

    def read_serial_feedback(self):
        if self.ser is not None and self.ser.is_open and self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    self.get_logger().info(f'[ESP8266] {line}')
            except serial.SerialException:
                pass

    def destroy_node(self):
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ESP8266SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
