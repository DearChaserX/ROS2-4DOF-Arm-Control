#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory


class TrajectoryBridge(Node):
    def __init__(self):
        super().__init__('trajectory_bridge')
        self.joint_names = [
            'joint1',
            'joint2',
            'joint3',
            'joint4',
            'gripper_left_joint',
            'gripper_right_joint',
        ]
        # Start with gripper open (0.02 m) and arm at neutral 0.0 rad
        self.current_pos = {
            'joint1': 0.0,
            'joint2': 0.0,
            'joint3': 0.0,
            'joint4': 0.0,
            'gripper_left_joint': 0.02,
            'gripper_right_joint': 0.02,
        }
        self.start_pos = dict(self.current_pos)
        self.target_pos = dict(self.current_pos)
        self.elapsed = 0.0
        self.duration = 0.0
        self.active = False

        self.pubs = {
            name: self.create_publisher(
                Float64, f'/model/robotic_arm/joint/{name}/cmd_pos', 10
            )
            for name in self.joint_names
        }

        self.sub = self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )

        self.dt = 0.02  # 50 Hz
        self.timer = self.create_timer(self.dt, self.timer_callback)
        self.get_logger().info('TrajectoryBridge (4-DOF + Gripper @ 50 Hz) ready.')

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            return
        pt = msg.points[-1]
        self.start_pos = dict(self.current_pos)
        self.target_pos = dict(self.current_pos)

        for name, pos in zip(msg.joint_names, pt.positions):
            if name == 'gripper_joint':
                self.target_pos['gripper_left_joint'] = float(pos)
                self.target_pos['gripper_right_joint'] = float(pos)
            elif name in self.target_pos:
                self.target_pos[name] = float(pos)

        dur = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
        self.duration = max(dur, self.dt)
        self.elapsed = 0.0
        self.active = True

    def timer_callback(self):
        if self.active:
            self.elapsed += self.dt
            alpha = min(self.elapsed / self.duration, 1.0)
            for name in self.joint_names:
                s = self.start_pos[name]
                t = self.target_pos[name]
                self.current_pos[name] = s + alpha * (t - s)
            if alpha >= 1.0:
                self.active = False

        for name in self.joint_names:
            msg = Float64()
            msg.data = self.current_pos[name]
            self.pubs[name].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
