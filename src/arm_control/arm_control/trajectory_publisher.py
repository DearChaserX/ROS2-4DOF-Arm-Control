#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmTrajectoryPublisher(Node):
    def __init__(self):
        super().__init__('arm_trajectory_publisher')
        self.publisher_ = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        # Predefined poses in radians: [joint1, joint2, joint3, joint4]
        self.poses = [
            ([0.0, 0.0, 0.0, 0.0], 'Home (0 deg)'),
            ([1.0, 0.5, -0.6, 0.4], 'Reach Right'),
            ([-1.0, 0.6, -0.8, -0.4], 'Reach Left'),
            ([0.0, -0.5, 0.7, 0.3], 'Tuck Center'),
        ]
        self.pose_index = 0

        # Publish a new waypoint every 4 seconds
        self.timer = self.create_timer(4.0, self.publish_next_pose)
        self.get_logger().info(
            'Arm Trajectory Publisher started. Sending poses every 4s...'
        )

    def publish_next_pose(self):
        positions, label = self.poses[self.pose_index]

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=2, nanosec=0)
        msg.points.append(point)

        self.publisher_.publish(msg)
        self.get_logger().info(f'Published [{label}]: {positions}')

        self.pose_index = (self.pose_index + 1) % len(self.poses)


def main(args=None):
    rclpy.init(args=args)
    node = ArmTrajectoryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
