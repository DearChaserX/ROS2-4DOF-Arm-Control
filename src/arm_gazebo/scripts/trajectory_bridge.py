#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory


class TrajectoryToGazeboBridge(Node):
    def __init__(self):
        super().__init__('trajectory_to_gazebo_bridge')
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current_pos = {name: 0.0 for name in self.joint_names}
        self.cmd_pubs = {
            name: self.create_publisher(
                Float64, f'/model/robotic_arm/joint/{name}/cmd_pos', 10
            )
            for name in self.joint_names
        }

        self.active_traj = None
        self.traj_start_time = None

        self.create_subscription(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            self.trajectory_callback,
            10,
        )
        self.create_timer(0.02, self.control_loop)  # 50 Hz interpolation
        self.get_logger().info(
            'Listening on /arm_controller/joint_trajectory -> Gazebo joints'
        )

    def trajectory_callback(self, msg: JointTrajectory):
        if not msg.points:
            return
        self.active_traj = msg
        self.traj_start_time = self.get_clock().now()

    def publish_positions(self, targets: dict):
        for name, val in targets.items():
            if name in self.cmd_pubs:
                self.current_pos[name] = float(val)
                out = Float64()
                out.data = float(val)
                self.cmd_pubs[name].publish(out)

    def control_loop(self):
        if self.active_traj is None or self.traj_start_time is None:
            return

        elapsed = (self.get_clock().now() - self.traj_start_time).nanoseconds * 1e-9
        points = self.active_traj.points
        names = self.active_traj.joint_names

        # Find current segment based on time_from_start
        prev_t = 0.0
        prev_pos = dict(self.current_pos)

        for pt in points:
            pt_t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9
            if elapsed <= pt_t:
                alpha = 1.0 if pt_t <= prev_t else (elapsed - prev_t) / (pt_t - prev_t)
                alpha = max(0.0, min(1.0, alpha))
                interp = {}
                for idx, name in enumerate(names):
                    if name in prev_pos and idx < len(pt.positions):
                        start_val = prev_pos[name]
                        end_val = pt.positions[idx]
                        interp[name] = start_val + alpha * (end_val - start_val)
                self.publish_positions(interp)
                return

            prev_t = pt_t
            for idx, name in enumerate(names):
                if idx < len(pt.positions):
                    prev_pos[name] = pt.positions[idx]

        # Reached final waypoint
        self.publish_positions(prev_pos)
        self.active_traj = None


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryToGazeboBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
