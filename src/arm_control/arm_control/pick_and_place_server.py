#!/usr/bin/env python3
import math
import time
from typing import Dict

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from arm_interfaces.action import PickAndPlace
from arm_control.kinematics import forward_kinematics, inverse_kinematics


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.cb_group = ReentrantCallbackGroup()

        # Track latest joint positions from /joint_states for FK
        self.current_joints: Dict[str, float] = {
            'joint1': 0.0,
            'joint2': 0.0,
            'joint3': 0.0,
            'joint4': 0.0,
            'gripper_left_joint': 0.02,
            'gripper_right_joint': 0.02,
        }
        self.received_joint_state = False

        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.cb_group,
        )

        self.traj_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10,
        )

        self._action_server = ActionServer(
            self,
            PickAndPlace,
            '/pick_and_place',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )

        self.arrival_tolerance_mm = 15.0  # 15 mm arrival threshold
        self.get_logger().info('PickAndPlace Action Server ready on /pick_and_place.')

    def joint_state_callback(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self.current_joints:
                self.current_joints[name] = float(pos)
        self.received_joint_state = True

    def goal_callback(self, goal_request: PickAndPlace.Goal) -> GoalResponse:
        self.get_logger().info(
            f'Received PickAndPlace goal: '
            f'pick=({goal_request.pick_pose.position.x:.3f}, '
            f'{goal_request.pick_pose.position.y:.3f}, '
            f'{goal_request.pick_pose.position.z:.3f}), '
            f'drop=({goal_request.drop_pose.position.x:.3f}, '
            f'{goal_request.drop_pose.position.y:.3f}, '
            f'{goal_request.drop_pose.position.z:.3f})'
        )
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info('Received request to cancel PickAndPlace goal.')
        return CancelResponse.ACCEPT

    def publish_trajectory(self, arm_angles, gripper_pos: float, duration_sec: float):
        msg = JointTrajectory()
        msg.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_joint']
        pt = JointTrajectoryPoint()
        pt.positions = [
            float(arm_angles[0]),
            float(arm_angles[1]),
            float(arm_angles[2]),
            float(arm_angles[3]),
            float(gripper_pos),
        ]
        sec = int(duration_sec)
        nanosec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nanosec)
        msg.points.append(pt)
        self.traj_pub.publish(msg)

    def get_current_ee_xyz(self):
        q = [
            self.current_joints['joint1'],
            self.current_joints['joint2'],
            self.current_joints['joint3'],
            self.current_joints['joint4'],
        ]
        return forward_kinematics(q)

    def move_and_wait(self, goal_handle, target_xyz, target_angles, gripper_pos: float, status_code: int) -> bool:
        move_duration = 2.0
        self.publish_trajectory(target_angles, gripper_pos=gripper_pos, duration_sec=move_duration)

        feedback_msg = PickAndPlace.Feedback()
        start_time = time.monotonic()
        timeout_sec = 8.0

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Goal canceled during motion.')
                return False

            cur_xyz = self.get_current_ee_xyz()
            dist_m = math.dist(cur_xyz, target_xyz)
            dist_mm = int(round(dist_m * 1000.0))

            feedback_msg.distance = dist_mm
            feedback_msg.status = status_code
            goal_handle.publish_feedback(feedback_msg)

            elapsed = time.monotonic() - start_time
            if elapsed >= move_duration and dist_mm <= self.arrival_tolerance_mm:
                return True

            if elapsed >= timeout_sec:
                self.get_logger().warn(
                    f'Phase {status_code} reached timeout ({timeout_sec}s) at distance={dist_mm} mm; proceeding.'
                )
                return True

            time.sleep(0.1)  # 10 Hz feedback loop

        return False

    def actuate_gripper_and_wait(self, goal_handle, hold_angles, gripper_pos: float, status_code: int) -> bool:
        grip_duration = 1.0
        self.publish_trajectory(hold_angles, gripper_pos=gripper_pos, duration_sec=grip_duration)

        feedback_msg = PickAndPlace.Feedback()
        start_time = time.monotonic()
        wait_sec = 1.2

        while rclpy.ok() and (time.monotonic() - start_time) < wait_sec:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Goal canceled during gripper actuation.')
                return False

            feedback_msg.distance = 0
            feedback_msg.status = status_code
            goal_handle.publish_feedback(feedback_msg)
            time.sleep(0.1)

        return True

    def execute_callback(self, goal_handle):
        result = PickAndPlace.Result()
        pick_p = goal_handle.request.pick_pose.position
        drop_p = goal_handle.request.drop_pose.position

        pick_xyz = (float(pick_p.x), float(pick_p.y), float(pick_p.z))
        drop_xyz = (float(drop_p.x), float(drop_p.y), float(drop_p.z))

        # Solve IK for both poses upfront so unreachable goals abort immediately
        pick_angles = inverse_kinematics(*pick_xyz)
        if pick_angles is None:
            self.get_logger().error(f'Unreachable pick_pose: {pick_xyz}. Aborting goal.')
            goal_handle.abort()
            result.success = False
            return result

        drop_angles = inverse_kinematics(*drop_xyz)
        if drop_angles is None:
            self.get_logger().error(f'Unreachable drop_pose: {drop_xyz}. Aborting goal.')
            goal_handle.abort()
            result.success = False
            return result

        # Status 0: Moving to object (gripper open = 0.02 m)
        self.get_logger().info(f'[Status 0] Moving to pick_pose {pick_xyz}...')
        if not self.move_and_wait(goal_handle, pick_xyz, pick_angles, gripper_pos=0.02, status_code=0):
            result.success = False
            return result

        # Status 1: Gripping the object (gripper closed = 0.0 m)
        self.get_logger().info('[Status 1] Closing gripper...')
        if not self.actuate_gripper_and_wait(goal_handle, pick_angles, gripper_pos=0.0, status_code=1):
            result.success = False
            return result

        # Status 2: Moving the object to drop_pose (gripper closed = 0.0 m)
        self.get_logger().info(f'[Status 2] Moving object to drop_pose {drop_xyz}...')
        if not self.move_and_wait(goal_handle, drop_xyz, drop_angles, gripper_pos=0.0, status_code=2):
            result.success = False
            return result

        # Status 3: Dropping the object (gripper open = 0.02 m)
        self.get_logger().info('[Status 3] Opening gripper to release object...')
        if not self.actuate_gripper_and_wait(goal_handle, drop_angles, gripper_pos=0.02, status_code=3):
            result.success = False
            return result

        # Done: Return arm smoothly to neutral home pose
        self.publish_trajectory([0.0, 0.0, 0.0, 0.0], gripper_pos=0.02, duration_sec=1.5)

        goal_handle.succeed()
        result.success = True
        self.get_logger().info('PickAndPlace sequence completed successfully!')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
