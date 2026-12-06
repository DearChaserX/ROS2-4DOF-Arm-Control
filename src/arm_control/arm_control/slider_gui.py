#!/usr/bin/env python3
import math
import tkinter as tk
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class ArmSliderGUI(Node):
    def __init__(self):
        super().__init__('arm_slider_gui')
        self.publisher_ = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.joint_specs = [
            ('joint1', 'Joint 1 — Base Yaw (Servo D1)', -1.57, 1.57),
            ('joint2', 'Joint 2 — Shoulder Pitch (Servo D2)', -1.57, 1.57),
            ('joint3', 'Joint 3 — Elbow Pitch', -2.09, 2.09),
            ('joint4', 'Joint 4 — Wrist Pitch', -1.57, 1.57),
        ]

        self.root = tk.Tk()
        self.root.title('ROS 2 4-DOF Arm Trajectory Controller')
        self.root.geometry('460x420')
        self.root.resizable(False, False)

        self.sliders = {}
        self.deg_labels = {}

        header = tk.Label(
            self.root,
            text='Drag sliders and release to command Gazebo, RViz2 & Servos',
            font=('Sans', 10, 'bold'),
            pady=10,
        )
        header.pack()

        for name, label_text, min_val, max_val in self.joint_specs:
            frame = tk.Frame(self.root, padx=16, pady=4)
            frame.pack(fill='x')

            top_row = tk.Frame(frame)
            top_row.pack(fill='x')

            tk.Label(top_row, text=label_text, anchor='w').pack(side='left')
            deg_lbl = tk.Label(top_row, text='0.00 rad (90°)', fg='#1a73e8')
            deg_lbl.pack(side='right')
            self.deg_labels[name] = deg_lbl

            slider = tk.Scale(
                frame,
                from_=min_val,
                to=max_val,
                resolution=0.01,
                orient='horizontal',
                showvalue=False,
                command=lambda val, n=name: self.on_slider_move(n, float(val)),
            )
            slider.set(0.0)
            slider.bind('<ButtonRelease-1>', lambda _event: self.publish_trajectory())
            slider.pack(fill='x')
            self.sliders[name] = slider

        btn_frame = tk.Frame(self.root, pady=16)
        btn_frame.pack()

        tk.Button(
            btn_frame,
            text='Send Pose',
            width=14,
            bg='#1a73e8',
            fg='white',
            command=self.publish_trajectory,
        ).pack(side='left', padx=8)

        tk.Button(
            btn_frame,
            text='Reset Home (0.0)',
            width=16,
            command=self.reset_home,
        ).pack(side='left', padx=8)

    def on_slider_move(self, name: str, rad_val: float):
        servo_deg = max(0, min(180, int(round(math.degrees(rad_val) + 90.0))))
        self.deg_labels[name].config(text=f'{rad_val:+.2f} rad ({servo_deg}°)')

    def reset_home(self):
        for name, slider in self.sliders.items():
            slider.set(0.0)
            self.on_slider_move(name, 0.0)
        self.publish_trajectory()

    def publish_trajectory(self):
        positions = [float(self.sliders[name].get()) for name, _, _, _ in self.joint_specs]

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = [name for name, _, _, _ in self.joint_specs]

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=1, nanosec=0)
        msg.points.append(point)

        self.publisher_.publish(msg)
        self.get_logger().info(f'GUI published trajectory: {positions}')

    def run(self):
        def spin_ros():
            if rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.01)
                self.root.after(20, spin_ros)

        self.root.after(20, spin_ros)
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = ArmSliderGUI()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
