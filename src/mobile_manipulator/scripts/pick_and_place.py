#!/usr/bin/env python3
# Main script that runs the pick-and-place task:
# 1. Go to pickup table using Nav2
# 2. Line up with the red cube using the RGB-D camera
# 3. Grab and lift the cube with the arm + gripper
# 4. Carry it to the green drop-off table
# 5. Center on the table with LiDAR, drop the cube, and drive back home

import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import PoseStamped, Twist, PointStamped
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_JOINTS = [
    'arm_base_yaw_joint',
    'shoulder_pitch_joint',
    'elbow_pitch_joint',
    'wrist_pitch_joint',
]

GRIPPER_JOINTS = [
    'left_finger_joint',
    'right_finger_joint',
]

# Tested arm joint angles (in radians) for the 0.59m tables
ARM_POSES = {
    'home':      [0.0, -0.35, 1.55,  0.37],
    'pre_grasp': [0.0,  0.50, 1.45, -0.38],
    'grasp':     [0.0,  0.88, 1.35, -0.66],
    'carry':     [0.0, -0.15, 1.40, -0.10],
    'drop':      [0.0,  0.85, 1.35, -0.63],
}

OPEN_GRIPPER  = [0.040, 0.040]
CLOSE_GRIPPER = [0.021, 0.021]


class PickAndPlace(Node):
    def __init__(self):
        super().__init__('pick_and_place')

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory'
        )
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.cube_pos = None
        self.cube_time = 0.0
        self.front_dist = None
        self.table_angle = None

        self.create_subscription(PointStamped, '/detected_object/point', self.on_cube, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

    def on_cube(self, msg):
        self.cube_pos = msg
        self.cube_time = time.monotonic()

    def on_scan(self, msg):
        angles = msg.angle_min + np.arange(len(msg.ranges)) * msg.angle_increment
        ranges = np.asarray(msg.ranges)

        # Center beam distance straight ahead (+/- 6 deg)
        front = ranges[(angles >= -0.10) & (angles <= 0.10)]
        good_front = front[np.isfinite(front) & (front > msg.range_min) & (front < msg.range_max)]
        if good_front.size > 0:
            self.front_dist = float(np.median(good_front))

        # Find the horizontal center angle of the table in front (+/- 50 deg, < 1.35m)
        table_mask = (
            (angles >= -0.85) & (angles <= 0.85)
            & np.isfinite(ranges) & (ranges > 0.12) & (ranges < 1.35)
        )
        if np.any(table_mask):
            self.table_angle = float(np.mean(angles[table_mask]))
        else:
            self.table_angle = None

    def wait_sec(self, sec):
        stop = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < stop:
            rclpy.spin_once(self, timeout_sec=0.05)

    def go_to(self, x, y, yaw, name, retries=2):
        self.nav_client.wait_for_server()

        for attempt in range(1, retries + 1):
            self.get_logger().info(f'Going to {name} ({x:.2f}, {y:.2f}) [try {attempt}/{retries}]...')
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = Time(sec=0, nanosec=0)
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

            send_fut = self.nav_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_fut)
            handle = send_fut.result()

            if not handle or not handle.accepted:
                self.get_logger().warn(f'Nav2 rejected goal for {name}, retrying...')
                self.wait_sec(2.0)
                continue

            res_fut = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_fut)
            status = res_fut.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f'Arrived at {name}.')
                return True

            self.get_logger().warn(f'Nav2 ended with status={status} for {name}, retrying...')
            self.wait_sec(2.0)

        self.get_logger().error(f'Could not reach {name}.')
        return False

    def move_arm(self, pose_name, sec=2.2):
        self.arm_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS

        pt = JointTrajectoryPoint()
        pt.positions = ARM_POSES[pose_name]
        pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec - int(sec)) * 1e9))
        goal.trajectory.points = [pt]

        self.get_logger().info(f'Moving arm -> {pose_name}')
        send_fut = self.arm_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        handle = send_fut.result()
        if not handle or not handle.accepted:
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        return True

    def move_gripper(self, pos, action_name, sec=1.2):
        self.gripper_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = GRIPPER_JOINTS

        pt = JointTrajectoryPoint()
        pt.positions = pos
        pt.time_from_start = Duration(sec=int(sec), nanosec=int((sec - int(sec)) * 1e9))
        goal.trajectory.points = [pt]

        self.get_logger().info(f'Gripper: {action_name}')
        send_fut = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        handle = send_fut.result()
        if not handle or not handle.accepted:
            return False

        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        return True

    def approach_cube(self, stop_dist=0.41, timeout=18.0):
        # Slowly center the red cube in the camera and drive up to grasping distance
        self.get_logger().info('Aligning with red cube using camera...')
        start = time.monotonic()
        cmd = Twist()

        while rclpy.ok() and (time.monotonic() - start) < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.cube_pos is None or (time.monotonic() - self.cube_time) > 1.0:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.18
                self.vel_pub.publish(cmd)
                continue

            dist = self.cube_pos.point.x
            side_err = self.cube_pos.point.y
            if dist <= 0.0:
                continue

            dist_err = dist - stop_dist
            if abs(dist_err) < 0.035 and abs(side_err) < 0.08:
                self.get_logger().info(f'Lined up with cube (dist={dist:.2f}m).')
                break

            cmd.linear.x = max(-0.08, min(0.14, 0.45 * dist_err))
            cmd.angular.z = max(-0.35, min(0.35, -0.85 * side_err))
            self.vel_pub.publish(cmd)

        self.vel_pub.publish(Twist())
        self.wait_sec(0.5)

    def dock_to_table(self, stop_dist=0.22, timeout=14.0):
        # Aim directly at the middle of the green table using LiDAR, then creep forward
        self.get_logger().info('Centering and docking to drop-off table using LiDAR...')
        start = time.monotonic()
        cmd = Twist()

        while rclpy.ok() and (time.monotonic() - start) < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.front_dist is None or self.table_angle is None:
                continue

            angle_err = self.table_angle
            dist_err = self.front_dist - stop_dist

            # Stop once centered and at target distance from table edge
            if dist_err <= 0.015 and abs(angle_err) < 0.08:
                self.get_logger().info(
                    f'Centered on table (dist={self.front_dist:.2f}m, angle={angle_err:.2f}rad).'
                )
                break

            # Turn in place first if pointing too far off-center
            if abs(angle_err) > 0.10:
                cmd.linear.x = 0.0
                cmd.angular.z = max(-0.30, min(0.30, 0.9 * angle_err))
            else:
                cmd.linear.x = max(0.0, min(0.09, 0.35 * dist_err)) if dist_err > 0.015 else 0.0
                cmd.angular.z = max(-0.22, min(0.22, 0.7 * angle_err))

            self.vel_pub.publish(cmd)

        self.vel_pub.publish(Twist())
        self.wait_sec(0.5)

    def reverse_a_bit(self, sec=2.0):
        cmd = Twist()
        cmd.linear.x = -0.10
        stop = time.monotonic() + sec
        while rclpy.ok() and time.monotonic() < stop:
            self.vel_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.vel_pub.publish(Twist())
        self.wait_sec(0.4)

    def run(self):
        self.get_logger().info('Starting pick and place mission...')
        self.move_arm('home')
        self.move_gripper(OPEN_GRIPPER, 'open')

        # Step 1: Drive to pickup table
        if not self.go_to(2.60, 1.80, 0.0, 'pickup table'):
            return

        # Step 2: Detect and move close to cube
        self.approach_cube(stop_dist=0.41)

        # Step 3: Grab cube and lift it up
        self.move_arm('pre_grasp', 2.2)
        self.move_arm('grasp', 2.0)
        self.wait_sec(0.5)
        self.move_gripper(CLOSE_GRIPPER, 'close')
        self.wait_sec(0.8)
        self.move_arm('pre_grasp', 2.0)
        self.move_arm('carry', 2.5)
        self.reverse_a_bit(2.0)

        # Step 4: Carry cube to drop-off table (leave ~0.8m runway for LiDAR centering)
        if not self.go_to(2.60, -1.80, 0.0, 'drop-off table'):
            return

        # Step 5: Center on green table, drop cube, and return home
        self.dock_to_table(stop_dist=0.22)
        self.move_arm('pre_grasp', 2.0)
        self.move_arm('drop', 2.0)
        self.wait_sec(0.4)
        self.move_gripper(OPEN_GRIPPER, 'release')
        self.wait_sec(0.6)
        self.move_arm('pre_grasp', 1.8)
        self.move_arm('home', 2.0)
        self.reverse_a_bit(2.0)

        self.go_to(0.0, 0.0, 0.0, 'home base')
        self.get_logger().info('Mission finished!')


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlace()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
