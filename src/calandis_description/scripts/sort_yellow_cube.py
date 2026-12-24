#!/usr/bin/env python3
import os
import time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from visualization_msgs.msg import Marker

YAML_PATH = os.path.expanduser(
    '~/master_ros2_ws/src/calandis_description/config/pick_place_poses.yaml'
)

ARM_JOINTS = [
    'j1_base_yaw',
    'j2_shoulder_pitch',
    'j3_elbow_pitch',
    'j4_wrist_pitch',
    'j5_gripper_roll',
]
GRIPPER_JOINTS = ['j6_gripper_open_close']

GRIPPER_OPEN = 0.016
GRIPPER_CLOSE = -0.009

WAYPOINT_ORDER = [
    '1_home',
    '2_pre_grasp',
    '3_grasp',
    '4_lift',
    '5_above_box',
    '6_place',
    '7_retreat',
    '8_return_home',
]


class YellowCubeSorter(Node):
    def __init__(self):
        super().__init__('yellow_cube_sorter')
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory'
        )
        self.marker_pub = self.create_publisher(Marker, '/yellow_cube_sorted', 10)

        with open(YAML_PATH, 'r') as f:
            self.data = yaml.safe_load(f)['yellow_cube']

        # Fall back to recorded 3_grasp / 6_place xy if YAML still has [0.0, 0.0]
        cp = self.data['cube_position']
        if cp[0] == 0.0 and cp[1] == 0.0:
            grasp_xyz = self.data['waypoints']['3_grasp']['tf_xyz']
            self.cube_start = [grasp_xyz[0], grasp_xyz[1], 0.0175]
        else:
            self.cube_start = cp

        bp = self.data['box_position']
        if bp[0] == 0.0 and bp[1] == 0.0:
            place_xyz = self.data['waypoints']['6_place']['tf_xyz']
            self.box_pos = [place_xyz[0], place_xyz[1], 0.0255]
        else:
            self.box_pos = bp

        # State: 'table', 'attached', 'placed'
        self.cube_state = 'table'
        self.create_timer(0.05, self.publish_cube_marker)

    def publish_cube_marker(self):
        m = Marker()
        m.ns = 'yellow_cube_active'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.scale.x = 0.035
        m.scale.y = 0.035
        m.scale.z = 0.035
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 0.0
        m.color.a = 1.0
        m.header.stamp = self.get_clock().now().to_msg()

        if self.cube_state == 'table':
            m.header.frame_id = 'base_link'
            m.pose.position.x = float(self.cube_start[0])
            m.pose.position.y = float(self.cube_start[1])
            m.pose.position.z = float(self.cube_start[2])
        elif self.cube_state == 'attached':
            m.header.frame_id = 'gripper_tcp'
            m.pose.position.x = 0.0
            m.pose.position.y = 0.0
            m.pose.position.z = 0.0
        else:
            m.header.frame_id = 'base_link'
            m.pose.position.x = float(self.box_pos[0])
            m.pose.position.y = float(self.box_pos[1])
            m.pose.position.z = 0.0255

        m.pose.orientation.w = 1.0
        self.marker_pub.publish(m)

    def send_trajectory(self, client, joint_names, positions, duration_sec=2.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joint_names

        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        point.time_from_start = Duration(
            sec=int(duration_sec),
            nanosec=int((duration_sec - int(duration_sec)) * 1e9),
        )
        goal.trajectory.points = [point]

        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def run(self):
        self.get_logger().info('Waiting for arm_controller and gripper_controller...')
        self.arm_client.wait_for_server()
        self.gripper_client.wait_for_server()
        self.get_logger().info('Controllers ready! Starting 8-step Yellow cube sort.')

        waypoints = self.data['waypoints']

        for wp_name in WAYPOINT_ORDER:
            wp = waypoints[wp_name]
            joints = wp['joints']
            gripper_target = GRIPPER_OPEN if wp['gripper'] == 'open' else GRIPPER_CLOSE

            self.get_logger().info(f'---> Step: {wp_name} | gripper={wp["gripper"]}')

            # Move arm
            self.send_trajectory(self.arm_client, ARM_JOINTS, joints, duration_sec=2.0)

            # Actuate gripper
            self.send_trajectory(self.gripper_client, GRIPPER_JOINTS, [gripper_target], duration_sec=0.8)

            # Update kinematic attach/detach state
            if wp_name == '3_grasp':
                self.cube_state = 'attached'
                self.get_logger().info('     [ATTACHED] Yellow cube to gripper_tcp')
            elif wp_name == '6_place':
                self.cube_state = 'placed'
                self.get_logger().info('     [DETACHED] Yellow cube into BOX 3 (Yellow)')

            time.sleep(0.4)

        self.get_logger().info('Yellow cube sort complete! Keeping marker alive (Ctrl+C to exit).')
        rclpy.spin(self)


def main():
    rclpy.init()
    node = YellowCubeSorter()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
