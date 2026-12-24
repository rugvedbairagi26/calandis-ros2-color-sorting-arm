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
from visualization_msgs.msg import Marker, MarkerArray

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

CUBE_CONFIG = [
    ('red_cube',    'BOX 1 (Red)',    (1.0, 0.0, 0.0)),
    ('green_cube',  'BOX 2 (Green)',  (0.0, 1.0, 0.0)),
    ('yellow_cube', 'BOX 3 (Yellow)', (1.0, 1.0, 0.0)),
]


class AllCubesSorter(Node):
    def __init__(self):
        super().__init__('all_cubes_sorter')
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )
        self.gripper_client = ActionClient(
            self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory'
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/all_cubes_sorted', 10)

        with open(YAML_PATH, 'r') as f:
            self.all_data = yaml.safe_load(f)

        self.cubes = {}
        for key, label, color in CUBE_CONFIG:
            entry = self.all_data[key]
            cp = entry['cube_position']
            if cp[0] == 0.0 and cp[1] == 0.0:
                g = entry['waypoints']['3_grasp']['tf_xyz']
                start_pos = [g[0], g[1], 0.0175]
            else:
                start_pos = cp

            bp = entry['box_position']
            if bp[0] == 0.0 and bp[1] == 0.0:
                p = entry['waypoints']['6_place']['tf_xyz']
                box_pos = [p[0], p[1], 0.0255]
            else:
                box_pos = bp

            self.cubes[key] = {
                'label': label,
                'color': color,
                'start': start_pos,
                'box': box_pos,
                'waypoints': entry['waypoints'],
                'state': 'table',  # 'table', 'attached', 'placed'
            }

        self.create_timer(0.02, self.publish_all_markers)

    def publish_all_markers(self):
        arr = MarkerArray()
        from builtin_interfaces.msg import Time
        now = Time(sec=0, nanosec=0)
        for idx, (key, _, _) in enumerate(CUBE_CONFIG):
            c = self.cubes[key]
            m = Marker()
            m.ns = key
            m.id = idx
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.lifetime = Duration(sec=0, nanosec=0)
            m.scale.x = 0.035
            m.scale.y = 0.035
            m.scale.z = 0.035
            m.color.r, m.color.g, m.color.b = c['color']
            m.color.a = 1.0
            m.header.stamp = now

            if c['state'] == 'table':
                m.header.frame_id = 'base_link'
                m.pose.position.x = float(c['start'][0])
                m.pose.position.y = float(c['start'][1])
                m.pose.position.z = float(c['start'][2])
            elif c['state'] == 'attached':
                m.header.frame_id = 'gripper_tcp'
                m.pose.position.x = 0.0
                m.pose.position.y = 0.0
                m.pose.position.z = 0.0
            else:
                m.header.frame_id = 'base_link'
                m.pose.position.x = float(c['box'][0])
                m.pose.position.y = float(c['box'][1])
                m.pose.position.z = 0.0255

            m.pose.orientation.w = 1.0
            arr.markers.append(m)

        self.marker_pub.publish(arr)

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
        self.get_logger().info('Controllers ready! Starting full sequence: Red -> Green -> Yellow.')

        for key, label, _ in CUBE_CONFIG:
            c = self.cubes[key]
            self.get_logger().info(f'\n========== Sorting {key} -> {label} ==========')
            waypoints = c['waypoints']

            for wp_name in WAYPOINT_ORDER:
                wp = waypoints[wp_name]
                joints = wp['joints']
                gripper_target = GRIPPER_OPEN if wp['gripper'] == 'open' else GRIPPER_CLOSE

                self.get_logger().info(f'  [{key}] Step: {wp_name} | gripper={wp["gripper"]}')
                self.send_trajectory(self.arm_client, ARM_JOINTS, joints, duration_sec=2.0)
                self.send_trajectory(self.gripper_client, GRIPPER_JOINTS, [gripper_target], duration_sec=0.8)

                if wp_name == '3_grasp':
                    c['state'] = 'attached'
                    self.get_logger().info(f'    [ATTACHED] {key} to gripper_tcp')
                elif wp_name == '6_place':
                    c['state'] = 'placed'
                    self.get_logger().info(f'    [DETACHED] {key} into {label}')

                time.sleep(0.3)

        self.get_logger().info('\nAll 3 cubes sorted! Keeping markers alive (Ctrl+C to exit).')
        rclpy.spin(self)


def main():
    rclpy.init()
    node = AllCubesSorter()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
