#!/usr/bin/env python3
import os
import sys
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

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

WAYPOINTS = [
    ('1_home',        'open',  'Home state (all joints near 0.0)'),
    ('2_pre_grasp',   'open',  'Hovering directly above the cube'),
    ('3_grasp',       'close', 'Lowered onto the cube (close gripper)'),
    ('4_lift',        'close', 'Straight up clearing the container walls'),
    ('5_above_box',   'close', 'Hovering directly above the target box'),
    ('6_place',       'open',  'Lowered inside the target box (open gripper)'),
    ('7_retreat',     'open',  'Straight back up out of the target box'),
    ('8_return_home', 'open',  'Return to home state'),
]


class PoseRecorder(Node):
    def __init__(self, cube_key):
        super().__init__('pose_recorder')
        self.cube_key = cube_key
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_joints = None
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)

    def _joint_cb(self, msg):
        joint_map = dict(zip(msg.name, msg.position))
        if all(j in joint_map for j in ARM_JOINTS):
            self.latest_joints = [round(float(joint_map[j]), 4) for j in ARM_JOINTS]

    def get_current_pose(self):
        # Spin briefly to ensure fresh TF and joint_states
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)

        if self.latest_joints is None:
            self.get_logger().error('No /joint_states received yet!')
            return None

        try:
            t = self.tf_buffer.lookup_transform(
                'base_link', 'gripper_tcp', rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().error(f'TF lookup failed: {e}')
            return None

        tr = t.transform.translation
        rot = t.transform.rotation
        return {
            'tf_xyz': [round(tr.x, 3), round(tr.y, 3), round(tr.z, 3)],
            'tf_quat': [round(rot.x, 3), round(rot.y, 3), round(rot.z, 3), round(rot.w, 3)],
            'joints': list(self.latest_joints),
        }


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('green_cube', 'yellow_cube', 'red_cube'):
        print('Usage: python3 record_poses.py <green_cube|yellow_cube|red_cube>')
        sys.exit(1)

    cube_key = sys.argv[1]
    rclpy.init()
    node = PoseRecorder(cube_key)

    # Load existing YAML so red_cube is preserved
    data = {}
    if os.path.exists(YAML_PATH):
        with open(YAML_PATH, 'r') as f:
            data = yaml.safe_load(f) or {}

    if cube_key not in data:
        data[cube_key] = {
            'cube_position': [0.0, 0.0, 0.0175],
            'box_position': [0.0, 0.0, 0.04],
            'waypoints': {},
        }

    print(f'\n=== Recording waypoints for: {cube_key} ===')
    print('Move the arm in RViz, click "Plan & Execute", then press ENTER here to record.\n')

    recorded = {}
    for wp_name, gripper_state, hint in WAYPOINTS:
        input(f'[{wp_name}] {hint} (gripper={gripper_state}) -> Press ENTER to capture...')
        pose = node.get_current_pose()
        while pose is None:
            input('  Could not read TF/joints. Make sure demo.launch.py is running, then press ENTER to retry...')
            pose = node.get_current_pose()

        pose['gripper'] = gripper_state
        recorded[wp_name] = pose
        print(f'  Saved {wp_name}: xyz={pose["tf_xyz"]} joints={pose["joints"]}')

    data[cube_key]['waypoints'] = recorded
    with open(YAML_PATH, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)

    print(f'\nAll 8 waypoints for "{cube_key}" saved to {YAML_PATH}!')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
