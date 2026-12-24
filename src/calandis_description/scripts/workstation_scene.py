#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

class WorkstationScenePublisher(Node):
    def __init__(self):
        super().__init__('workstation_scene_publisher')
        self.pub = self.create_publisher(MarkerArray, '/workstation_markers', 10)
        self.timer = self.create_timer(1.0, self.publish_scene)
        self.get_logger().info('Publishing hollow BOX 1-3 containers and Cube Sorting Area on /workstation_markers')

    def _make_box_marker(self, marker_id, ns, x, y, z, sx, sy, sz, rgba):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = marker_id
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.w = 1.0
        m.scale.x = float(sx)
        m.scale.y = float(sy)
        m.scale.z = float(sz)
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def _make_hollow_container(self, start_id, ns, cx, cy, length_x, width_y, height_z, wall_t, rgba):
        """Builds an open-top hollow container from 5 thin slabs: floor + 4 walls."""
        markers = []
        # Bottom floor resting flat on Z = 0.0
        markers.append(self._make_box_marker(
            start_id + 0, ns,
            cx, cy, wall_t / 2.0,
            length_x, width_y, wall_t, rgba
        ))
        # Front wall (+X)
        markers.append(self._make_box_marker(
            start_id + 1, ns,
            cx + (length_x - wall_t) / 2.0, cy, height_z / 2.0,
            wall_t, width_y, height_z, rgba
        ))
        # Back wall (-X)
        markers.append(self._make_box_marker(
            start_id + 2, ns,
            cx - (length_x - wall_t) / 2.0, cy, height_z / 2.0,
            wall_t, width_y, height_z, rgba
        ))
        # Left wall (+Y)
        markers.append(self._make_box_marker(
            start_id + 3, ns,
            cx, cy + (width_y - wall_t) / 2.0, height_z / 2.0,
            length_x - 2.0 * wall_t, wall_t, height_z, rgba
        ))
        # Right wall (-Y)
        markers.append(self._make_box_marker(
            start_id + 4, ns,
            cx, cy - (width_y - wall_t) / 2.0, height_z / 2.0,
            length_x - 2.0 * wall_t, wall_t, height_z, rgba
        ))
        return markers

    def _make_text_marker(self, marker_id, text, x, y, z):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'labels'
        m.id = marker_id
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.w = 1.0
        m.scale.z = 0.032
        m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 1.0, 1.0, 1.0)
        m.text = text
        return m

    def publish_scene(self):
        arr = MarkerArray()

        # Container dimensions (meters)
        bx, by, bz = 0.12, 0.12, 0.08
        wall_thickness = 0.008

        # BOX 1 (RED) - hollow container
        arr.markers.extend(self._make_hollow_container(
            10, 'boxes', 0.42, 0.18, bx, by, bz, wall_thickness, (0.90, 0.15, 0.15, 0.85)
        ))
        arr.markers.append(self._make_text_marker(101, 'BOX 1 (RED)', 0.42, 0.18, bz + 0.04))

        # BOX 2 (GREEN) - hollow container
        arr.markers.extend(self._make_hollow_container(
            20, 'boxes', 0.42, 0.00, bx, by, bz, wall_thickness, (0.15, 0.80, 0.25, 0.85)
        ))
        arr.markers.append(self._make_text_marker(102, 'BOX 2 (GREEN)', 0.42, 0.00, bz + 0.04))

        # BOX 3 (YELLOW) - hollow container
        arr.markers.extend(self._make_hollow_container(
            30, 'boxes', 0.42, -0.18, bx, by, bz, wall_thickness, (0.95, 0.85, 0.15, 0.85)
        ))
        arr.markers.append(self._make_text_marker(103, 'BOX 3 (YELLOW)', 0.42, -0.18, bz + 0.04))

        # Cube Sorting Area on the left side (+Y)
        arr.markers.append(self._make_box_marker(40, 'sorting_zone', 0.18, 0.36, 0.002, 0.28, 0.22, 0.004, (0.95, 0.90, 0.40, 0.30)))
        arr.markers.append(self._make_text_marker(110, 'Cube Sorting Area', 0.18, 0.36, 0.08))

        # Sample Red, Green, and Yellow cubes resting on the tabletop (size = 0.035 m)
        arr.markers.append(self._make_box_marker(50, 'cubes', 0.24, 0.31, 0.0175, 0.035, 0.035, 0.035, (0.95, 0.10, 0.10, 1.0)))
        arr.markers.append(self._make_box_marker(51, 'cubes', 0.18, 0.40, 0.0175, 0.035, 0.035, 0.035, (0.10, 0.85, 0.20, 1.0)))
        arr.markers.append(self._make_box_marker(52, 'cubes', 0.12, 0.32, 0.0175, 0.035, 0.035, 0.035, (0.98, 0.88, 0.10, 1.0)))

        self.pub.publish(arr)

def main(args=None):
    rclpy.init(args=args)
    node = WorkstationScenePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
