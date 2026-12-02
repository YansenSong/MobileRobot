"""Validate the new body, shared sensors, and installed model resources."""
from pathlib import Path
import unittest
import math
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


class TurtleBot4ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.share = Path(get_package_share_directory('simulation'))
        cls.robot = ET.fromstring(xacro.process_file(str(cls.share / 'robot/turtlebot4/robot.xacro')).toxml())

    def test_links_form_one_tree_without_duplicate_or_stock_sensor_frames(self):
        links = [link.get('name') for link in self.robot.findall('link')]
        self.assertEqual(len(links), len(set(links)))
        parents = {}
        for joint in self.robot.findall('joint'):
            parent = joint.find('parent').get('link')
            child = joint.find('child').get('link')
            self.assertIn(parent, links)
            self.assertIn(child, links)
            self.assertNotIn(child, parents)
            parents[child] = parent
        self.assertEqual(set(links) - parents.keys(), {'base_link'})
        for child in parents:
            visited = set()
            while child in parents:
                self.assertNotIn(child, visited)
                visited.add(child)
                child = parents[child]
            self.assertEqual(child, 'base_link')
        self.assertTrue({'laser_link', 'gyro_link', 'camera_link', 'camera_optical_link', 'livox_imu_link'} <= set(links))
        self.assertFalse(any(name.startswith(('oakd', 'rplidar')) or name == 'imu_link' for name in links))

    def test_every_mesh_resolves_inside_the_simulation_package(self):
        meshes = self.robot.findall('.//mesh')
        self.assertTrue(meshes)
        for mesh in meshes:
            uri = mesh.get('filename')
            self.assertTrue(uri.startswith('package://simulation/'), uri)
            self.assertTrue((self.share / uri.removeprefix('package://simulation/')).is_file(), uri)

    def test_imu_housing_cannot_support_the_robot_above_its_wheels(self):
        mount = self.robot.find("joint[@name='gyro_joint']/origin")
        imu_z = float(mount.get('xyz').split()[2])
        # The shared STL reaches z=-0.1 mm in its own frame. The wheels
        # bottom out at z=4.45 mm in base_link; the IMU must stay above them.
        self.assertGreater(imu_z - 0.0001, 0.00445 + 0.01)

    def test_simulation_commands_only_the_two_drive_wheels(self):
        robot = ET.fromstring(xacro.process_file(
            str(self.share / 'robot/turtlebot4/robot.xacro'),
            mappings={'simulation': 'true'}).toxml())
        control = robot.find('ros2_control')
        self.assertIsNotNone(control)
        self.assertEqual({joint.get('name') for joint in control.findall('joint')},
                         {'left_wheel_joint', 'right_wheel_joint'})
        for joint in control.findall('joint'):
            self.assertEqual(joint.find('command_interface').get('name'), 'velocity')

    def test_camera_housing_stays_below_lidar_lowest_scan_ray(self):
        def position(joint):
            return [float(v) for v in self.robot.find(f"joint[@name='{joint}']/origin").get('xyz').split()]
        camera = position('camera_joint')
        laser = position('laser_joint')
        mesh = self.share / 'robot/meshes/top_akm_bs_robot_meshes/camera_link.STL'
        data = mesh.read_bytes()
        triangles = struct.unpack_from('<I', data, 80)[0]
        vertices = [struct.unpack_from('<fff', data, 84 + i * 50 + 12 + j * 12)
                    for i in range(triangles) for j in range(3)]
        bounds = [(min(v[a] for v in vertices) + camera[a],
                   max(v[a] for v in vertices) + camera[a]) for a in range(3)]
        # Use the farthest AABB corner, not just mesh vertices, for a
        # conservative guarantee covering the surfaces between vertices.
        farthest = max(math.hypot(x-laser[0], y-laser[1])
                       for x in bounds[0] for y in bounds[1])
        lowest_ray_z = laser[2] - math.tan(math.radians(7)) * farthest
        self.assertLess(bounds[2][1], lowest_ray_z - .005)

    def test_sensor_configuration_is_shared_and_only_mounts_are_overridden(self):
        def mount(robot, name):
            return robot.find(f"joint[@name='{name}']/origin").get('xyz')
        original = ET.fromstring(xacro.process_file(str(self.share / 'robot/xacro/robot.xacro')).toxml())
        self.assertEqual(mount(original, 'laser_joint'), '-0.07777 0.00081 0.3842')
        self.assertEqual(mount(original, 'camera_joint'), '0.31239 -3.77e-05 0.1347')
        self.assertEqual(mount(self.robot, 'laser_joint'), '-0.04 0 0.397')
        self.assertEqual(mount(self.robot, 'camera_joint'), '0.13 0 0.325')
        for name in ['mid360_lidar', 'mid360_internal_imu', 'depth_camera_controller', 'imu_plugin']:
            source = original.find(f".//plugin[@name='{name}']")
            target = self.robot.find(f".//plugin[@name='{name}']")
            self.assertIsNotNone(source)
            self.assertIsNotNone(target)
            self.assertEqual(ET.canonicalize(ET.tostring(source, encoding='unicode')), ET.canonicalize(ET.tostring(target, encoding='unicode')))
        self.assertIsNone(self.robot.find('ros2_control'))


if __name__ == '__main__':
    unittest.main()
