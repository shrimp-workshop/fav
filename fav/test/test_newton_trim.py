"""Regression checks for the installed FAV launch. Source install/setup.bash first."""
import importlib.util
import subprocess
import tempfile
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
import numpy as np
import yaml

from fav_newton_trim import apply_ballast

SHARE = get_package_share_path('fav')
SPEC = importlib.util.spec_from_file_location(
    'newton_launch', SHARE / 'launch/spawn_bluerov_with_gripper.launch.py')
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


def spawn(**options):
    context = LaunchContext()
    context.launch_configurations.update({'vehicle_name': 'test_rov', **options})
    actions = LAUNCH.spawn(context)
    description = dict(actions[0].launch_arguments)['robot_description']
    # The upstream spawn launch passes the XML through the ROS YAML parser.
    assert isinstance(yaml.safe_load(description), str)
    return description


def hull(xml):
    return ET.fromstring(xml).find("link[@name='test_rov/base_link']/inertial")


class NewtonTrim(unittest.TestCase):
    def test_default_export(self):
        xml = spawn()
        mass = float(hull(xml).find('mass').get('value'))
        self.assertAlmostEqual(mass, 10.7555)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'robot.urdf'
            path.write_text(xml)
            sdf = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', str(path)]))
        plugins = sdf.findall("model/plugin[@filename='buoyancy']/buoyancy")
        self.assertEqual(len(plugins), 2)
        lift = {}
        for plugin in plugins:
            name = plugin.findtext('link_name')
            link = sdf.find(f"model/link[@name='{name}']")
            lift[name] = float(plugin.findtext('compensation')) * float(link.findtext('inertial/mass'))
        self.assertAlmostEqual(lift['test_rov/base_link'], 11.011)
        self.assertAlmostEqual(lift['test_rov/gripper/body'], 0.257)

    def test_explicit_and_disabled(self):
        for options in [{'newton_ballast': 'off'}, {'gripper_mount_xyz': '0.2 0 -0.1'},
                        {'gripper_mount_rpy': '0 0 0'}]:
            self.assertEqual(float(hull(spawn(**options)).find('mass').get('value')), 11.)
        original = spawn(newton_ballast='off')
        self.assertEqual(spawn(robot_description=original), original)
        base = spawn(use_gripper='false')
        self.assertNotIn('/gripper/', base)
        self.assertEqual(float(hull(base).find('mass').get('value')), 11.)
        self.assertEqual(len(ET.fromstring(base).findall("gazebo/plugin[@filename='buoyancy']")), 1)

    def test_ballast_mass_properties(self):
        xml = spawn(newton_ballast='-0.1 0.1 0 0,0.1 -0.1 0 0')
        actual = hull(xml)
        self.assertAlmostEqual(float(actual.find('mass').get('value')), 11.)
        cg = np.fromstring(actual.find('origin').get('xyz'), sep=' ')
        np.testing.assert_allclose(cg, [-0.02/11, 0, 0])
        self.assertAlmostEqual(float(actual.find('inertia').get('iyy')), 0.15-11*cg[0]**2)
        original = spawn(newton_ballast='off')
        for change in [[-12, 0, 0, 0], [1, float('nan'), 0, 0], [-1, 1, 0, 0], [0, 1]]:
            with self.assertRaises(ValueError):
                apply_ballast(original, 'test_rov', [change])


if __name__ == '__main__':
    unittest.main()
