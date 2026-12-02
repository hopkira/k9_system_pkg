"""Check command-path and sensor ownership without starting hardware processes."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch


@unittest.skipUnless(importlib.util.find_spec('launch_ros'), 'requires ROS 2 launch')
class SensorLaunchTest(unittest.TestCase):
    def test_platform_and_switches(self):
        from launch import LaunchContext, LaunchDescription
        from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription

        path = Path(__file__).resolve().parents[1] / 'launch/k9.launch.py'
        spec = importlib.util.spec_from_file_location('k9_launch', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for platform in ('pi', 'jetson', 'all', 'commissioning'):
            for camera, floor in [(True, True), (True, False), (False, True)]:
                with self.subTest(platform=platform, camera=camera, floor=floor):
                    ctx = LaunchContext()
                    ctx.launch_configurations.update(platform=platform, enable_oak=str(camera),
                                                     enable_oak_floor_filter=str(floor))
                    with patch.object(module, 'get_package_share_directory',
                                      side_effect=lambda name: '/test/' + name):
                        for action in module.generate_launch_description().entities:
                            if isinstance(action, DeclareLaunchArgument):
                                action.execute(ctx)
                        actions = module.launch_nodes(ctx)
                    paths = []
                    for action in actions:
                        group = action.get_sub_entities() if isinstance(action, GroupAction) else [action]
                        for include in group:
                            if isinstance(include, IncludeLaunchDescription):
                                source = include.launch_description_source
                                with patch.object(source, "_get_launch_description", return_value=LaunchDescription()):
                                    source.get_launch_description(ctx)
                                paths.append(Path(source.location).name)
                    pi = platform in ('pi', 'all')
                    jetson = platform in ('jetson', 'all')
                    self.assertEqual(paths.count('command_path.launch.py'), int(pi))
                    self.assertEqual(paths.count('notification.launch.py'), int(jetson))
                    self.assertEqual(paths.count('oak.launch.py'), int(jetson and camera))
                    self.assertEqual(paths.count('oak_floor_filter.launch.py'), int(jetson and camera and floor))


if __name__ == '__main__':
    unittest.main()
