#!/usr/bin/env python3
"""Manual ROS integration test; use an isolated ROS_DOMAIN_ID (see docs)."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import SetBool
import yaml


class ManagerSwitchingTest(unittest.TestCase):
    def test_switch_reload_and_reject(self):
        config = Path(__file__).resolve().parents[1] / 'config'
        with tempfile.TemporaryDirectory(prefix='livo_manager_test_') as directory:
            directory = Path(directory)
            paths = {}
            for name in ('mid360.yaml', 'mid360_with_cam.yaml', 'd435i.yaml'):
                paths[name] = directory / name
                paths[name].write_text((config / name).read_text())
            command = [
                'ros2', 'launch', 'fast_livo', 'mid360.launch.py',
                'mode:=lio', 'use_sim_time:=true', 'use_rviz:=false',
                f'lio_params_file:={paths["mid360.yaml"]}',
                f'livo_params_file:={paths["mid360_with_cam.yaml"]}',
                f'camera_params_file:={paths["d435i.yaml"]}',
            ]
            with (directory / 'launch.log').open('w+') as log:
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                           start_new_session=True)
                rclpy.init()
                node = rclpy.create_node('manager_integration_test')
                service = node.create_client(SetBool, '/set_livo_mode')
                parameters = node.create_client(GetParameters, '/fast_livo2/get_parameters')
                replay = None
                replay_log = (directory / 'replay.log').open('w+')
                cloud_count = [0]
                rgb_count = [0]

                def count_cloud(message):
                    if message.width * message.height > 0:
                        cloud_count[0] += 1

                def count_rgb(message):
                    if message.width * message.height > 0:
                        rgb_count[0] += 1

                node.create_subscription(PointCloud2, '/cloud_registered_intensity', count_cloud, 10)
                node.create_subscription(PointCloud2, '/cloud_registered_rgb', count_rgb, 10)

                def await_mapping(livo=False):
                    # Idle switching never exercises buffers allocated in PCL.
                    # Wait through fresh IMU initialization and several real
                    # mapping frames before replacing a populated estimator.
                    if replay is None:
                        return
                    start = time.monotonic()
                    deadline = start + 25.0
                    initial_clouds, initial_rgb = cloud_count[0], rgb_count[0]
                    while time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=0.1)
                        self.assertIsNone(process.poll(), 'Mapper crashed during sensor processing')
                        if (time.monotonic() - start >= 5.0 and
                                cloud_count[0] - initial_clouds >= 5 and
                                (not livo or rgb_count[0] > initial_rgb)):
                            print(f'Populated {"LIVO" if livo else "LIO"}: '
                                  f'{cloud_count[0] - initial_clouds} clouds, '
                                  f'{rgb_count[0] - initial_rgb} RGB clouds')
                            return
                    self.fail('Timed out waiting for populated mapping state')

                def call(client, request):
                    self.assertTrue(client.wait_for_service(timeout_sec=15.0))
                    future = client.call_async(request)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
                    self.assertTrue(future.done(), 'Service timed out with frozen simulation clock')
                    return future.result()

                def switch(enabled, changed=True, success=True):
                    response = call(service, SetBool.Request(data=enabled))
                    self.assertEqual(response.success, success, response.message)
                    if success:
                        expected = 'mapper reset' if changed else 'unchanged'
                        self.assertIn(expected, response.message)
                    return response

                def parameter(name):
                    # DDS discovery can lag behind a newly reconstructed node.
                    deadline = time.monotonic() + 15
                    while True:
                        values = call(parameters, GetParameters.Request(names=[name])).values
                        if values and values[0].type != 0:
                            return values[0]
                        self.assertLess(time.monotonic(), deadline)

                try:
                    self.assertTrue(service.wait_for_service(timeout_sec=30.0))
                    bag = os.environ.get('FAST_LIVO_TEST_BAG')
                    if bag:
                        replay = subprocess.Popen([
                            'ros2', 'bag', 'play', bag, '--clock', '--disable-keyboard-controls',
                            '--topics', '/livox/lidar', '/livox/imu', '/d435i/color/image_raw',
                            '/tf', '/tf_static',
                        ], stdout=replay_log, stderr=subprocess.STDOUT, start_new_session=True)
                    names = node.get_node_names()
                    self.assertEqual(names.count('fast_livo2'), 1, names)
                    self.assertNotIn('fast_livo2_manager', names)
                    self.assertEqual(parameter('common.img_en').integer_value, 0)
                    self.assertTrue(parameter('use_sim_time').bool_value)
                    await_mapping()
                    switch(False, changed=False)
                    for enabled in (True, False, True):
                        switch(enabled)
                        self.assertEqual(parameter('common.img_en').integer_value, int(enabled))
                        await_mapping(enabled)
                        switch(enabled, changed=False)

                    profile = paths['mid360_with_cam.yaml']
                    valid = profile.read_text()
                    profile.write_text('/**: [invalid YAML')
                    switch(True, success=False)
                    self.assertEqual(parameter('common.img_en').integer_value, 1)
                    profile.write_text(valid)
                    switch(True, changed=False)

                    data = yaml.safe_load(valid)
                    data['/**']['ros__parameters']['common']['img_en'] = 0
                    profile.write_text(yaml.safe_dump(data))
                    switch(True, success=False)
                    profile.write_text(valid)

                    # Failure after allocating VIOManager must safely clean up.
                    camera = paths['d435i.yaml']
                    valid_camera = camera.read_text()
                    data = yaml.safe_load(valid_camera)
                    data['/**']['ros__parameters']['camera']['model'] = 'invalid_model'
                    camera.write_text(yaml.safe_dump(data))
                    switch(False, success=False)
                    self.assertEqual(parameter('common.img_en').integer_value, 1)
                    camera.write_text(valid_camera)

                    data = yaml.safe_load(valid)
                    data['/**']['ros__parameters']['publish']['path_max_size'] = 1234
                    profile.write_text(yaml.safe_dump(data))
                    switch(True)
                    self.assertEqual(parameter('publish.path_max_size').integer_value, 1234)
                    switch(True, changed=False)
                    # Omitted keys must use constructor defaults, not retain
                    # values from the previous configuration on the same node.
                    del data['/**']['ros__parameters']['publish']['path_max_size']
                    profile.write_text(yaml.safe_dump(data))
                    switch(True)
                    self.assertEqual(parameter('publish.path_max_size').integer_value, 2000)
                    switch(False)
                    self.assertEqual(node.get_node_names().count('fast_livo2'), 1)
                    self.assertIsNone(process.poll(), 'Mapping process exited unexpectedly')
                except Exception:
                    log.flush()
                    log.seek(0)
                    print(log.read()[-20000:])
                    replay_log.flush()
                    replay_log.seek(0)
                    print(replay_log.read()[-4000:])
                    raise
                finally:
                    node.destroy_node()
                    rclpy.shutdown()
                    if replay and replay.poll() is None:
                        os.killpg(replay.pid, signal.SIGINT)
                        try:
                            replay.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            os.killpg(replay.pid, signal.SIGKILL)
                            replay.wait()
                    replay_log.close()
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGINT)
                        try:
                            process.wait(timeout=10)
                        except subprocess.TimeoutExpired:
                            os.killpg(process.pid, signal.SIGKILL)
                            process.wait()


if __name__ == '__main__':
    unittest.main()
