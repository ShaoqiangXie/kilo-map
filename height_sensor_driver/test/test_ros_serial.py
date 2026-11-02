"""Integration tests against real ROS publishers/services and a Linux PTY."""

import os
import pty
import tempfile
import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from height_sensor_driver.node import HeightSensorNode
from height_sensor_driver.protocol import BAUD_COMMANDS, ENTER_CONFIG, RATE_10_HZ, ZERO_HEIGHT


class RosSerialTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.master, slave = pty.openpty()
        self.path = os.ttyname(slave)
        os.close(slave)
        os.set_blocking(self.master, False)
        self.executor = SingleThreadedExecutor()
        self.driver = None
        self.observer = Node('height_sensor_test_observer')
        self.executor.add_node(self.observer)
        self.heights, self.pressures, self.raw, self.arrivals = [], [], [], []
        self.stamped_heights = []
        self.observer.create_subscription(
            PointStamped, '/height_sensor/height_stamped', self.stamped_heights.append, qos_profile_sensor_data)
        self.observer.create_subscription(
            Float64, '/height_sensor/height', self._height, qos_profile_sensor_data)
        self.observer.create_subscription(
            FluidPressure, '/height_sensor/pressure', self.pressures.append, qos_profile_sensor_data)
        self.observer.create_subscription(
            String, '/height_sensor/raw', self.raw.append, qos_profile_sensor_data)
        self.wire = bytearray()
        self.wire_events = []

    def tearDown(self):
        if self.driver is not None:
            self.executor.remove_node(self.driver)
            self.driver.destroy_node()
        self.executor.remove_node(self.observer)
        self.observer.destroy_node()
        self.executor.shutdown()
        if self.master is not None:
            os.close(self.master)

    def _height(self, message):
        self.heights.append(message)
        self.arrivals.append(time.monotonic())

    def start_driver(self, **settings):
        settings = {'port': self.path, 'publish_raw': True, **settings}
        self.driver = HeightSensorNode(parameter_overrides=[
            Parameter(name, value=value) for name, value in settings.items()])
        self.executor.add_node(self.driver)

    def pump(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.005)
            if self.master is not None:
                try:
                    data = os.read(self.master, 4096)
                except (BlockingIOError, OSError):
                    data = b''
                if data:
                    self.wire.extend(data)
                    self.wire_events.append((time.monotonic(), data))

    def test_command_sequence_10hz_topics_and_zero_service(self):
        self.start_driver(height_offset_m=0.5)
        self.pump(0.6)
        self.assertEqual(bytes(self.wire), ENTER_CONFIG + RATE_10_HZ)
        self.assertGreater(self.wire_events[1][0] - self.wire_events[0][0], 0.05)
        self.assertLess(self.wire_events[1][0] - self.wire_events[0][0], 2.0)
        # 20 distinct records at 10 Hz, including a deliberately fragmented number.
        os.write(self.master, b'Pressure = 101153 Height = -14.')
        self.pump(0.025)
        self.assertEqual(len(self.heights), 0)
        os.write(self.master, b'32\r\n')
        self.pump(0.15)
        self.assertEqual(len(self.heights), 1)
        start = time.monotonic()
        for i in range(1, 20):
            self.pump(max(0, start + (i - 1) * 0.1 - time.monotonic()))
            os.write(self.master, f'Pressure = {101153 + i} Height = {i}.25\r\n'.encode())
            self.pump(0.03)
        self.pump(0.1)
        self.assertEqual(len(self.heights), 20)
        self.assertEqual(len(self.pressures), 20)
        self.assertEqual(len(self.raw), 20)
        self.assertEqual(len(self.stamped_heights), 20)
        for height, stamped, pressure in zip(self.heights, self.stamped_heights, self.pressures):
            self.assertEqual(stamped.point.z, height.data)
            self.assertEqual(stamped.header, pressure.header)
        self.assertAlmostEqual(self.heights[0].data, -13.82)
        self.assertEqual(self.pressures[0].fluid_pressure, 101153.0)
        self.assertEqual(self.pressures[0].header.frame_id, 'height_sensor_link')
        self.assertGreater(self.pressures[0].header.stamp.sec, 0)
        hz = (len(self.arrivals) - 1) / (self.arrivals[-1] - self.arrivals[0])
        self.assertGreater(hz, 9.0)
        self.assertLess(hz, 11.0)
        self.pump(0.2)
        self.assertEqual(len(self.heights), 20)  # No stale-data republishing.
        self.assertEqual(len(self.stamped_heights), 20)

        client = self.observer.create_client(Trigger, '/height_sensor/zero_height')
        self.assertTrue(client.wait_for_service(timeout_sec=1.0))
        future = client.call_async(Trigger.Request())
        self.pump(0.6)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success)
        self.assertEqual(bytes(self.wire), ENTER_CONFIG + RATE_10_HZ + ENTER_CONFIG + ZERO_HEIGHT)
        print(f'\nPTY integration: {len(self.heights)} fresh samples, measured {hz:.2f} Hz')

    def test_fast_input_publishes_latest_at_10hz(self):
        self.start_driver(configure_on_connect=False)
        self.pump(0.4)
        start = time.monotonic()
        for i in range(40):
            self.pump(max(0, start + i * 0.05 - time.monotonic()))
            os.write(self.master, f'Pressure=101153 Height={i}\n'.encode())
            self.pump(0.015)
        self.pump(0.15)
        self.assertGreaterEqual(len(self.heights), 19)
        self.assertLessEqual(len(self.heights), 21)
        self.assertEqual(self.heights[-1].data, 39.0)
        self.assertEqual(len({m.data for m in self.heights}), len(self.heights))
        hz = (len(self.arrivals) - 1) / (self.arrivals[-1] - self.arrivals[0])
        self.assertGreater(hz, 9.5)
        self.assertLess(hz, 10.5)

    def test_hpa_conversion_and_invalid_pressure_drop(self):
        self.start_driver(configure_on_connect=False, pressure_unit='hPa')
        self.pump(0.4)
        self.assertEqual(bytes(self.wire), b'')
        os.write(self.master, b'Pressure=1011.53 Height=0\nPressure=1 Height=12\n')
        self.pump(0.2)
        self.assertEqual(len(self.pressures), 1)
        self.assertAlmostEqual(self.pressures[0].fluid_pressure, 101153.0)
        self.assertEqual(len(self.heights), 1)

    def test_baud_change_and_startup_zero_commands(self):
        self.start_driver(baudrate=9600, target_baudrate=115200, zero_on_start=True)
        self.pump(1.3)
        self.assertEqual(bytes(self.wire),
                         ENTER_CONFIG + RATE_10_HZ + ENTER_CONFIG + ZERO_HEIGHT +
                         ENTER_CONFIG + BAUD_COMMANDS[115200])
        self.assertEqual(self.driver.baudrate, 115200)
        self.assertFalse(self.driver.startup_zero_pending)

    def test_disconnect_reconnect_and_no_repeat_startup_zero(self):
        with tempfile.TemporaryDirectory(prefix='height_sensor_pty_') as directory:
            link = os.path.join(directory, 'sensor')
            os.symlink(self.path, link)
            self.start_driver(port=link, zero_on_start=True, reconnect_interval_sec=0.05)
            self.pump(0.8)
            self.assertIn(ZERO_HEIGHT, self.wire)
            os.close(self.master)
            self.master = None
            self.pump(0.1)
            self.assertIsNone(self.driver.serial)
            client = self.observer.create_client(Trigger, '/height_sensor/zero_height')
            self.assertTrue(client.wait_for_service(timeout_sec=1.0))
            future = client.call_async(Trigger.Request())
            self.pump(0.1)
            self.assertFalse(future.result().success)
            self.master, slave = pty.openpty()
            os.set_blocking(self.master, False)
            os.unlink(link)
            os.symlink(os.ttyname(slave), link)
            os.close(slave)
            self.wire.clear()
            self.pump(0.7)
            self.assertIsNotNone(self.driver.serial)
            self.assertEqual(bytes(self.wire), ENTER_CONFIG + RATE_10_HZ)
            os.write(self.master, b'Pressure=101153 Height=7\n')
            self.pump(0.1)
            self.assertEqual(self.heights[-1].data, 7.0)


if __name__ == '__main__':
    unittest.main()
