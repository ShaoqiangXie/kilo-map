"""ROS 2 node. Publish the latest fresh serial measurement at a fixed rate."""

from collections import deque
import math
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger

from .protocol import AsciiParser, BAUD_COMMANDS, ENTER_CONFIG, RATE_10_HZ, ZERO_HEIGHT
from .serial_port import SerialPort, baud_constant


DEFAULTS = {
    'port': '/dev/ttyUSB0',
    'baudrate': 115200,
    'target_baudrate': 0,
    'configure_on_connect': True,
    'output_rate_hz': 10,
    'publish_rate_hz': 10.0,
    'command_delay_sec': 0.1,
    'zero_on_start': False,
    'frame_id': 'height_sensor_link',
    'height_topic': '/height_sensor/height',
    'height_stamped_topic': '/height_sensor/height_stamped',
    'pressure_topic': '/height_sensor/pressure',
    'publish_raw': False,
    'raw_topic': '/height_sensor/raw',
    'pressure_unit': 'Pa',
    'pressure_variance': 0.0,
    'height_offset_m': 0.0,
    'min_pressure_pa': 30000.0,
    'max_pressure_pa': 110000.0,
    'poll_interval_sec': 0.01,
    'reconnect_interval_sec': 2.0,
    'data_timeout_sec': 2.0,
}


class HeightSensorNode(Node):
    def __init__(self, **kwargs):
        super().__init__('height_sensor', **kwargs)
        for name, default in DEFAULTS.items():
            self.declare_parameter(name, default, ParameterDescriptor(
                read_only=True, description='Startup setting; edit YAML and restart to change.',
            ))
        self.settings = {key: self.get_parameter(key).value for key in DEFAULTS}
        self._validate()
        self.height_pub = self.create_publisher(
            Float64, self.settings['height_topic'], qos_profile_sensor_data)
        self.height_stamped_pub = self.create_publisher(
            PointStamped, self.settings['height_stamped_topic'], qos_profile_sensor_data)
        self.pressure_pub = self.create_publisher(
            FluidPressure, self.settings['pressure_topic'], qos_profile_sensor_data)
        self.raw_pub = self.create_publisher(
            String, self.settings['raw_topic'], qos_profile_sensor_data
        ) if self.settings['publish_raw'] else None
        self.zero_service = self.create_service(Trigger, '~/zero_height', self._zero_height)
        self.serial = None
        self.parser = AsciiParser()
        self.commands = deque()
        self.command_stage = 0
        self.command_due = 0.0
        self.baudrate = self.settings['baudrate']
        self.startup_zero_pending = self.settings['zero_on_start']
        self.next_connect = 0.0
        self.last_sample = time.monotonic()
        self.last_warning = {}
        self.pending_sample = None
        self.timer = self.create_timer(self.settings['poll_interval_sec'], self._tick)
        self.publish_timer = self.create_timer(
            1.0 / self.settings['publish_rate_hz'], self._publish_pending)
        self.get_logger().info(
            f"Serial {self.settings['port']} @ {self.baudrate} 8N1; "
            f"height: {self.settings['height_topic']} (m), "
            f"pressure: {self.settings['pressure_topic']} (Pa)")

    def _validate(self):
        cfg = self.settings
        if not cfg['port']:
            raise ValueError('port must not be empty')
        baud_constant(cfg['baudrate'])
        if cfg['target_baudrate'] not in (0, 9600, 115200):
            raise ValueError('target_baudrate must be 0, 9600, or 115200')
        if cfg['output_rate_hz'] != 10:
            raise ValueError('The supplied protocol supports only output_rate_hz: 10')
        if not math.isfinite(cfg['publish_rate_hz']) or cfg['publish_rate_hz'] <= 0:
            raise ValueError('publish_rate_hz must be positive and finite')
        if not 0.0 < cfg['command_delay_sec'] < 2.0:
            raise ValueError('command_delay_sec must be greater than 0 and less than 2')
        if cfg['poll_interval_sec'] > 0.1:
            raise ValueError('poll_interval_sec must be <= 0.1 to handle 10 Hz input')
        if cfg['pressure_unit'] not in ('Pa', 'hPa'):
            raise ValueError('pressure_unit must be Pa or hPa')
        for name in ('poll_interval_sec', 'reconnect_interval_sec', 'data_timeout_sec'):
            if not math.isfinite(cfg[name]) or cfg[name] <= 0:
                raise ValueError(f'{name} must be positive and finite')
        for name in ('pressure_variance', 'height_offset_m', 'min_pressure_pa', 'max_pressure_pa'):
            if not math.isfinite(cfg[name]):
                raise ValueError(f'{name} must be finite')
        if cfg['pressure_variance'] < 0:
            raise ValueError('pressure_variance must be nonnegative')
        if not 0 < cfg['min_pressure_pa'] < cfg['max_pressure_pa']:
            raise ValueError('pressure limits must satisfy 0 < min_pressure_pa < max_pressure_pa')
        if not cfg['configure_on_connect'] and (cfg['target_baudrate'] or cfg['zero_on_start']):
            raise ValueError('target_baudrate and zero_on_start require configure_on_connect: true')

    def _connect(self, now):
        self.serial = SerialPort(self.settings['port'], self.baudrate)
        self.parser = AsciiParser()
        self.commands.clear()
        self.command_stage = 0
        self.command_due = now
        self.last_sample = now
        if self.settings['configure_on_connect']:
            self.commands.append(('10 Hz', RATE_10_HZ, None))
            if self.startup_zero_pending:
                self.commands.append(('startup height zero', ZERO_HEIGHT, 'zero'))
            target = self.settings['target_baudrate']
            if target and target != self.baudrate:
                # Baud change is last: send at current speed, then switch the host.
                self.commands.append((f'baudrate {target}', BAUD_COMMANDS[target], target))
        self.get_logger().info(f'Connected to sensor at {self.baudrate} baud')

    def _advance_command(self, now):
        if not self.commands or now < self.command_due:
            return
        name, payload, action = self.commands[0]
        if self.command_stage == 0:
            self.serial.write(ENTER_CONFIG)
            self.command_stage = 1
        elif self.command_stage == 1:
            entered_at = self.command_due - self.settings['command_delay_sec']
            if now - entered_at >= 2.0:
                # A scheduling pause may have exceeded the configuration window.
                self.serial.write(ENTER_CONFIG)
                self.command_due = now + self.settings['command_delay_sec']
                self._warn('config_window', 'Configuration window expired; re-entering.', now)
                return
            self.serial.write(payload)
            self.command_stage = 2
            self.get_logger().info(f'Sent {name} command (protocol has no documented ACK)')
        else:
            if isinstance(action, int):
                self.serial.set_baudrate(action)
                self.baudrate = action
                self.parser = AsciiParser()
            elif action == 'zero':
                self.startup_zero_pending = False
            self.commands.popleft()
            self.command_stage = 0
        self.command_due = now + self.settings['command_delay_sec']

    def _zero_height(self, request, response):
        if self.serial is None:
            response.success = False
            response.message = 'Sensor is disconnected; no command sent.'
        elif len(self.commands) >= 16:
            response.success = False
            response.message = 'Command queue is full; retry later.'
        else:
            self.commands.append(('height zero', ZERO_HEIGHT, None))
            response.success = True
            response.message = 'Height-zero command queued; the protocol provides no ACK.'
        return response

    def _warn(self, key, message, now):
        if now - self.last_warning.get(key, -math.inf) >= 5.0:
            self.get_logger().warning(message)
            self.last_warning[key] = now

    def _tick(self):
        now = time.monotonic()
        try:
            if self.serial is None:
                if now < self.next_connect:
                    return
                self.next_connect = now + self.settings['reconnect_interval_sec']
                self._connect(now)
            self._advance_command(now)
            previous_invalid = self.parser.invalid_records
            samples = self.parser.feed(self.serial.read())
            if self.parser.invalid_records > previous_invalid:
                self._warn('parse', 'Discarded malformed serial data; check baudrate/format.', now)
            for sample in samples:
                pressure = sample.pressure * (100.0 if self.settings['pressure_unit'] == 'hPa' else 1.0)
                if not self.settings['min_pressure_pa'] <= pressure <= self.settings['max_pressure_pa']:
                    self._warn('range', f'Discarded out-of-range pressure: {pressure} Pa', now)
                    continue
                height_value = sample.height + self.settings['height_offset_m']
                if not math.isfinite(height_value):
                    self._warn('height', 'Discarded non-finite height after applying offset.', now)
                    continue
                self.pending_sample = (
                    pressure, height_value, sample.raw, self.get_clock().now().to_msg())
                self.last_sample = now
            if now - self.last_sample >= self.settings['data_timeout_sec']:
                self._warn('timeout', 'No valid sensor measurements; check wiring, port and baudrate.', now)
        except (OSError, ValueError) as exc:
            self._disconnect()
            self.next_connect = now + self.settings['reconnect_interval_sec']
            self._warn('serial', f'Serial error: {exc}; retrying connection.', now)

    def _publish_pending(self):
        if self.pending_sample is None:
            return
        pressure, height, raw, stamp = self.pending_sample
        self.pending_sample = None
        pressure_msg = FluidPressure()
        pressure_msg.header.stamp = stamp
        pressure_msg.header.frame_id = self.settings['frame_id']
        pressure_msg.fluid_pressure = pressure
        pressure_msg.variance = self.settings['pressure_variance']
        self.pressure_pub.publish(pressure_msg)
        self.height_pub.publish(Float64(data=height))
        # A scalar height in point.z; x/y are unused. Preserve serial reception
        # time, including the delay until the independent publish timer fires.
        height_msg = PointStamped()
        height_msg.header = pressure_msg.header
        height_msg.point.z = height
        self.height_stamped_pub.publish(height_msg)
        if self.raw_pub is not None:
            self.raw_pub.publish(String(data=raw))

    def _disconnect(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None
        self.commands.clear()
        self.command_stage = 0
        self.pending_sample = None

    def destroy_node(self):
        self._disconnect()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HeightSensorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
