import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
import serial

from camsense_x1_ros2.protocol import (FrameParser, RevolutionAssembler,
                                       bin_revolution)


class CamsenseX1Node(Node):

    def __init__(self) -> None:
        super().__init__('camsense_x1')
        self.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.baud = int(self.declare_parameter('baud', 115200).value)
        self.frame_id = self.declare_parameter('frame_id', 'laser').value
        topic = self.declare_parameter('topic', 'scan').value
        self.num_bins = int(self.declare_parameter('num_bins', 360).value)
        self.angle_offset = float(self.declare_parameter('angle_offset_deg', 0.0).value)
        self.reverse = bool(self.declare_parameter('reverse_direction', False).value)
        self.range_min = float(self.declare_parameter('range_min', 0.08).value)
        self.range_max = float(self.declare_parameter('range_max', 8.0).value)
        self.timeout_s = float(self.declare_parameter('no_data_timeout', 2.0).value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(LaserScan, topic, qos)
        self.parser = FrameParser()
        self.assembler = RevolutionAssembler()
        self.scans = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        self.create_timer(5.0, self._report)
        self.get_logger().info(
            f'port {self.port} @ {self.baud}, topic {topic}, frame {self.frame_id}, '
            f'{self.num_bins} bins, offset {self.angle_offset} deg, '
            f'reverse {self.reverse}, range {self.range_min}-{self.range_max} m')

    def _open(self):
        while not self._stop.is_set():
            try:
                return serial.Serial(self.port, self.baud, timeout=0.1)
            except serial.SerialException as e:
                self.get_logger().error(f'cannot open {self.port}: {e}; retrying in 2 s',
                                        throttle_duration_sec=10.0)
                time.sleep(2.0)
        return None

    def _read_loop(self) -> None:
        ser = self._open()
        last_frame = time.monotonic()
        rev_stamp = None
        while ser is not None and not self._stop.is_set():
            try:
                data = ser.read(max(1, ser.in_waiting))
            except serial.SerialException as e:
                self.get_logger().error(f'serial read failed: {e}; reopening')
                ser.close()
                ser = self._open()
                continue
            now_ros = self.get_clock().now()
            for frame in self.parser.feed(data):
                last_frame = time.monotonic()
                if rev_stamp is None:
                    rev_stamp = now_ros
                rev = self.assembler.add(frame)
                if rev is not None:
                    self._publish(rev, rev_stamp)
                    rev_stamp = now_ros
            if time.monotonic() - last_frame > self.timeout_s:
                self.get_logger().warn(
                    f'no valid frames for {self.timeout_s:.0f} s on {self.port} '
                    '(is the lidar powered and spinning, and is this the right port?)',
                    throttle_duration_sec=5.0)
        if ser is not None:
            ser.close()

    def _publish(self, rev, stamp) -> None:
        ranges, intens = bin_revolution(rev, self.num_bins, self.angle_offset,
                                        self.reverse, self.range_min, self.range_max)
        hz = rev.speed_hz
        msg = LaserScan()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame_id
        inc = 2.0 * math.pi / self.num_bins
        msg.angle_min = -math.pi
        msg.angle_increment = inc
        msg.angle_max = -math.pi + (self.num_bins - 1) * inc
        msg.scan_time = 1.0 / hz if hz > 0 else 0.0
        msg.time_increment = msg.scan_time / self.num_bins
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges
        msg.intensities = intens
        self.pub.publish(msg)
        self.scans += 1
        self._last_hz = hz
        self._last_points = len(rev.angles_deg)

    def _report(self) -> None:
        s = self.parser.stats
        hz = getattr(self, '_last_hz', 0.0)
        pts = getattr(self, '_last_points', 0)
        self.get_logger().info(
            f'scans {self.scans}, {hz:.2f} rev/s, {pts} points in last turn; '
            f'frames {s.frames}, rejected {s.rejected}, skipped bytes {s.skipped_bytes}')

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CamsenseX1Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
