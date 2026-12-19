"""
Corrects the time convention of the LDS-01 scans for Cartographer (/scan -> /scan_fixed).

The LDS-01 turns CLOCKWISE, the driver (hls_lfcd_lds_driver) therefore writes
ranges[359 - index]: beam 359 is measured first and beam 0 last. The header
stamp is set when the revolution is complete, i.e. at the END of the scan.

Cartographer expects the opposite: header.stamp = time of beam 0 and the time
increasing with the index (point i at stamp + i * time_increment). With
num_subdivisions_per_laser_scan > 1 it then corrects every part of the scan with
the robot pose at the time of measurement (motion compensation / deskewing). With
the raw scans this correction would be applied in the wrong direction.

This node
  - reverses the beam order (angle_min = old angle_max, angle_increment < 0),
    so the beams are in the order in which they were measured,
  - sets header.stamp to the time of the first measured beam:
        stamp_new = stamp_old + first_beam_offset
first_beam_offset = -0.175 s was determined from the bag of 17.12. by projecting
all scans with /odom and choosing the offset that gives the sharpest walls
(Scripts/scan_timing.py). It contains the scan duration (0.2 s) and the
latency between the scanner and the odometry.

Parameters
  input_topic, output_topic   default /scan, /scan_fixed
  first_beam_offset           [s] default -0.175
  reverse                     default true
"""

from exercise_3.node_runner import run
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


class ScanFix(Node):

    def __init__(self):
        super().__init__('scan_fix')
        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_fixed')
        self.declare_parameter('first_beam_offset', -0.175)
        self.declare_parameter('reverse', True)
        self.offset = Duration(seconds=self.get_parameter('first_beam_offset').value)
        self.reverse = self.get_parameter('reverse').value
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.get_parameter('input_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'scan_fix: reverse={self.reverse}, '
                               f'first_beam_offset={self.offset.nanoseconds * 1e-9:+.3f} s')

    def on_scan(self, msg):
        out = LaserScan()
        out.header.frame_id = msg.header.frame_id
        out.header.stamp = (Time.from_msg(msg.header.stamp) + self.offset).to_msg()
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min, out.range_max = msg.range_min, msg.range_max
        if self.reverse:
            n = len(msg.ranges)
            out.angle_min = msg.angle_min + (n - 1) * msg.angle_increment
            out.angle_increment = -msg.angle_increment
            out.angle_max = msg.angle_min
            out.ranges = list(reversed(msg.ranges))
            out.intensities = list(reversed(msg.intensities))
        else:
            out.angle_min, out.angle_max = msg.angle_min, msg.angle_max
            out.angle_increment = msg.angle_increment
            out.ranges, out.intensities = msg.ranges, msg.intensities
        self.pub.publish(out)


def main(args=None):
    run(ScanFix, args=args)


if __name__ == '__main__':
    main()
