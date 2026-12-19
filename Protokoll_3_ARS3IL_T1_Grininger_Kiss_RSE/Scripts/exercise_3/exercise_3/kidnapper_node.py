"""
Kidnapped robot and global localization during bag replay.

A recorded bag cannot be changed, so three ways are offered (parameter mode):

  carry        the robot is "carried away": from `at` on, the transform
               odom->base_footprint is frozen for `duration` seconds while the
               robot in the bag keeps driving, afterwards it continues with the
               frozen offset. For AMCL the robot did not move, but the scans come
               from a place up to ~1 m away and turned -> classic kidnapping
               (robot moved without the odometry noticing it). The filter itself
               is not touched. Needs the bag TF on /tf_bag (launch file does this),
               the node republishes it on /tf.
  initialpose  at `at` publish /initialpose with a wrong pose (x, y, yaw), like the
               RViz tool "2D Pose Estimate". NOTE: AMCL calls pf_init() for an
               initial pose, which also resets w_slow and w_fast to 0. The bad fit
               right after the reset becomes the new "normal" level, so the
               recovery (random particles, recovery_alpha_*) does not start.
  global       at `at` call /reinitialize_global_localization
               (particles uniformly distributed over the free space of the map)

`at` is measured in seconds from the first /clock message (= start of the bag).
"""

import math

from exercise_3.node_runner import run
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """2D pose composition a (+) b, poses as (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class Kidnapper(Node):

    def __init__(self):
        super().__init__('kidnapper')
        self.declare_parameter('mode', 'carry')     # 'carry' | 'initialpose' | 'global'
        self.declare_parameter('at', 25.0)          # [s] after the start of the bag
        self.declare_parameter('duration', 10.0)    # [s] carry: odometry frozen this long
        self.declare_parameter('x', 0.0)            # initialpose: wrong pose
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('std_xy', 0.05)      # [m]   spread of the wrong belief
        self.declare_parameter('std_yaw', 0.05)     # [rad]
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')

        self.mode = self.get_parameter('mode').value
        self.at = self.get_parameter('at').value
        self.duration = self.get_parameter('duration').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.t0 = None
        self.done = False
        self.frozen = None       # odom pose at the start of the carrying
        self.offset = None       # frozen (-) pose at the end of the carrying
        self.create_timer(0.02, self.tick)

        if self.mode == 'carry':
            qos = QoSProfile(depth=100)
            self.tf_pub = self.create_publisher(TFMessage, '/tf', qos)
            self.create_subscription(TFMessage, '/tf_bag', self.on_tf, qos)
        else:
            self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            self.reinit = self.create_client(Empty, '/reinitialize_global_localization')
        self.get_logger().info(f'kidnapper: mode={self.mode}, at {self.at:.1f} s bag time')

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return                      # /clock not running yet
        if self.t0 is None:
            self.t0 = now
            return
        if self.mode == 'carry' or self.done:
            return
        if (now - self.t0).nanoseconds * 1e-9 < self.at:
            return
        self.done = True
        if self.mode == 'global':
            if not self.reinit.service_is_ready():
                self.get_logger().error('/reinitialize_global_localization not available')
                return
            self.reinit.call_async(Empty.Request())
            self.get_logger().warn('global localization: particles spread over the whole map')
        else:
            self.publish_wrong_pose(now)

    # ---- mode carry ------------------------------------------------------------
    def on_tf(self, msg):
        for t in msg.transforms:
            if (t.header.frame_id != self.odom_frame or t.child_frame_id != self.base_frame
                    or self.t0 is None):
                continue
            rel = (Time.from_msg(t.header.stamp) - self.t0).nanoseconds * 1e-9
            tr = t.transform
            pose = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
            if rel < self.at:
                continue
            if rel < self.at + self.duration:          # robot is being carried
                if self.frozen is None:
                    self.frozen = pose
                    self.get_logger().warn(
                        f'KIDNAPPING: odometry frozen for {self.duration:.1f} s')
                new = self.frozen
            else:
                if self.offset is None:
                    self.offset = compose(self.frozen, inverse(pose))
                    moved = math.hypot(pose[0] - self.frozen[0], pose[1] - self.frozen[1])
                    turned = math.degrees(math.atan2(math.sin(pose[2] - self.frozen[2]),
                                                     math.cos(pose[2] - self.frozen[2])))
                    self.get_logger().warn(
                        f'KIDNAPPED: robot was carried {moved:.2f} m and turned {turned:.0f}° '
                        'without odometry')
                new = compose(self.offset, pose)
            tr.translation.x, tr.translation.y = new[0], new[1]
            tr.rotation.x = tr.rotation.y = 0.0
            tr.rotation.z, tr.rotation.w = math.sin(new[2] / 2.0), math.cos(new[2] / 2.0)
        self.tf_pub.publish(msg)

    # ---- mode initialpose --------------------------------------------------------
    def publish_wrong_pose(self, now):
        x, y, yaw = (self.get_parameter(k).value for k in ('x', 'y', 'yaw'))
        sxy, syaw = self.get_parameter('std_xy').value, self.get_parameter('std_yaw').value
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = sxy ** 2
        msg.pose.covariance[35] = syaw ** 2
        self.pub.publish(msg)
        self.get_logger().warn(
            f'WRONG POSE: filter set to x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f}°')


def main(args=None):
    run(Kidnapper, args=args)


if __name__ == '__main__':
    main()
