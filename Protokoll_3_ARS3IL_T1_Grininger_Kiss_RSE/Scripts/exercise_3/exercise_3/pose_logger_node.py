"""
Logs the robot pose in the map frame (and in the odom frame) to a csv file.

Works for every localization source that publishes map->odom via TF
(Cartographer, AMCL). For every /odom message the transforms
map->base_frame and odom->base_frame are looked up at the time stamp of
that message, so both columns belong to the same instant.

Cartographer additionally publishes its pose graph nodes on
/trajectory_node_list (visualization_msgs/MarkerArray). These are the
OPTIMIZED poses (after loop closure); the latest list is written to
<output_file without .csv>_nodes.csv when the node is shut down.

Parameters
  output_file      csv path (columns: stamp, frame, x, y, yaw)
  map_frame        default 'map'
  odom_frame       default 'odom'
  base_frame       default 'base_footprint'
  every_n          log every n-th /odom message (default 1 -> 20 Hz)
"""

import math
import os

from exercise_3.node_runner import run
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseLogger(Node):

    def __init__(self):
        super().__init__('pose_logger')
        self.declare_parameter('output_file', 'Results/poses.csv')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('every_n', 1)

        self.out = os.path.abspath(os.path.expanduser(self.get_parameter('output_file').value))
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.every_n = max(1, self.get_parameter('every_n').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.rows = []           # (stamp, frame, x, y, yaw)
        self.pending = []        # odom stamps whose map pose is not available yet
        self.nodes = None        # latest optimized cartographer trajectory
        self.count = 0
        self.missing = 0

        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(MarkerArray, '/trajectory_node_list', self.on_nodes, 1)
        self.create_timer(0.1, self.retry_pending)
        self.get_logger().info(f'Logging {self.map_frame}->{self.base_frame} to {self.out}')

    def on_odom(self, msg):
        self.count += 1
        if self.count % self.every_n:
            return
        self.pending.append(rclpy.time.Time.from_msg(msg.header.stamp))
        self.retry_pending()

    def _lookup(self, target, stamp):
        t = self.tf_buffer.lookup_transform(target, self.base_frame, stamp)
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation)

    def retry_pending(self):
        """Map->odom may arrive later than odom->base (e.g. AMCL); retry for up to 2 s."""
        keep = []
        newest = self.pending[-1] if self.pending else None
        for stamp in self.pending:
            try:
                m = self._lookup(self.map_frame, stamp)
                o = self._lookup(self.odom_frame, stamp)
            except TransformException:
                if (newest - stamp).nanoseconds < 2e9:
                    keep.append(stamp)
                else:
                    self.missing += 1
                continue
            s = stamp.nanoseconds * 1e-9
            self.rows.append((s, self.map_frame, *m))
            self.rows.append((s, self.odom_frame, *o))
        self.pending = keep

    def on_nodes(self, msg):
        pts = []
        for mk in msg.markers:
            if mk.ns.startswith('Trajectory') and mk.type in (Marker.LINE_STRIP, Marker.POINTS,
                                                             Marker.SPHERE_LIST):
                pts.extend((p.x, p.y) for p in mk.points)
        if pts:
            self.nodes = pts

    def write(self):
        self.retry_pending()
        os.makedirs(os.path.dirname(self.out), exist_ok=True)
        with open(self.out, 'w') as f:
            f.write('stamp,frame,x,y,yaw\n')
            for s, frame, x, y, yaw in sorted(self.rows):
                f.write(f'{s:.6f},{frame},{x:.5f},{y:.5f},{yaw:.5f}\n')
        msg = f'{len(self.rows) // 2} poses -> {self.out}'
        if self.missing:
            msg += f' ({self.missing} stamps without {self.map_frame} transform skipped)'
        if self.nodes:
            nodes_path = os.path.splitext(self.out)[0] + '_nodes.csv'
            with open(nodes_path, 'w') as f:
                f.write('x,y\n')
                for x, y in self.nodes:
                    f.write(f'{x:.5f},{y:.5f}\n')
            msg += f', {len(self.nodes)} optimized trajectory nodes -> {nodes_path}'
        print(msg, flush=True)


def main(args=None):
    run(PoseLogger, cleanup=lambda n: n.write(), args=args)


if __name__ == '__main__':
    main()
