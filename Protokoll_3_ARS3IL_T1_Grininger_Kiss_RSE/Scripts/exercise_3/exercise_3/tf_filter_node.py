"""
Republishes recorded TF but drops selected transforms (taken over from exercise 1).

Not needed for the bag of 17.12. (valid /odom, no map->odom inside). It is
needed when a bag is replayed that already contains a map->odom transform,
e.g. because Cartographer or AMCL was running while recording: two sources
for the same transform make the result useless. The launch files then play
the bag with /tf remapped to /tf_bag (launch argument tf_filter:=true) and
this node forwards everything except the dropped child frames to /tf.

  drop_child_frames  default ['odom'] -> removes map->odom
                     (exercise 1: ['odom', 'base_footprint'], broken odometry)
"""

from exercise_3.node_runner import run
from rclpy.node import Node
from rclpy.qos import QoSProfile
from tf2_msgs.msg import TFMessage


class TfFilter(Node):

    def __init__(self):
        super().__init__('tf_filter')
        self.declare_parameter('input_topic', '/tf_bag')
        self.declare_parameter('drop_child_frames', ['odom'])
        self.drop = set(self.get_parameter('drop_child_frames').value)
        qos = QoSProfile(depth=100)
        self.pub = self.create_publisher(TFMessage, '/tf', qos)
        self.create_subscription(
            TFMessage, self.get_parameter('input_topic').value, self.on_tf, qos)
        self.get_logger().info(f'Forwarding TF, dropping child frames {sorted(self.drop)}')

    def on_tf(self, msg):
        keep = [t for t in msg.transforms if t.child_frame_id not in self.drop]
        if keep:
            self.pub.publish(TFMessage(transforms=keep))


def main(args=None):
    run(TfFilter, args=args)


if __name__ == '__main__':
    main()
