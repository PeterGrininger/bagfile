"""
Records the AMCL particle filter so its development can be plotted offline.

Subscribes
  /particle_cloud  (nav2_msgs/ParticleCloud, published after every filter update)
  /amcl_pose       (geometry_msgs/PoseWithCovarianceStamped)

Writes (prefix = parameter output_prefix)
  <prefix>_summary.csv    one line per particle cloud: number of particles,
                          weighted mean and standard deviation of x, y, yaw
  <prefix>_particles.csv  all particles of every cloud (stamp, x, y, yaw, weight)
  <prefix>_amcl_pose.csv  pose estimate and its covariance (x, y, yaw)
"""

import math
import os

from exercise_3.node_runner import run
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.msg import ParticleCloud
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_of(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def cloud_statistics(x, y, yaw, w):
    """Weighted mean / std of a particle set; yaw as circular mean / std."""
    w = np.asarray(w, dtype=float)
    w = w / w.sum() if w.sum() > 0 else np.full(len(w), 1.0 / len(w))
    mx, my = float(np.dot(w, x)), float(np.dot(w, y))
    sx = math.sqrt(max(float(np.dot(w, (x - mx) ** 2)), 0.0))
    sy = math.sqrt(max(float(np.dot(w, (y - my) ** 2)), 0.0))
    c, s = float(np.dot(w, np.cos(yaw))), float(np.dot(w, np.sin(yaw)))
    myaw = math.atan2(s, c)
    r = min(math.hypot(c, s), 1.0)
    syaw = math.sqrt(-2.0 * math.log(r)) if r > 1e-12 else math.pi
    return mx, my, myaw, sx, sy, syaw


class ParticleLogger(Node):

    def __init__(self):
        super().__init__('particle_logger')
        self.declare_parameter('output_prefix', 'Results/amcl')
        self.prefix = os.path.abspath(os.path.expanduser(
            self.get_parameter('output_prefix').value))
        os.makedirs(os.path.dirname(self.prefix), exist_ok=True)
        self.f_sum = open(self.prefix + '_summary.csv', 'w')
        self.f_sum.write('stamp,n,mean_x,mean_y,mean_yaw,std_x,std_y,std_yaw\n')
        self.f_par = open(self.prefix + '_particles.csv', 'w')
        self.f_par.write('stamp,x,y,yaw,weight\n')
        self.f_pose = open(self.prefix + '_amcl_pose.csv', 'w')
        self.f_pose.write('stamp,x,y,yaw,cov_xx,cov_yy,cov_aa\n')
        self.n_clouds = 0
        self.n_poses = 0

        self.create_subscription(ParticleCloud, '/particle_cloud', self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.get_logger().info(f'Logging particle clouds to {self.prefix}_*.csv')

    def on_cloud(self, msg):
        if not msg.particles:
            return
        s = stamp_of(msg)
        x = np.array([p.pose.position.x for p in msg.particles])
        y = np.array([p.pose.position.y for p in msg.particles])
        yaw = np.array([yaw_from_quaternion(p.pose.orientation) for p in msg.particles])
        w = np.array([p.weight for p in msg.particles])
        st = cloud_statistics(x, y, yaw, w)
        self.f_sum.write(f'{s:.6f},{len(x)},' + ','.join(f'{v:.5f}' for v in st) + '\n')
        self.f_par.writelines(f'{s:.6f},{a:.4f},{b:.4f},{c:.4f},{d:.4e}\n'
                              for a, b, c, d in zip(x, y, yaw, w))
        self.n_clouds += 1

    def on_pose(self, msg):
        p = msg.pose.pose
        c = msg.pose.covariance
        self.f_pose.write(f'{stamp_of(msg):.6f},{p.position.x:.5f},{p.position.y:.5f},'
                          f'{yaw_from_quaternion(p.orientation):.5f},'
                          f'{c[0]:.6f},{c[7]:.6f},{c[35]:.6f}\n')
        self.n_poses += 1

    def close(self):
        for f in (self.f_sum, self.f_par, self.f_pose):
            f.close()
        print(f'{self.n_clouds} particle clouds, {self.n_poses} amcl poses '
              f'-> {self.prefix}_{{summary,particles,amcl_pose}}.csv', flush=True)


def main(args=None):
    run(ParticleLogger, cleanup=lambda n: n.close(), args=args)


if __name__ == '__main__':
    main()
