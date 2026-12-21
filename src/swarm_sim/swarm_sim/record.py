"""/swarm/poses + /swarm/pillars dinler, headless mp4 + png uretir (RViz gerektirmez)."""
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseArray
from visualization_msgs.msg import MarkerArray
from std_msgs.msg import String


class Rec(Node):
    def __init__(self, out, secs):
        super().__init__('recorder')
        self.pil, self.poses, self.stats = [], None, ''
        self.frames, self.max_frames = [], int(secs * 30)
        self.create_subscription(MarkerArray, '/swarm/pillars', self.on_pil, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseArray, '/swarm/poses', self.on_pose, 10)
        self.create_subscription(String, '/swarm/stats', lambda m: setattr(self, 'stats', m.data), 10)
        self.out = out

    def on_pil(self, m):
        self.pil = [(k.pose.position.x, k.pose.position.y, k.scale.x / 2) for k in m.markers]

    def on_pose(self, m):
        self.frames.append(np.array([[p.position.x, p.position.y] for p in m.poses]))


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'swarm.mp4'
    secs = float(sys.argv[2]) if len(sys.argv) > 2 else 40
    rclpy.init()
    n = Rec(out, secs)
    while rclpy.ok() and len(n.frames) < n.max_frames:
        rclpy.spin_once(n, timeout_sec=0.5)
    fig, ax = plt.subplots(figsize=(12, 6.4), dpi=90)
    w = FFMpegWriter(fps=30)
    with w.saving(fig, out, 90):
        for i, f in enumerate(n.frames):
            ax.clear()
            ax.set_xlim(0, 60); ax.set_ylim(-16, 16); ax.set_aspect('equal'); ax.set_facecolor('#0b0f1a')
            for cx, cy, r in n.pil:
                ax.add_patch(plt.Circle((cx, cy), r, color='#d9532f'))
            ax.scatter(f[:, 0], f[:, 1], s=7, c='#35c8ff')
            ax.set_title(f'ROS2 Jazzy mega swarm  N={len(f)}  t={i/30:.1f}s', color='w')
            fig.patch.set_facecolor('#0b0f1a'); ax.tick_params(colors='gray')
            w.grab_frame()
            if i == len(n.frames) - 1:
                fig.savefig(out.replace('.mp4', '.png'))
    print('STATS', n.stats)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
