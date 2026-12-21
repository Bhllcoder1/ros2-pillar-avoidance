"""Mega swarm: N robots (boids + engel kacinma) sutunlarin arasindan siyrilip hedefe gider."""
import json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseArray, Pose, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, ColorRGBA

ARENA_X, ARENA_Y = 60.0, 16.0   # x:[0,60], y:[-16,16]
ROBOT_R = 0.25
VMAX = 2.0


def make_pillars(seed=7):
    rng = np.random.default_rng(seed)
    pil = []
    for i, x in enumerate([14, 24, 34, 44]):
        ys = np.arange(-12 + (3.5 if i % 2 else 0), 13, 7.0)
        for y in ys:
            pil.append((x + rng.uniform(-1, 1), y + rng.uniform(-0.8, 0.8), rng.uniform(1.2, 1.9)))
    return np.array(pil)  # (cx, cy, r)


class Swarm(Node):
    def __init__(self):
        super().__init__('swarm_node')
        self.declare_parameter('n', 300)
        self.declare_parameter('rate', 30.0)
        self.n = int(self.get_parameter('n').value)
        self.dt = 1.0 / float(self.get_parameter('rate').value)
        self.rng = np.random.default_rng(1)
        self.pil = make_pillars()
        self.goal = np.array([ARENA_X - 3.0, 0.0])
        self.p = np.column_stack([self.rng.uniform(0.5, 8, self.n), self.rng.uniform(-ARENA_Y + 1, ARENA_Y - 1, self.n)])
        self.v = np.column_stack([np.full(self.n, 0.5), np.zeros(self.n)])
        self.arrived = 0
        self.collisions = 0
        self.min_clear = 99.0
        self.t = 0.0
        self.pub_pose = self.create_publisher(PoseArray, '/swarm/poses', 10)
        self.pub_mark = self.create_publisher(MarkerArray, '/swarm/markers', 10)
        self.pub_stat = self.create_publisher(String, '/swarm/stats', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_pil = self.create_publisher(MarkerArray, '/swarm/pillars', latched)
        self.publish_pillars()
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'Mega swarm basladi: {self.n} robot, {len(self.pil)} sutun')

    def publish_pillars(self):
        ma = MarkerArray()
        for i, (cx, cy, r) in enumerate(self.pil):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'pillars', i, Marker.CYLINDER, Marker.ADD
            m.pose.position = Point(x=float(cx), y=float(cy), z=1.0)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = float(2 * r)
            m.scale.z = 2.0
            m.color = ColorRGBA(r=0.85, g=0.3, b=0.2, a=1.0)
            ma.markers.append(m)
        self.pub_pil.publish(ma)

    def step(self):
        p, v, n, dt = self.p, self.v, self.n, self.dt
        # hedef
        to_goal = self.goal - p
        dist_g = np.linalg.norm(to_goal, axis=1, keepdims=True) + 1e-9
        a = (to_goal / dist_g * VMAX - v) * 1.5
        # ayrilma + hizalanma + yakinlik (boids)
        d = p[:, None, :] - p[None, :, :]
        dd = np.linalg.norm(d, axis=2) + np.eye(n) * 1e9
        close = dd < 1.0
        a += (d / dd[..., None] * np.clip(1.0 - dd, 0, None)[..., None] * 1.0).sum(1) * 6.0
        nb = (dd < 4.0)
        cnt = nb.sum(1, keepdims=True)
        has = cnt[:, 0] > 0
        avg_v = (nb @ v) / np.maximum(cnt, 1)
        a[has] += (avg_v - v)[has] * 0.6
        # sutun kacinma: radyal itme + teget siyrilma
        for cx, cy, r in self.pil:
            rel = p - np.array([cx, cy])
            dist = np.linalg.norm(rel, axis=1) + 1e-9
            clear = dist - r - ROBOT_R
            self.min_clear = min(self.min_clear, float(clear.min()))
            self.collisions += int((clear < 0).sum())
            zone = 3.5
            w = np.clip(1.0 - clear / zone, 0, 1)
            w = w * (clear < zone) * (rel[:, 0] < 4.0) * 1.0 + w * (rel[:, 0] >= 4.0) * 0.4
            rad = rel / dist[:, None]
            tang = np.column_stack([-rad[:, 1], rad[:, 0]])
            side = np.sign((v[:, 0] * rad[:, 1] - v[:, 1] * rad[:, 0]))  # hangi tarafa siyrilsin
            side[side == 0] = np.where(rel[side == 0, 1] >= 0, -1.0, 1.0)
            ahead = (-(rel * v).sum(1) > 0)  # sutuna dogru gidiyor
            a += (rad * 10.0 * w[:, None]) + (tang * (-side)[:, None] * 12.0 * (w * ahead)[:, None])
        # duvarlar
        a[:, 1] += np.clip(-ARENA_Y + 1.5 - p[:, 1], 0, None) * 4 - np.clip(p[:, 1] - (ARENA_Y - 1.5), 0, None) * 4
        v += a * dt
        sp = np.linalg.norm(v, axis=1, keepdims=True)
        v *= np.minimum(1.0, VMAX / (sp + 1e-9))
        p += v * dt
        # sert kisit: sutunun icine girme
        for cx, cy, r in self.pil:
            rel = p - np.array([cx, cy])
            dist = np.linalg.norm(rel, axis=1) + 1e-9
            inside = dist < r + ROBOT_R
            p[inside] = np.array([cx, cy]) + rel[inside] / dist[inside, None] * (r + ROBOT_R)
        p[:, 1] = np.clip(p[:, 1], -ARENA_Y, ARENA_Y)
        # varanlar: sola yeniden dogur (surekli akis)
        done = p[:, 0] > ARENA_X - 4.0
        k = int(done.sum())
        if k:
            self.arrived += k
            p[done] = np.column_stack([self.rng.uniform(0.5, 3, k), self.rng.uniform(-ARENA_Y + 1, ARENA_Y - 1, k)])
            v[done] = np.column_stack([np.full(k, 0.5), np.zeros(k)])
        self.t += dt
        self.publish()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        pa = PoseArray()
        pa.header.frame_id, pa.header.stamp = 'map', stamp
        for (x, y), (vx, vy) in zip(self.p, self.v):
            ps = Pose()
            ps.position.x, ps.position.y = float(x), float(y)
            yaw = float(np.arctan2(vy, vx))
            ps.orientation.z, ps.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
            pa.poses.append(ps)
        self.pub_pose.publish(pa)
        m = Marker()
        m.header.frame_id, m.header.stamp = 'map', stamp
        m.ns, m.id, m.type, m.action = 'robots', 0, Marker.SPHERE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 2 * ROBOT_R
        for (x, y), (vx, vy) in zip(self.p, self.v):
            m.points.append(Point(x=float(x), y=float(y), z=0.25))
            s = min(1.0, float(np.hypot(vx, vy)) / VMAX)
            m.colors.append(ColorRGBA(r=0.1, g=0.5 + 0.5 * s, b=1.0 - 0.6 * s, a=1.0))
        ma = MarkerArray()
        ma.markers.append(m)
        self.pub_mark.publish(ma)
        if int(self.t / self.dt) % int(1 / self.dt) == 0:
            s = String()
            s.data = json.dumps({'t': round(self.t, 1), 'n': self.n, 'arrived': self.arrived,
                                 'pillar_hits': self.collisions, 'min_clearance': round(self.min_clear, 3)})
            self.pub_stat.publish(s)


def main():
    rclpy.init()
    rclpy.spin(Swarm())


if __name__ == '__main__':
    main()
