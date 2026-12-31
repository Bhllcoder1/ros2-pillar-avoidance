"""Akilli robot: lidar + 'follow-the-gap' planlayici, sikisma kurtarma, /goal ile hedef degisimi."""
import json
import math
import random
import time
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String

ROBOT_R = 0.27      # robot yaricapi + guvenlik
LOOK = 1.7          # bu mesafeden uzak engelleri yoksay
VMAX, WMAX = 1.3, 2.0
BOUNDS = (-1.5, 26.0, -7.0, 7.0)   # xmin, xmax, ymin, ymax: bu alanin disina cikma
TIME_LIMIT = 150.0               # saniye: gorev suresi siniri
MAX_STUCK = 9                    # bu kadar sikismadan sonra pes et
MAX_PATH = 80.0                  # metre: toplam yol siniri
SCAN_TIMEOUT = 2.0               # saniye: tarama bu kadar gelmezse dur


class Avoid(Node):
    def __init__(self):
        super().__init__('avoid_node')
        self.yaw, self.pos = 0.0, (0.0, 0.0)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.sx = float(self.get_parameter('start_x').value)
        self.sy = float(self.get_parameter('start_y').value)
        self.goal = None      # /goal gelene kadar bekle
        self.prev_dir = 0.0
        self.hist = []            # (t, x, y) sikisma tespiti
        self.recover_until = 0.0
        self.recover_cmd = Twist()
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_status = self.create_publisher(String, '/avoid/status', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Point, '/goal', self.on_goal, 10)
        self.state = 'gidiyor'
        self.t0 = None
        self.stuck_n = 0
        self.path = 0.0
        self.last_pos = None
        self.halt = None
        self.commit_dir, self.commit_until = 0, 0.0
        self.last_scan = None
        self.scan_wall = None     # son taramanin gelis ani (duvar saati)
        # STEADY_TIME: /clock dursa bile bekci calismaya devam eder
        self.create_timer(0.2, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def watchdog(self):
        if self.scan_wall is not None and time.monotonic() - self.scan_wall > SCAN_TIMEOUT:
            self.pub.publish(Twist())

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_goal(self, m):
        x = min(max(m.x, BOUNDS[0] + 0.5), BOUNDS[1] - 0.5)
        y = min(max(m.y, BOUNDS[2] + 0.5), BOUNDS[3] - 0.5)
        if (x, y) != (m.x, m.y):
            self.get_logger().warn(f'Hedef sinir disinda, ({x:.1f},{y:.1f}) olarak kirpildi')
        self.goal = (x, y)
        self.t0, self.stuck_n, self.path, self.halt = None, 0, 0.0, None
        self.state = 'gidiyor'
        self.get_logger().info(f'Yeni hedef: {self.goal}')

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pos = (m.pose.pose.position.x + self.sx, m.pose.pose.position.y + self.sy)

    def status(self, extra=''):
        d = math.hypot(self.goal[0] - self.pos[0], self.goal[1] - self.pos[1])
        s = String()
        s.data = json.dumps({'durum': self.state, 'konum': [round(self.pos[0], 2), round(self.pos[1], 2)],
                             'hedef': list(self.goal), 'hedefe_mesafe': round(d, 2), 'not': extra})
        self.pub_status.publish(s)

    def on_scan(self, s):
        t = self.now()
        self.scan_wall = time.monotonic()
        if self.goal is None:
            self.pub.publish(Twist()); return
        self.last_scan = s
        if self.t0 is None:
            self.t0 = t
        if self.last_pos is not None:
            self.path += math.hypot(self.pos[0] - self.last_pos[0], self.pos[1] - self.last_pos[1])
        self.last_pos = self.pos
        if self.halt is None and math.hypot(self.goal[0] - self.pos[0], self.goal[1] - self.pos[1]) >= 0.7:
            if t - self.t0 > TIME_LIMIT:
                self.halt = 'zaman-asimi'
            elif self.path > MAX_PATH:
                self.halt = 'yol-siniri-asildi'
            elif self.stuck_n >= MAX_STUCK:
                self.halt = 'cok-sikisti-pes-etti'
            elif not (BOUNDS[0] <= self.pos[0] <= BOUNDS[1] and BOUNDS[2] <= self.pos[1] <= BOUNDS[3]):
                self.halt = 'alan-disina-cikti'
        if self.halt:
            self.state = self.halt
            self.pub.publish(Twist()); self.status('GOREV DURDURULDU'); return
        gx, gy = self.goal[0] - self.pos[0], self.goal[1] - self.pos[1]
        dist_goal = math.hypot(gx, gy)
        if dist_goal < 0.7:
            self.state = 'vardi'
            self.pub.publish(Twist()); self.status(); return
        # sikisma tespiti: 6 sn'de 0.3 m'den az ilerledi mi
        self.hist.append((t, *self.pos))
        self.hist = [h for h in self.hist if t - h[0] < 6.0]
        if t >= self.recover_until and self.hist and t - self.hist[0][0] > 5.5 \
                and math.hypot(self.pos[0] - self.hist[0][1], self.pos[1] - self.hist[0][2]) < 0.3:
            self.recover_until = t + 2.0
            self.recover_cmd = Twist()
            self.recover_cmd.linear.x = -0.25
            self.recover_cmd.angular.z = random.choice([-1.0, 1.0])
            self.stuck_n += 1
            L = [r for i, r in enumerate(s.ranges) if math.isfinite(r) and 0.3 < s.angle_min + i * s.angle_increment < 1.4]
            R = [r for i, r in enumerate(s.ranges) if math.isfinite(r) and -1.4 < s.angle_min + i * s.angle_increment < -0.3]
            self.commit_dir = 1 if (sum(L) / max(1, len(L))) >= (sum(R) / max(1, len(R))) else -1
            self.commit_until = t + 8.0      # 8 sn boyunca bu tarafa dolan (tuzaktan cik)
            self.state = 'sikisti-kurtariyor'
            self.hist = []
        if t < self.recover_until:
            self.pub.publish(self.recover_cmd); self.status('geri-donus'); return
        # aday yonler: robot cercevesinde -100..+100 derece
        goal_dir = math.atan2(gy, gx) - self.yaw
        goal_dir = math.atan2(math.sin(goal_dir), math.cos(goal_dir))
        cands = [math.radians(a) for a in range(-100, 101, 4)]
        blocked = [False] * len(cands)
        free_d = [LOOK] * len(cands)
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r > LOOK or r < 0.05:
                continue
            th = s.angle_min + i * s.angle_increment
            half = math.asin(min(1.0, ROBOT_R / max(r, ROBOT_R + 0.01)))   # engelin kapattigi aci
            for j, c in enumerate(cands):
                if abs(math.atan2(math.sin(c - th), math.cos(c - th))) < half:
                    blocked[j] = True
                    free_d[j] = min(free_d[j], r)
        best, best_cost = None, 1e9
        for j, c in enumerate(cands):
            if blocked[j] and free_d[j] < 1.0:
                continue
            pen = 1.2 if (t < self.commit_until and self.commit_dir * c < -0.2) else 0.0
            cost = pen + abs(c - goal_dir) * 1.0 + abs(c - self.prev_dir) * 0.4 + (0.0 if not blocked[j] else 1.5)
            if cost < best_cost:
                best, best_cost = c, cost
        cmd = Twist()
        if best is None:                     # her yon kapali: olduğu yerde don
            cmd.angular.z = 1.0 * (1 if goal_dir >= 0 else -1)
            self.state = 'yon-ariyor'
        else:
            self.prev_dir = best
            front = min([free_d[j] for j, c in enumerate(cands) if abs(c - best) < 0.3] or [LOOK])
            cmd.angular.z = max(-WMAX, min(WMAX, 2.2 * best))
            cmd.linear.x = VMAX * max(0.0, math.cos(best)) ** 2 * min(1.0, front / 1.0)
            self.state = 'gidiyor'
        self.pub.publish(cmd)
        self.status()


def main():
    rclpy.init(); rclpy.spin(Avoid())
