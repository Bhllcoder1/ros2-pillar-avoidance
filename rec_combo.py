"""Robotun kamerasi (sol) + lidar ust gorunum (sag) -> tek mp4. Hedefi de kendisi gonderir."""
import json, math, subprocess, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Point
from std_msgs.msg import String
from PIL import Image as I, ImageDraw

H, PW, RMAX = 540, 540, 6.5
SC = (H / 2 - 20) / RMAX


class N(Node):
    def __init__(s):
        super().__init__('combo')
        s.cam = s.scan = None
        s.stat = {}
        s.create_subscription(Image, '/camera', lambda m: setattr(s, 'cam', (m.width, m.height, bytes(m.data))), 2)
        s.create_subscription(LaserScan, '/scan', lambda m: setattr(s, 'scan', m), 2)
        s.create_subscription(String, '/avoid/status', lambda m: setattr(s, 'stat', json.loads(m.data)), 5)
        s.pub = s.create_publisher(Point, '/goal', 5)


def panel(scan, stat):
    im = I.new('RGB', (PW, H), (14, 18, 28)); d = ImageDraw.Draw(im)
    cx, cy = PW // 2, H // 2
    for r in (2, 4, 6):
        d.ellipse([cx - r * SC, cy - r * SC, cx + r * SC, cy + r * SC], outline=(45, 60, 80))
        d.text((cx + 4, cy - r * SC), f'{r} m', fill=(90, 110, 130))
    if scan is not None:
        for i, r in enumerate(scan.ranges):
            th = scan.angle_min + i * scan.angle_increment
            hit = math.isfinite(r) and r < RMAX
            rr = r if hit else RMAX
            x, y = cx - rr * math.sin(th) * SC, cy - rr * math.cos(th) * SC
            d.line([cx, cy, x, y], fill=(30, 50, 70) if not hit else (70, 50, 40))
            if hit:
                d.ellipse([x - 3, y - 3, x + 3, y + 3], fill=(255, 140, 40))
    d.rectangle([cx - 0.15 * SC, cy - 0.25 * SC, cx + 0.15 * SC, cy + 0.25 * SC], fill=(60, 160, 255))
    d.polygon([(cx, cy - 0.38 * SC), (cx - 6, cy - 0.25 * SC), (cx + 6, cy - 0.25 * SC)], fill=(255, 255, 255))
    d.text((10, 8), 'LIDAR  (robot yukari bakiyor)', fill=(220, 230, 240))
    d.text((10, H - 34), f"durum: {stat.get('durum', '-')}", fill=(220, 230, 240))
    k = stat.get('konum', ['-', '-'])
    d.text((10, H - 18), f"konum: {k[0]}, {k[1]}   hedefe: {stat.get('hedefe_mesafe', '-')} m", fill=(150, 170, 190))
    return im


def main():
    global GX, GY
    GX, GY = map(float, open('gz/goal.txt').read().split())
    rclpy.init(); n = N()
    ff = None; t_cam = None; sent = 0; done_n = 0; t0 = time.time(); nxt = 0.0; frames = 0
    while rclpy.ok() and time.time() - t0 < 170:
        rclpy.spin_once(n, timeout_sec=0.02)
        if n.cam is None or n.scan is None:
            continue
        now = time.time()
        if t_cam is None:
            t_cam = now
        if sent < 3 and now - t_cam > 3 + sent:     # hedefi gonder (3 kez, garanti)
            n.pub.publish(Point(x=GX, y=GY)); sent += 1
        if now < nxt:
            continue
        nxt = now + 0.1
        w, h, data = n.cam
        left = I.frombytes('RGB', (w, h), data)
        fr = I.new('RGB', (w + PW, H)); fr.paste(left, (0, 0)); fr.paste(panel(n.scan, n.stat), (w, 0))
        if ff is None:
            ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w + PW}x{H}',
                                   '-r', '10', '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', 'robot_kamera_lidar.mp4'], stdin=subprocess.PIPE)
        ff.stdin.write(fr.tobytes()); frames += 1
        if sent >= 1 and n.stat.get('durum') == 'vardi':
            done_n += 1
            if done_n > 15: break
    if ff is None:
        raise SystemExit('Kayit yapilamadi: 170 sn icinde /camera ve /scan alinamadi (Gazebo, kopru ve ROS_DOMAIN_ID degerini kontrol edin)')
    ff.stdin.close(); ff.wait()
    print('kare', frames, 'sure', round(time.time() - t0))


if __name__ == '__main__':
    main()
