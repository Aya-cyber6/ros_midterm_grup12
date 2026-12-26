"""Repeatable lab operations. Only tour and pose tests publish Twist directly."""
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
import yaml

from .core import angle, box_gap, clamp, errors, front_distance, steer


def pose_tuple(p):
    q = p.orientation
    return (p.position.x, p.position.y,
            math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))


def put_pose(p, xyz):
    x, y, yaw = xyz
    p.position.x, p.position.y = float(x), float(y)
    p.orientation.z, p.orientation.w = math.sin(yaw/2), math.cos(yaw/2)


def stamp(msg):
    return msg.header.stamp.sec + 1e-9*msg.header.stamp.nanosec


class Lab(Node):
    def __init__(self, mode):
        super().__init__('group12_' + mode, parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.mode = mode
        root = Path(get_package_share_directory('grup12_final'))
        self.route = yaml.safe_load((root / 'config/route.yaml').read_text())
        self.state = {}
        self.last = {}
        self.count = {}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.badge = 'waiting'
        self.outdir = Path(os.getenv('G12_EVIDENCE', 'evidence')).resolve()
        self.outdir.mkdir(exist_ok=True, parents=True)
        self.tag = datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '_' + mode
        self.file = (self.outdir / (self.tag + '.csv')).open('w', newline='', buffering=1)
        self.writer = csv.writer(self.file)
        self.writer.writerow(['sim_s', 'phase', 'truth_stamp', 'truth_x', 'truth_y', 'truth_yaw',
                              'amcl_stamp', 'amcl_x', 'amcl_y', 'amcl_yaw', 'position_error_m',
                              'heading_error_rad', 'gap_to_planned_box_m', 'global_paths',
                              'local_paths', 'global_costmaps', 'local_costmaps'])
        self.prev = -1.0
        self.vel = None
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, typ, name in [
                ('odom', Odometry, '/odom'), ('truth', Odometry, '/truth'),
                ('scan', LaserScan, '/scan'), ('amcl', PoseWithCovarianceStamped, '/amcl_pose'),
                ('map', OccupancyGrid, '/map'), ('global', RosPath, '/plan'),
                ('local', RosPath, '/local_plan'),
                ('gc', OccupancyGrid, '/global_costmap/costmap'),
                ('lc', OccupancyGrid, '/local_costmap/costmap')]:
            qos = transient if key in ('amcl', 'map') else qos_profile_sensor_data
            self.create_subscription(typ, name, lambda msg, k=key: self.receive(k, msg), qos)
        print(f'Kayıt: {self.file.name}', flush=True)

    def receive(self, key, msg):
        self.state[key] = msg
        self.last[key] = time.monotonic()
        self.count[key] = self.count.get(key, 0) + 1

    def pose(self, key):
        return pose_tuple(self.state[key].pose.pose)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def record(self, force=False):
        if 'truth' not in self.state or (not force and self.now()-self.prev < .2):
            return
        self.prev = self.now()
        xyz = self.pose('truth')
        measurement = [None]*6
        if 'amcl' in self.state:
            est = self.pose('amcl')
            measurement = [stamp(self.state['amcl']), *est, *errors(est, xyz)]
        gap = box_gap(xyz[0], xyz[1], self.route['box_center'])
        self.writer.writerow([self.now(), self.badge, stamp(self.state['truth']), *xyz,
                              *measurement, gap, *[self.count.get(k,0)
                              for k in ('global', 'local', 'gc', 'lc')]])

    def step(self):
        if not rclpy.ok():
            raise KeyboardInterrupt
        rclpy.spin_once(self, timeout_sec=0.035)
        self.record()

    def wait(self, predicate, timeout, why):
        end = time.monotonic()+timeout
        while not predicate():
            if time.monotonic() > end:
                raise RuntimeError(why)
            self.step()

    def delay(self, t):
        target = self.now()+t
        self.wait(lambda: self.now() >= target, max(15, 12*t), 'Simülasyon saati ilerlemiyor.')

    def check(self):
        self.wait(lambda: self.now() > 0 and all(self.count.get(k,0)>1
                  for k in ('scan','odom','truth')), 100,
                  'Saat, LiDAR, odometri veya ölçüm eksik. Gelen konular: '
                  'kontrol için bash run.sh topics kullanın.')
        scan = self.state['scan']
        if (scan.header.frame_id != 'lidar_link' or len(scan.ranges)<300 or
                not any(math.isfinite(r) and r >= scan.range_min for r in scan.ranges)):
            raise RuntimeError('Geçersiz LiDAR verisi. /scan frame_id ve OGRE2 durumuna bakın.')
        self.wait(lambda: self.tf.can_transform('odom', 'lidar_link', Time()),
                  30, 'odom → base_link → lidar_link eksik.')
        # The first stationary SLAM scan can be entirely unknown. Drive before
        # requiring free/occupied cells. AMCL must use a populated saved map.
        self.wait(lambda: 'map' in self.state, 90, 'Harita alınamadı.')
        if self.mode in ('wrong', 'reset', 'goals'):
            cells = self.state['map'].data
            if max(cells, default=-1) < 65 or 0 not in cells:
                raise RuntimeError('Kayıtlı haritada serbest veya dolu hücre yok.')
        self.wait(lambda: self.tf.can_transform('map', 'base_link', Time()),
                  40, 'map → odom eksik. SLAM veya AMCL durumunu kontrol edin.')
        print('Saat, LiDAR, odometri, referans konum, harita ve TF alındı.', flush=True)

    def cmd(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.vel.publish(msg)

    def stop(self):
        if self.vel and rclpy.ok():
            for _ in range(4):
                self.cmd(0, 0)
                self.step()
            self.delay(.4)

    def survey_pose(self):
        from types import SimpleNamespace
        t = self.tf.lookup_transform("map", "base_link", Time())
        if self.now() - stamp(t) > 0.85:
            raise RuntimeError("Harita konumu gecikti")
        a = t.transform
        return pose_tuple(SimpleNamespace(position=a.translation, orientation=a.rotation))

    def drive(self, control, max_sim):
        if self.vel is None:
            self.vel = self.create_publisher(Twist, '/cmd_vel', 5)
            self.wait(lambda: self.vel.get_subscription_count()>0, 12, '/cmd_vel köprüsü yok.')
        start, wall = self.now(), time.monotonic()
        next_tick = start
        try:
            while True:
                self.step()
                if time.monotonic()-wall > 12*max_sim or self.now()-start > max_sim:
                    raise RuntimeError('Hareket süresi aşıldı.')
                if any(time.monotonic()-self.last[k] > 4 or self.now()-stamp(self.state[k]) > .85
                       for k in ('odom', 'scan')):
                    raise RuntimeError('Sensör verisi gecikti. Robot durduruldu.')
                if self.now() < next_tick:
                    continue
                next_tick = self.now()+.05
                v, w, done = control(self.survey_pose() if self.mode == 'tour' else self.pose('odom'))
                if done:
                    break
                if v > 0:
                    s = self.state['scan']
                    d = front_distance(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
                    if d is None or d < .53:
                        raise RuntimeError('Ön mesafe yetersiz. Haritalama turunu elle tamamlayın.')
                self.cmd(v,w)
        finally:
            self.stop()

    def tour(self):
        if 'amcl' in self.state or 'slam_toolbox' not in self.get_node_names():
            raise RuntimeError('Tur yalnızca SLAM açıkken kullanılabilir.')
        d, a = errors(self.pose('odom'), (0,0,0))
        if d > .20 or a > .25:
            raise RuntimeError('Turu yeni açılmış haritalama oturumunda başlatın.')
        for i,xy in enumerate(self.route['tour'], 1):
            self.badge = f'tour_{i}'
            print(f'Haritalama turu {i}/4 → {xy}', flush=True)
            self.drive(lambda p: steer(p, xy), 65)
        self.drive(lambda p: (0,clamp(-1.6*angle(p[2]),.45),abs(angle(p[2]))<.035), 15)
        self.delay(3)
        print('Tur bitti. RViz üzerinde haritanın tamamlandığını kontrol edin.', flush=True)

    def localize(self, wrong):
        self.wait(lambda: 'amcl' in self.state and 'lc' in self.state, 80,
                  'AMCL veya Nav2 etkin değil. Navigasyon modunu kontrol edin.')
        d, a = errors(self.pose('odom'), (0,0,0))
        if d > .22 or a > .30:
            raise RuntimeError('Bu deney yalnızca başlangıç noktasında, hedeflerden önce yapılır.')
        pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.wait(lambda: pub.get_subscription_count()>0, 10, 'AMCL /initialpose dinlemiyor.')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        initial = self.route['wrong_pose'] if wrong else [0.,0.,0.]
        put_pose(msg.pose.pose, initial)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .25 if wrong else .012
        msg.pose.covariance[35] = .10 if wrong else .008
        self.badge = 'wrong_seed' if wrong else 'manual_reset'
        self.record(True)
        before = self.count['amcl']
        pub.publish(msg)
        print(f'Gönderilen başlangıç tahmini: {initial}', flush=True)
        self.wait(lambda: self.count['amcl']>before, 22, 'Yeni AMCL tahmini gelmedi.')
        self.delay(2.0)
        self.badge = 'turn'
        previous = self.pose('odom')[2]
        turned = 0.0
        def turn(p):
            nonlocal previous, turned
            turned += angle(p[2] - previous)
            previous = p[2]
            left = 2*math.pi - turned
            return 0, min(.42, max(.075, left*1.4)), left < .024
        self.drive(turn, 34)
        self.delay(1.0)
        self.badge = 'end'
        self.record(True)
        if self.count['amcl'] < before+5 or self.now()-stamp(self.state['truth']) > .6:
            raise RuntimeError('Deneyde yeterli güncel ölçüm alınmadı.')
        d,a = errors(self.pose('amcl'), self.pose('truth'))
        print(f'Son fark: {d:.3f} m, {math.degrees(a):.1f} derece. RViz örtüşmesini inceleyin.')
        if d > .25 or a > .30:
            print('İç kontrol eşiği aşılmış. Bu koşuyu raporlayın. Gerekirse bash run.sh reset kullanın.')
            return 3
        return 0

    def goals(self):
        client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.wait(lambda: 'amcl' in self.state and 'gc' in self.state and 'lc' in self.state
                  and client.server_is_ready(), 100, 'Nav2 veya maliyet haritası hazır değil.')
        positions = self.route['goals']
        if len(positions) < 3:
            raise RuntimeError('En az üç hedef tanımlayın.')
        for i, pos in enumerate(positions,1):
            self.badge = f'goal_{i}'
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            put_pose(goal.pose.pose, pos)
            print(f'Hedef {i}/{len(positions)} → {pos}', flush=True)
            sent = client.send_goal_async(goal)
            self.wait(sent.done, 25, 'Hedef isteği zaman aşımına uğradı.')
            handle = sent.result()
            if not handle.accepted:
                raise RuntimeError(f'Hedef {i} reddedildi.')
            result = handle.get_result_async()
            now = self.now()
            try:
                self.wait(lambda: result.done() or self.now()-now>155, 650,
                          'Nav2 yanıt vermedi.')
                if not result.done():
                    raise RuntimeError(f'Hedef {i} 155 simülasyon saniyesinde tamamlanamadı.')
            finally:
                if not result.done() and rclpy.ok():
                    cancel = handle.cancel_goal_async()
                    self.wait(cancel.done, 6, 'İptal yanıtı alınamadı.')
            code = result.result().status
            ok = code == GoalStatus.STATUS_SUCCEEDED
            self.badge = f'goal_{i}_success' if ok else f'goal_{i}_status_{code}'
            self.record(True)
            if not ok:
                raise RuntimeError(f'Hedef {i} başarısız. Durum {code}. Sıra durduruldu.')
            print(f'Hedef {i} için Nav2 başarı bildirdi. Ekran görüntüsünü alın.', flush=True)
            self.delay(3.0)
        if not self.count.get('local') or not self.count.get('global'):
            raise RuntimeError('Üç eylem bitti ancak global veya yerel plan mesajı görülmedi.')
        print('Üç hedef de tamamlandı. Engel geçişini RViz ve Gazebo kaydından kontrol edin.')


def main():
    args = remove_ros_args(args=sys.argv)[1:]
    if len(args)!=1 or args[0] not in ('check','tour','wrong','reset','goals'):
        print('lab check | tour | wrong | reset | goals',file=sys.stderr)
        return 2
    mode = args[0]
    rclpy.init()
    lab = Lab(mode)
    try:
        lab.check()
        if mode == 'tour':
            lab.tour()
        elif mode in ('wrong','reset'):
            return lab.localize(mode=='wrong')
        elif mode == 'goals':
            lab.goals()
        return 0
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, TimeoutError) as exc:
        print(f'İşlem durdu: {exc}', file=sys.stderr)
        return 1
    finally:
        if lab.vel and rclpy.ok():
            lab.cmd(0,0)
        lab.file.close()
        lab.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
