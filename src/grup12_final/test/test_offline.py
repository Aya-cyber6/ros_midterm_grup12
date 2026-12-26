"""Offline specifications, no ROS or graphical server required."""
from collections import deque
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from grup12_final.core import angle, errors, steer, front_distance, box_gap
from grup12_final.validation import validate_map


def read(name):
    return yaml.safe_load((ROOT / name).read_text())


def floats(e):
    return tuple(map(float,e.text.split()))


WORLD = ET.parse(ROOT/'worlds/campus.sdf').getroot().find('world')
ROBOT = WORLD.find("model[@name='smartguard']")
URDF = ET.parse(ROOT/'models/robot.urdf').getroot()
CFG = read('config/nav2.yaml')
ROUTE = read('config/route.yaml')


def obstacles(extra):
    out = []
    for m in WORLD.findall('model'):
        if m.findtext('static') != 'true' or m.get('name')=='floor':
            continue
        x,y,_,_,_,yaw = floats(m.find('pose'))
        w,d,h = floats(m.find('link/collision/geometry/box/size'))
        assert yaw==0 and h>.26
        out.append((x,y,w*.5,d*.5))
    if extra:
        g = ET.parse(ROOT/'models/new_box.sdf')
        w,d,h = floats(g.find('.//collision/geometry/box/size'))
        out.append((*ROUTE['box_center'][:2],w*.5,d*.5))
    return out


def clear(x,y,boxes,r=.39):
    for a,b,w,h in boxes:
        if (max(abs(x-a)-w,0)**2 + max(abs(y-b)-h,0)**2) < r*r:
            return False
    return True


def reachable(extra):
    # Independent flood fill with a 39 cm radius on a 5 cm grid; no SLAM data.
    boxes = obstacles(extra)
    q = deque([(0,0)])
    visited = {(0,0)}
    while q:
        x,y = q.popleft()
        for u,v in ((x-1,y),(x+1,y),(x,y+1),(x,y-1)):
            if (u,v) in visited or not (-34<u<150 and -35<v<108):
                continue
            if not clear(u/20,v/20,boxes):
                continue
            visited.add((u,v))
            q.append((u,v))
    return visited


class Configuration(unittest.TestCase):
    def test_launch_modes(self):
        for mode in ('mapping','navigation'):
            path=ROOT / ('launch/'+mode+'.launch.py')
            self.assertIn("make_launch('"+mode+"')",path.read_text())
        self.assertNotIn('obstacle_avoider',(ROOT/'grup12_final/launching.py').read_text())

    def test_model_and_tf(self):
        self.assertEqual(WORLD.get('name'),'campus')
        self.assertEqual({l.get('name') for l in ROBOT.findall('link')},
                         {l.get('name') for l in URDF.findall('link')})
        for j in ROBOT.findall('joint'):
            k=URDF.find("joint[@name='%s']"%j.get('name'))
            self.assertIsNotNone(k)
            self.assertEqual(k.find('parent').get('link'),j.findtext('parent'))
            link=j.findtext('child')
            self.assertEqual(k.find('child').get('link'),link)
            pose=floats(ROBOT.find("link[@name='%s']/pose"%link))
            self.assertEqual(pose[:3],tuple(map(float,k.find('origin').get('xyz').split())))
        dd=ROBOT.find("plugin[@name='gz::sim::systems::DiffDrive']")
        for n,val in [('frame_id','odom'),('child_frame_id','base_link'),('topic','/cmd_vel'),
                      ('odom_topic','/odom'),('tf_topic','/wheel_tf')]:
            self.assertEqual(dd.findtext(n),val)
        self.assertEqual(float(dd.findtext('wheel_radius')),.1)
        self.assertEqual(float(dd.findtext('wheel_separation')),.35)
        self.assertEqual(ROBOT.findtext('.//sensor/gz_frame_id'),'lidar_link')

    def test_bridge_truth_is_independent(self):
        b=read('config/bridge.yaml')
        t={x['ros_topic_name']:x for x in b}
        self.assertEqual(len(t),len(b))
        self.assertEqual(t['/tf']['gz_topic_name'],'/wheel_tf')
        self.assertEqual(t['/cmd_vel']['direction'],'ROS_TO_GZ')
        self.assertEqual(t['/scan']['frame_id'],'lidar_link')
        self.assertEqual(t['/truth']['gz_topic_name'],'/truth')
        self.assertNotIn('/truth',str(CFG))
        self.assertNotIn('/truth',str(read('config/slam.yaml')))

    def test_costmaps_and_controllers(self):
        for name in ('global_costmap','local_costmap'):
            p=CFG[name][name]['ros__parameters']
            self.assertGreater(p['robot_radius'],math.hypot(.3,.15))
            self.assertEqual(p['robot_base_frame'],'base_link')
            self.assertEqual(p['obstacles']['scan']['topic'],'/scan')
            self.assertGreater(p['inflation']['inflation_radius'],p['robot_radius'])
            self.assertTrue(p['use_sim_time'])
        for name,p in CFG.items():
            if not name.endswith('costmap'):
                self.assertTrue(p['ros__parameters']['use_sim_time'])
        self.assertFalse(CFG['controller_server']['ros__parameters']['enable_stamped_cmd_vel'])
        self.assertTrue(CFG['controller_server']['ros__parameters']['FollowPath']['publish_local_plan'])
        self.assertEqual(read('config/slam.yaml')['slam_toolbox']['ros__parameters']['base_frame'],'base_link')

    def test_visualization_topics(self):
        for mode in ['mapping','navigation']:
            m=read('rviz/'+mode+'.rviz')['Visualization Manager']
            self.assertEqual(m['Global Options']['Fixed Frame'],'map')
            topics={d['Topic']['Value'] for d in m['Displays'] if 'Topic' in d and d['Enabled']}
            required={'/map','/scan'}
            if mode=='navigation':
                required.update(['/particle_cloud','/plan','/local_plan',
                                 '/global_costmap/costmap','/local_costmap/costmap'])
            self.assertTrue(required.issubset(topics))

    def test_two_obstacle_cases(self):
        self.assertIsNone(WORLD.find("model[@name='red_crate']"))
        self.assertTrue(clear(2.85,0.,obstacles(False)))
        self.assertFalse(clear(2.85,0.,obstacles(True)))
        goals={(round(x*20),round(y*20)) for x,y,_ in ROUTE['goals']}
        self.assertGreaterEqual(len(goals),3)
        for extra in (False,True):
            self.assertTrue(goals.issubset(reachable(extra)))

    def test_simulate_survey_kinematics(self):
        # Ideal differential drive, integrated at 20 Hz with acceleration limits.
        x=y=a=v=w=0.
        obs=obstacles(False)
        for goal in ROUTE['tour']:
            for _ in range(1300):
                target_v,target_w,done=steer((x,y,a),goal)
                if done:
                    v=w=0.
                    break
                v += max(-.05,min(.05,target_v-v))
                w += max(-.125,min(.125,target_w-w))
                x,y=x+.05*v*math.cos(a),y+.05*v*math.sin(a)
                a=angle(a+.05*w)
                self.assertTrue(clear(x,y,obs))
            else:
                self.fail(f'Unreached survey corner: {goal}')
        self.assertLess(math.hypot(x,y),.08)

    def test_angles_and_clearance(self):
        self.assertAlmostEqual(angle(2*math.pi+.42),.42)
        d,a=errors((.55,.32,.22),(0,0,0))
        self.assertAlmostEqual(d,.6363,3)
        self.assertAlmostEqual(a,.22)
        self.assertGreater(box_gap(2.85,-.9,ROUTE['box_center']),0.)
        self.assertLess(box_gap(2.85,0.,ROUTE['box_center']),0.)

    def test_invalid_scan_is_not_free_space(self):
        self.assertIsNone(front_distance([float('inf'),0.,float('nan')],-.2,.2,.1,10))
        self.assertEqual(front_distance([.2,2.,.2],-1.,1.,.1,10),2.)

    def test_map_pair(self):
        with tempfile.TemporaryDirectory() as d:
            m=Path(d)/'campus.yaml'
            with self.assertRaises(FileNotFoundError):
                validate_map(m)
            m.write_text('image: campus.pgm\nresolution: 0.05\norigin: [0,0,0]\nfree_thresh: 0.25\noccupied_thresh: 0.65\n')
            with self.assertRaises(ValueError):
                validate_map(m)
            image=Path(d)/'campus.pgm'
            image.write_bytes(b'P5\n16 16\n255\n'+bytes([0,254])*128)
            self.assertEqual(validate_map(m),image)
            image.write_bytes(b'INVALID'*64)
            with self.assertRaises(ValueError):
                validate_map(m)


if __name__=='__main__':
    unittest.main()
