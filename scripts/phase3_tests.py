#!/usr/bin/env python3
"""Phase 3: automatic validation flights for the Rev 11 airframe (Simulation Guide tests 1-7).
Run: start_run.sh phase3_tests.py 20 rescueswarm_12s.parm
Wind (6 m/s) is on for every test. Timings are converted to sim time via Gazebo's real-time factor."""
import math, os, re, subprocess, time, statistics as st
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu
from mavros_msgs.msg import State, RCOut
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

TW_TARGET = 2.91    # BOM Weight & Performance: T/W, full pack
ALT = 25.0
SDF = os.path.expanduser('~/ardupilot_gazebo/models/rescueswarm_quad_2/model.sdf')
JOINTS = '/world/iris_runway/model/rescueswarm_quad_2/joint_state'

def yaw_of(q): return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
def tilt_of(q): return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2*(q.x*q.x + q.y*q.y)))))
def wrap(a): return (a + math.pi) % (2*math.pi) - math.pi
def gz_echo(topic, n, timeout):
    try: return subprocess.run(['gz', 'topic', '-e', '-t', topic, '-n', str(n)],
                               capture_output=True, text=True, timeout=timeout).stdout
    except Exception: return ''

class P3(Node):
    def __init__(s):
        super().__init__('phase3_tests')
        s.pose = s.state = s.imu = s.rc = None; s.results = []; s.rtf = 1.0
        for typ, top, attr in ((PoseStamped, '/mavros/local_position/pose', 'pose'), (State, '/mavros/state', 'state'),
                               (Imu, '/mavros/imu/data', 'imu'), (RCOut, '/mavros/rc/out', 'rc')):
            s.create_subscription(typ, top, (lambda a: lambda m: setattr(s, a, m))(attr), qos_profile_sensor_data)
        s.sp = s.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        s.arm = s.create_client(CommandBool, '/mavros/cmd/arming')
        s.mode = s.create_client(SetMode, '/mavros/set_mode')
        s.tko = s.create_client(CommandTOL, '/mavros/cmd/takeoff')

    def wait(s, sec):
        t0 = time.time()
        while time.time() - t0 < sec: rclpy.spin_once(s, timeout_sec=0.05)
    def call(s, cli, req):
        cli.wait_for_service(); f = cli.call_async(req)
        while not f.done(): rclpy.spin_once(s, timeout_sec=0.05)
        return f.result()
    def rec(s):
        p, q = s.pose.pose.position, s.pose.pose.orientation
        r = math.degrees(math.hypot(s.imu.angular_velocity.x, s.imu.angular_velocity.y)) if s.imu else 0.0
        return (time.time(), p.x, p.y, p.z, yaw_of(q), r, tilt_of(q))
    def fly(s, x, y, z, yaw, sec=None, tol=None, timeout=90.0, publish=True):
        sp = PoseStamped(); sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = float(x), float(y), float(z)
        sp.pose.orientation.z, sp.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        t0, smp = time.time(), []
        while True:
            if publish: sp.header.stamp = s.get_clock().now().to_msg(); s.sp.publish(sp)
            rclpy.spin_once(s, timeout_sec=0.05)
            if s.pose: smp.append(s.rec())
            el = time.time() - t0
            if sec is not None and el >= sec: break
            if tol is not None and smp and math.dist(smp[-1][1:4], (x, y, z)) < tol: break
            if el > timeout: s.get_logger().warn(f'fly ({x},{y},{z}) timed out'); break
        return smp, time.time() - t0
    def add(s, name, value, ok, hint=''):
        s.results.append((name, value, 'PASS' if ok else 'CHECK', '' if ok else hint))
        s.get_logger().info(f"{'PASS ' if ok else 'CHECK'} {name}: {value}")

    def thrust_check(s):
        m = ET.parse(SDF).getroot().find('model'); c = next(m.iter('control'))
        mult, p = abs(float(c.find('multiplier').text)), float(c.find('p_gain').text)
        d = float(m.find(".//joint[@name='rotor_0_joint']/axis/dynamics/damping").text)
        area = float(m.find('.//plugin/area').text)
        pwm = []
        for _ in range(40):
            rclpy.spin_once(s, timeout_sec=0.05)
            if s.rc and len(s.rc.channels) >= 4: pwm.append(sum(s.rc.channels[:4]) / 4)
        v = [abs(float(x)) for x in re.findall(r'name: "rotor_\d_joint".*?velocity:\s*([-\d.eE+]+)',
                                                gz_echo(JOINTS, 30, 30), re.S)]
        if not v or not pwm: return None
        wh = sum(v) / len(v); cmd = mult * (sum(pwm) / len(pwm) - 1000) / 1000
        if wh < 20: return None   # rotors not spinning: not airborne
        k = (p * (cmd - wh) - d * wh) / wh**2          # aerodynamic torque coefficient, from hover balance
        bb = p + d
        wmax = (-bb + math.sqrt(bb*bb + 4*k*p*mult)) / (2*k) if k > 1e-9 else mult * p / bb
        tw = (wmax / wh) ** 2                          # LiftDrag thrust ~ omega^2
        return dict(wh=wh, wmax=wmax, tw=tw, area=area, fix=area * TW_TARGET / tw)

    def run(s):
        mm = re.search(r'real_time_factor:\s*([\d.eE+-]+)', gz_echo('/stats', 1, 10))
        if mm: s.rtf = float(mm.group(1))
        S = lambda wall: wall * s.rtf
        s.get_logger().info(f'Gazebo real-time factor {s.rtf:.2f}; timings reported in sim seconds')
        while rclpy.ok() and not (s.state and s.state.connected and s.pose): s.wait(0.2)

        smp, _ = s.fly(0, 0, 0, 0, sec=6, publish=False)
        drift = max(math.hypot(r[1] - smp[0][1], r[2] - smp[0][2]) for r in smp)
        s.add('T1 sits still on ground', f'{drift*100:.1f} cm drift in 6 s', drift < 0.05, 'skid contact / spawn height')

        s.call(s.mode, SetMode.Request(custom_mode='GUIDED')); s.wait(1.0)
        for _ in range(30):
            if s.call(s.arm, CommandBool.Request(value=True)).success: break
            s.get_logger().info('arming refused (EKF3 still settling?), retrying in 3 s'); s.wait(3.0)
        else:
            s.get_logger().error('could not arm'); return
        r = s.call(s.tko, CommandTOL.Request(altitude=5.0))
        s.get_logger().info(f'takeoff command accepted: {r.success}')
        # no position targets during takeoff: a new Guided target cancels an in-progress takeoff
        t0 = time.time()
        while rclpy.ok() and (s.pose is None or s.pose.pose.position.z < 4.5) and time.time() - t0 < 60:
            s.wait(0.2)
        z = s.pose.pose.position.z if s.pose else 0.0
        if z < 4.5:
            s.add('T0 takeoff to 5 m', f'reached only {z:.1f} m in 60 s', False,
                  'motor PWM (/mavros/rc/out) ~2000 = not enough thrust; ~1000 = takeoff rejected')
            return
        s.add('T0 takeoff to 5 m', f'reached {z:.1f} m in {S(time.time() - t0):.1f} s', True)

        smp, _ = s.fly(0, 0, 5, 0, sec=20)
        zs = [r[3] for r in smp[len(smp)//4:]]; alt_std = st.pstdev(zs)
        s.add('T2 hover altitude hold (5 m)', f'std {alt_std:.3f} m', alt_std < 0.10, 'PSC_D_ACC_P / PSC_D_ACC_I')
        tc = s.thrust_check()
        if tc:
            s.add('T2 thrust-to-weight', f"{tc['tw']:.2f} vs BOM {TW_TARGET} (hover {tc['wh']:.0f} rad/s)",
                  abs(tc['tw'] / TW_TARGET - 1) < 0.10, f"python3 make_quad_sdf.py {tc['fix']:.5f}")
        else:
            s.add('T2 thrust-to-weight', 'no rotor-speed or PWM data', False, 'check gz joint_state and /mavros/rc/out')

        s.fly(0, 0, 5, 0, sec=3)
        _, wall = s.fly(0, 0, ALT, 0, tol=0.5, timeout=90)
        post, _ = s.fly(0, 0, ALT, 0, sec=6); over = max(r[3] for r in post) - ALT
        s.add('T3 climb 5 -> 25 m', f'{S(wall):.1f} s, overshoot {max(over, 0):.2f} m',
              S(wall) <= 12 and over < 0.5, 'slow: T/W; overshoot: PSC_D_POS_P / PSC_D_VEL_P')

        s.fly(0, 0, ALT, 0, sec=4)
        smp, _ = s.fly(5, 0, ALT, 0, sec=12); t0 = smp[0][0]
        over = max(r[1] for r in smp) - 5
        out = [r[0] for r in smp if abs(r[1] - 5) >= 0.3]; settle = S(out[-1] - t0) if out else 0.0
        tail = [r[5] for r in smp if r[0] - t0 > 9]; rr = math.sqrt(sum(x*x for x in tail) / len(tail)) if tail else 0.0
        s.add('T4 5 m step (wobble / settle)',
              f'overshoot {max(over, 0):.2f} m, settle {settle:.1f} s, residual rate {rr:.1f} deg/s, max tilt {max(r[6] for r in smp):.0f} deg',
              over < 0.5 and settle <= 6 and rr < 3,
              'oscillating: lower ATC_RAT_RLL/PIT_P; overshoot: raise ATC_RAT_*_D; sluggish: raise P')

        smp, _ = s.fly(5, 0, ALT, math.pi / 2, sec=10); t0 = smp[0][0]
        hit = next((r[0] for r in smp if abs(wrap(r[4] - math.pi / 2)) < math.radians(5)), None)
        fin = math.degrees(wrap(smp[-1][4])); ty = S(hit - t0) if hit else None
        s.add('T5 yaw 90 deg', f'{ty:.1f} s, final heading {fin:.0f} deg' if ty else f'not reached, final {fin:.0f} deg',
              ty is not None and ty <= 6, 'wrong way / none: rotor spin signs; slow: ATC_RAT_YAW_P')

        s.fly(0, 0, ALT, 0, tol=1.0, timeout=60); s.fly(0, 0, ALT, 0, sec=3)
        smp, wall = s.fly(200, 0, ALT, 0, tol=1.5, timeout=120); xt = max(abs(r[2]) for r in smp)
        s.add('T6 200 m cruise leg', f'{S(wall):.1f} s ({200 / S(wall):.1f} m/s avg), cross-track {xt:.2f} m',
              S(wall) <= 30 and xt < 2, 'slow: WP_SPD / accel limits; cross-track: PSC_NE_* gains')

        s.fly(200, 0, ALT, 0, sec=5)
        smp, _ = s.fly(200, 0, ALT, 0, sec=30); dev = max(math.hypot(r[1] - 200, r[2]) for r in smp)
        s.add('T7 hold in 6 m/s wind (30 s)', f'max deviation {dev:.2f} m', dev <= 1.0, 'PSC_NE_VEL_P / PSC_NE_VEL_I')
        s.call(s.mode, SetMode.Request(custom_mode='RTL'))

    def report(s):
        print('\n================ PHASE 3 RESULTS (Rev 11 airframe) ================')
        for n, v, r, h in s.results:
            print(f'{r:5s}  {n:32s} {v}' + (f'\n       -> fix: {h}' if h else ''))
        print(f"{sum(r[2] == 'PASS' for r in s.results)}/{len(s.results)} passed")

def main():
    rclpy.init(); n = P3()
    try: n.run()
    except KeyboardInterrupt: pass
    finally: n.report(); n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
