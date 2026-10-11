#!/usr/bin/env python3
"""RescueSwarm GCS coordinator node (runs on the GCS laptop; star topology, no drone-to-drone link).

  gcs_coordinator.py --scenario ~/rescueswarm_sim/scenarios/rand_7 --uavs uav1 uav2 --log RUN/gcs_log.jsonl

Flow: no barrier. Each drone flies its lanes and goes straight on to its delivery queue; deliveries are re-planned as targets appear;
lane stealing balances the survey; a drone delivers at once to its own detections inside the rows only it covers (plan 'auto_zone').
Reads, per drone:   /uavN/ai/targets   /uavN/mission/status   /uavN/mission/events   /uavN/mavros/local_position/pose
Publishes, per drone: /uavN/gcs/plan   (latched JSON: survey lanes, delivery queue, final)
Publishes: /gcs/status (JSON, 1 Hz: phase, targets, drones alive) for the dashboard.
On a drone it declares dead it sends RTL to that drone's flight controller (/uavN/mavros/set_mode).
The logic lives in gcs_core.py (unit-tested without ROS); this file is only the wiring.
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import gcs_core as G
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from mavros_msgs.srv import SetMode

ap = argparse.ArgumentParser(description='RescueSwarm GCS coordinator')
ap.add_argument('--scenario', required=True, help='scenario folder containing scenario.json')
ap.add_argument('--uavs', nargs='+', default=['uav1', 'uav2'])
ap.add_argument('--log', default=None, help='write every coordinator decision here (JSON lines)')
ap.add_argument('--lane', type=float, default=None, help='lane spacing override, m')
def _boolean(s):
    return str(s).lower() in ('1', 'true', 'yes', 'on')


for k, v in G.CFG.items():
    ap.add_argument('--' + k.replace('_', '-'), type=(_boolean if isinstance(v, bool) else str if isinstance(v, str) else float),
                    default=None, help='override CFG %s (default %s)' % (k, v))
ap.add_argument('--survey-alts', default=None, help='survey altitudes per drone, comma separated (default: the scenario altitudes); deliveries stay at the scenario altitudes')
A = ap.parse_args()


class Gcs(Node):
    def __init__(s):
        super().__init__('gcs_coordinator')
        sc = L.load_json(os.path.join(os.path.expanduser(A.scenario), 'scenario.json'))
        pl = sc.get('plan', {})
        starts = [tuple(sc['spawns'].get(u, L.DEFAULT_SPAWNS.get(u, (0.0, 0.0)))) for u in A.uavs]
        alts = [pl.get('alts', {}).get(u, L.DEFAULT_ALTS.get(u, 20.0)) for u in A.uavs]
        cfg = {k: getattr(A, k) for k in G.CFG if getattr(A, k, None) is not None}
        merged = dict(G.CFG, **cfg)
        salts = [float(x) for x in A.survey_alts.split(',')] if A.survey_alts else list(alts)       # lanes at survey altitude
        poly = [tuple(p) for p in sc['polygon']]
        if merged['planner'] == 'blocks' and len(A.uavs) == 2:
            legs, pinfo = G.plan_blocks(poly, starts, salts, merged['cruise_ms'])
            s.get_logger().info('lane planner: %s' % pinfo)
        else:
            plans = L.plan_all(poly, len(A.uavs), A.lane or pl.get('lane_m', L.LANE_M), pl.get('overshoot_m', L.OVERSHOOT_M), starts)
            legs = {u: plans[i]['legs'] for i, u in enumerate(A.uavs)}
        info = {u: dict(origin=starts[i], alt=salts[i], dalt=alts[i]) for i, u in enumerate(A.uavs)}
        s.co = G.Coordinator(info, legs, cfg)
        s.logf = open(os.path.expanduser(A.log), 'a') if A.log else None
        s.nlog, s.seen_ev = 0, set()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        history = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.plan_pub, s.mode_cli = {}, {}
        for u in A.uavs:
            s.plan_pub[u] = s.create_publisher(String, '/%s/gcs/plan' % u, latched)
            s.mode_cli[u] = s.create_client(SetMode, '/%s/mavros/set_mode' % u)
            s.create_subscription(String, '/%s/ai/targets' % u, lambda m, u=u: s.co.on_targets(u, json.loads(m.data), time.time()), latched)
            s.create_subscription(String, '/%s/mission/status' % u, lambda m, u=u: s.co.on_status(u, json.loads(m.data), time.time()), 10)
            s.create_subscription(String, '/%s/mission/events' % u, lambda m, u=u: s.on_event(u, json.loads(m.data)), history)
            s.create_subscription(PoseStamped, '/%s/mavros/local_position/pose' % u,
                                  lambda m, u=u: s.co.on_pose(u, m.pose.position.x, m.pose.position.y, time.time()), qos_profile_sensor_data)
        s.status_pub = s.create_publisher(String, '/gcs/status', 10)
        s.publish(s.co.take_plans())                      # initial survey plans (latched, so late drones still get them)
        s.create_timer(1.0, s.tick)
        s.get_logger().info('GCS coordinator up: %s, %d survey lanes planned' % (', '.join(A.uavs), sum(len(v) for v in legs.values())))

    def on_event(s, u, ev):
        key = (u, ev.get('t'), ev.get('type'), ev.get('id'), ev.get('lane'), ev.get('x'), ev.get('y'))
        if key in s.seen_ev:                              # TRANSIENT_LOCAL replays old events to late subscribers
            return
        s.seen_ev.add(key)
        s.co.on_event(u, ev, time.time())

    def publish(s, plans):
        for u, p in plans.items():
            s.plan_pub[u].publish(String(data=json.dumps(p)))
            s.get_logger().info('plan -> %s: seq %d %s (%d lanes, %d queue items)' % (u, p['seq'], p['mode'], len(p['survey']), len(p['queue'])))

    def tick(s):
        s.publish(s.co.tick(time.time()))
        for u in getattr(s.co, 'kill_cmds', []):         # a drone declared dead must not be left hovering: RTL on its FCU
            if self_once(s, u):
                req = SetMode.Request(custom_mode='RTL')
                if s.mode_cli[u].service_is_ready():
                    s.mode_cli[u].call_async(req)
                s.get_logger().warn('%s declared dead - RTL requested on its flight controller' % u)
        while s.nlog < len(s.co.log):                     # write new decisions to the log
            rec = dict(s.co.log[s.nlog], t=round(time.time(), 2))
            s.nlog += 1
            if s.logf:
                s.logf.write(json.dumps(rec) + '\n'); s.logf.flush()
            if rec['kind'] in ('barrier', 'allocated', 'dead', 'replan', 'survey_taken_over', 'done', 'abort', 'stall', 'stall_cleared', 'rejected', 'lane_stolen', 'claimed'):
                s.get_logger().info('%s' % json.dumps(rec))
        tr = s.co.fuse.tracks
        st = dict(phase=s.co.phase, targets=len(tr), delivered=sum(1 for t in tr.values() if t['status'] == 'delivered'),
                  alive=s.co.alive(), kits={u: d['kits'] for u, d in s.co.d.items()})
        s.status_pub.publish(String(data=json.dumps(st)))


_done_kill = set()


def self_once(s, u):
    if u in _done_kill:
        return False
    _done_kill.add(u)
    return True


def main():
    rclpy.init()
    n = Gcs()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    except Exception as e:                      # start_swarm.sh stops the stack under us: not an error
        if type(e).__name__ != 'ExternalShutdownException':
            raise
    n.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
