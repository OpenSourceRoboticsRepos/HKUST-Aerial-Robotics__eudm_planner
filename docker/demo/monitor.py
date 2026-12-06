#!/usr/bin/env python
"""Headless evaluator for the EUDM closed-loop demo.

Subscribes to /arena_info_dynamic (phy_simulator ground truth) and, if available, to
/hkust/plain_output (EUDM decision output of this repo's planner). Runs for DURATION seconds
and prints ego statistics, the EUDM decisions and collision checks (oriented boxes, SAT).
"""
import math
import os
import sys
from collections import Counter

import rospy
from vehicle_msgs.msg import ArenaInfoDynamic

try:
    from hkust_msg_transformer.msg import PlainOutput
except ImportError:
    PlainOutput = None

EGO = 0
DURATION = float(os.environ.get("DURATION", "60"))


def obb_corners(v):
    p, s = v.param, v.state
    c, si = math.cos(s.angle), math.sin(s.angle)
    cx = s.vec_position.x + p.d_cr * c
    cy = s.vec_position.y + p.d_cr * si
    hl, hw = p.length / 2.0, p.width / 2.0
    return [(cx + dx * c - dy * si, cy + dx * si + dy * c)
            for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def overlap(a, b):
    for poly in (a, b):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            nx, ny = y2 - y1, x1 - x2
            pa = [nx * x + ny * y for x, y in a]
            pb = [nx * x + ny * y for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


class Monitor(object):
    def __init__(self):
        self.n_arena = 0
        self.t0 = None
        self.dist = 0.0
        self.last = None
        self.vels = []
        self.min_gap = float("inf")
        self.collisions = set()
        self.n_vehicles = 0
        self.n_plan = 0
        self.n_valid = 0
        self.n_elements = []
        self.n_valid_branches = []
        self.n_valid_lc_branches = []
        self.winner_costs = []
        self.lc_winner_cycles = 0
        self.risky_winner_cycles = 0
        self.decisions = Counter()
        self.last_decision = None
        self.decision_changes = 0
        rospy.Subscriber("/arena_info_dynamic", ArenaInfoDynamic, self.on_arena, queue_size=10)
        if PlainOutput is not None:
            rospy.Subscriber("/hkust/plain_output", PlainOutput, self.on_plan, queue_size=10)

    def on_arena(self, msg):
        vs = msg.vehicle_set.vehicles
        ego = [v for v in vs if v.id.data == EGO]
        if not ego:
            return
        ego = ego[0]
        self.n_arena += 1
        self.n_vehicles = len(vs)
        p = ego.state.vec_position
        if self.last is not None:
            self.dist += math.hypot(p.x - self.last[0], p.y - self.last[1])
        self.last = (p.x, p.y)
        self.vels.append(ego.state.velocity)
        ec = obb_corners(ego)
        for v in vs:
            if v.id.data == EGO:
                continue
            d = math.hypot(v.state.vec_position.x - p.x, v.state.vec_position.y - p.y)
            self.min_gap = min(self.min_gap, d)
            if d < 8.0 and overlap(ec, obb_corners(v)):
                self.collisions.add(v.id.data)

    def on_plan(self, msg):
        self.n_plan += 1
        if not msg.valid or msg.winner_id < 0 or msg.winner_id >= len(msg.elements):
            return
        self.n_valid += 1
        self.n_elements.append(len(msg.elements))
        w = msg.elements[msg.winner_id]
        valid = [e for e in msg.elements if e.valid]
        self.n_valid_branches.append(len(valid))
        self.n_valid_lc_branches.append(sum(1 for e in valid if e.lat_cmds.strip("K")))
        self.winner_costs.append(msg.winner_cost)
        if w.lat_cmds.strip("K"):
            self.lc_winner_cycles += 1
        if w.risky:
            self.risky_winner_cycles += 1
        key = "lat=%s lon=%s" % (w.lat_cmds, w.lon_cmds)
        self.decisions[key] += 1
        first = (w.lat_cmds[:1], w.lon_cmds[:1])
        if self.last_decision is not None and first != self.last_decision:
            self.decision_changes += 1
        self.last_decision = first


def main():
    rospy.init_node("eudm_demo_monitor", anonymous=True)
    m = Monitor()
    rospy.loginfo("[monitor] running for %.0f s", DURATION)
    start = rospy.Time.now()
    r = rospy.Rate(1)
    k = 0
    while not rospy.is_shutdown() and (rospy.Time.now() - start).to_sec() < DURATION:
        r.sleep()
        k += 1
        if k % 10 == 0 and m.vels:
            print("[monitor] t=%3ds ego dist=%.1f m v=%.2f m/s plans=%d" % (k, m.dist, m.vels[-1], m.n_plan))
            sys.stdout.flush()
    v = m.vels
    print("[demo] ---- EUDM closed-loop summary (%.0f s) ----" % DURATION)
    print("[demo] arena updates: %d, vehicles in scene: %d" % (m.n_arena, m.n_vehicles))
    if v:
        print("[demo] ego distance travelled: %.1f m, mean speed %.2f m/s, max %.2f m/s, final %.2f m/s"
              % (m.dist, sum(v) / len(v), max(v), v[-1]))
    print("[demo] min centre distance ego-other: %.2f m; box collisions with ids: %s"
          % (m.min_gap, sorted(m.collisions) if m.collisions else "none"))
    if PlainOutput is not None:
        ne = (sum(m.n_elements) / float(len(m.n_elements))) if m.n_elements else 0
        print("[demo] EUDM outputs: %d (valid %d), mean DCP-tree branches per cycle: %.1f, winner changes: %d"
              % (m.n_plan, m.n_valid, ne, m.decision_changes))
        if m.n_valid_branches:
            k = float(len(m.n_valid_branches))
            print("[demo] mean feasible branches per cycle: %.1f (of which lane-change: %.1f); "
                  "mean winner cost %.3f; lane-change winners in %d cycles; risky winners %d"
                  % (sum(m.n_valid_branches) / k, sum(m.n_valid_lc_branches) / k,
                     sum(m.winner_costs) / k, m.lc_winner_cycles, m.risky_winner_cycles))
        print("[demo] winning action sequences (lat: K=keep L=left R=right; lon: M=maintain A=accel D=decel):")
        for key, n in m.decisions.most_common(6):
            print("[demo]   winner %-40s x%d" % (key, n))
    ok = m.n_arena > 0 and m.dist > 100.0 and not m.collisions
    if PlainOutput is not None and os.environ.get("EUDM_WS", "/root/ws") == "/root/ws":
        ok = ok and m.n_valid > 0
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    sys.stdout.flush()


if __name__ == "__main__":
    main()
