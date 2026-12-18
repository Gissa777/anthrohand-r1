#!/usr/bin/env python3
"""Tendon-drive controller for ANTHROHAND-R1: 24 joints, 24 servos, force-controlled grip.

Every joint has its own DYNAMIXEL servo turning a capstan drum that pulls an antagonist
tendon pair. Two feedback signals come back from each servo over the bus:

* present position - the servo's 12-bit absolute encoder (4096 counts per turn)
* present current  - in mA, proportional to motor torque, so to tendon tension

The servos run in "current-based position" mode: they go to the goal position but never push
harder than the goal current. Grip strength is therefore just the current ceiling, and the
encoders tell us where the fingers actually stopped (the size of the object).

Tendons that cross several joints change length when any of those joints moves. The spec lists,
per actuator, the moment arm at every joint on its path, so

    drum_angle = sum(arm_i * joint_angle_i) / drum_radius

and the inverse (encoders -> joint angles) is the solution of that 24x24 linear system.

STATUS: runs against the built-in simulator (python control/anthrohand.py --selftest).
It has NOT been run on hardware. Check the control-table addresses against the ROBOTIS
e-Manual for your firmware before powering a real hand.

Pure standard library; `dynamixel_sdk` is imported only by DynamixelBus.
"""
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# DYNAMIXEL X-series control table (protocol 2.0): address, size in bytes
OPERATING_MODE = (11, 1)
CURRENT_LIMIT = (38, 2)
TORQUE_ENABLE = (64, 1)
GOAL_CURRENT = (102, 2)
PROFILE_VELOCITY = (112, 4)
GOAL_POSITION = (116, 4)
PRESENT_CURRENT = (126, 2)
PRESENT_POSITION = (132, 4)
MODE_CURRENT_BASED_POSITION = 5

COUNTS_PER_DEG = 4096 / 360.0
MA_PER_UNIT = 1.0            # XL330 and XC330: 1 mA per unit
# Rough torque constants from the stall points on the data sheets (N*m per A). The real curve is
# not linear near stall and includes gearbox friction - calibrate against a load cell.
KT = {"XL330-M288-T": 0.52 / 1.47, "XC330-M288-T": 0.93 / 1.80}
STALL_MA = {"XL330-M288-T": 1470, "XC330-M288-T": 1800}


# ------------------------------------------------------------------ kinematics of the tendons
class TendonMap:
    """Joint angles <-> drum angles, from the moment-arm matrix in hand_spec.json."""

    def __init__(self, spec):
        self.spec = spec
        self.acts = spec["actuators"]
        self.joints = [a["joint"] for a in self.acts]
        self.idx = {j: i for i, j in enumerate(self.joints)}
        self.limits = {c["joint"]: c["limits"] for c in spec["components"] if c["joint"]}
        self.rest = {c["joint"]: c["rest"] for c in spec["components"] if c["joint"]}
        n = len(self.acts)
        self.A = [[0.0] * n for _ in range(n)]          # drum_deg = A @ (joint_deg - rest)
        for i, a in enumerate(self.acts):
            for p in a["path"]:
                self.A[i][self.idx[p["joint"]]] = p["arm_mm"] / a["drum_radius_mm"]
        self.Ainv = _invert(self.A)

    def clamp(self, pose):
        q = dict(self.rest)
        q.update(pose)
        return {j: min(self.limits[j][1], max(self.limits[j][0], q[j])) for j in self.joints}

    def drums(self, pose):
        """Drum angle (deg from the rest pose) for every actuator, keyed by servo id."""
        q = self.clamp(pose)
        d = [q[j] - self.rest[j] for j in self.joints]
        return {a["id"]: sum(r * x for r, x in zip(row, d)) for a, row in zip(self.acts, self.A)}

    def joints_from_drums(self, drums):
        """Inverse map: what the encoders say the joints are doing."""
        d = [drums[a["id"]] for a in self.acts]
        return {j: self.rest[j] + sum(r * x for r, x in zip(row, d)) for j, row in zip(self.joints, self.Ainv)}

    def joint_torque_nmm(self, servo_id, current_ma):
        """Torque this actuator's tendon puts on its own joint for a given motor current."""
        a = self.acts[servo_id - 1]
        tension_n = KT[a["servo"]] * (current_ma / 1000.0) / (a["drum_radius_mm"] / 1000.0)
        return tension_n * a["path"][0]["arm_mm"]

    def current_for_joint_torque(self, servo_id, torque_nmm):
        a = self.acts[servo_id - 1]
        tension_n = torque_nmm / a["path"][0]["arm_mm"]
        return 1000.0 * tension_n * (a["drum_radius_mm"] / 1000.0) / KT[a["servo"]]


def _invert(m):
    n = len(m)
    a = [list(r) + [1.0 if i == j else 0.0 for j in range(n)] for i, r in enumerate(m)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(a[r][c]))
        if abs(a[p][c]) < 1e-12:
            raise ValueError("tendon map is singular: two actuators pull the same way")
        a[c], a[p] = a[p], a[c]
        k = a[c][c]
        a[c] = [x / k for x in a[c]]
        for r in range(n):
            if r != c and a[r][c]:
                f = a[r][c]
                a[r] = [x - f * y for x, y in zip(a[r], a[c])]
    return [r[n:] for r in a]


# ------------------------------------------------------------------ buses
class DynamixelBus:
    """Real hardware through a U2D2. Needs `pip install dynamixel-sdk`. Untested."""

    def __init__(self, port, baud=57600):
        import dynamixel_sdk as dx
        self.dx = dx
        self.port = dx.PortHandler(port)
        self.pkt = dx.PacketHandler(2.0)
        if not (self.port.openPort() and self.port.setBaudRate(baud)):
            raise IOError("cannot open " + port)

    def write(self, sid, reg, value):
        addr, size = reg
        value &= (1 << (8 * size)) - 1
        f = {1: self.pkt.write1ByteTxRx, 2: self.pkt.write2ByteTxRx, 4: self.pkt.write4ByteTxRx}[size]
        res, err = f(self.port, sid, addr, value)
        if res != self.dx.COMM_SUCCESS or err:
            raise IOError("servo %d write %d failed: %s %s" % (sid, addr, res, err))

    def read(self, sid, reg):
        addr, size = reg
        f = {1: self.pkt.read1ByteTxRx, 2: self.pkt.read2ByteTxRx, 4: self.pkt.read4ByteTxRx}[size]
        val, res, err = f(self.port, sid, addr)
        if res != self.dx.COMM_SUCCESS or err:
            raise IOError("servo %d read %d failed: %s %s" % (sid, addr, res, err))
        if val >= 1 << (8 * size - 1):                     # two's complement
            val -= 1 << (8 * size)
        return val

    def step(self, dt):
        import time
        time.sleep(dt)


class SimBus:
    """Stand-in for the servo bus: first-order servos, optional obstacle that blocks joints.

    `stops` maps a joint name to the angle where it meets the object. A blocked servo stalls
    there and its present current rises to the goal current, like a real one pressing on a
    surface. Good enough to exercise the control logic; it is not a physics simulation.
    """

    def __init__(self, tmap, stops=None, speed_dps=300.0):
        self.t = tmap
        self.stops = stops or {}
        self.speed = speed_dps
        self.reg = {a["id"]: {GOAL_POSITION[0]: 0, GOAL_CURRENT[0]: 200, PRESENT_POSITION[0]: 0,
                              PRESENT_CURRENT[0]: 0, TORQUE_ENABLE[0]: 0, OPERATING_MODE[0]: 3,
                              CURRENT_LIMIT[0]: STALL_MA[a["servo"]], PROFILE_VELOCITY[0]: 0}
                    for a in tmap.acts}

    def write(self, sid, reg, value):
        if reg == OPERATING_MODE and self.reg[sid][TORQUE_ENABLE[0]]:
            raise IOError("operating mode is locked while torque is on")
        if reg == GOAL_CURRENT:
            value = min(value, self.reg[sid][CURRENT_LIMIT[0]])
        self.reg[sid][reg[0]] = value

    def read(self, sid, reg):
        return self.reg[sid][reg[0]]

    def step(self, dt):
        on = {a["id"]: self.reg[a["id"]][TORQUE_ENABLE[0]] for a in self.t.acts}
        goal = self.t.joints_from_drums({s: r[GOAL_POSITION[0]] / COUNTS_PER_DEG for s, r in self.reg.items()})
        q = self.t.joints_from_drums({s: r[PRESENT_POSITION[0]] / COUNTS_PER_DEG for s, r in self.reg.items()})
        state = {}
        for a in self.t.acts:
            j = a["joint"]
            if not on[a["id"]]:
                state[j] = 0
                continue
            want = goal[j]
            stop = self.stops.get(j)
            q[j] += max(-self.speed * dt, min(self.speed * dt, want - q[j]))
            if stop is not None and q[j] >= stop and want > stop:
                q[j] = stop
                state[j] = self.reg[a["id"]][GOAL_CURRENT[0]]       # stalled against the object
            else:
                state[j] = 60 if abs(want - q[j]) > 0.5 else 15     # friction only
        drums = self.t.drums(q)
        for a in self.t.acts:
            r = self.reg[a["id"]]
            r[PRESENT_CURRENT[0]] = state[a["joint"]]
            if on[a["id"]]:
                r[PRESENT_POSITION[0]] = int(round(drums[a["id"]] * COUNTS_PER_DEG))


# ------------------------------------------------------------------ the hand
class Hand:
    def __init__(self, bus, spec=None, zero_counts=None):
        self.spec = spec or json.load(open(os.path.join(ROOT, "design", "hand_spec.json")))
        self.t = TendonMap(self.spec)
        self.bus = bus
        # encoder reading of every servo with the hand in the rest pose (set by calibrate())
        self.zero = zero_counts or {a["id"]: 0 for a in self.t.acts}

    def start(self, current_ma=250):
        for a in self.t.acts:
            self.bus.write(a["id"], TORQUE_ENABLE, 0)
            self.bus.write(a["id"], OPERATING_MODE, MODE_CURRENT_BASED_POSITION)
            self.bus.write(a["id"], GOAL_CURRENT, int(current_ma / MA_PER_UNIT))
            self.bus.write(a["id"], TORQUE_ENABLE, 1)

    def calibrate(self):
        """Call with the hand held in the rest pose (fingers straight): records encoder zeros."""
        self.zero = {a["id"]: self.bus.read(a["id"], PRESENT_POSITION) for a in self.t.acts}
        return self.zero

    def command(self, pose, current_ma=None):
        """Send a joint pose (deg). current_ma: one number or {joint: mA} ceiling."""
        for sid, deg in self.t.drums(pose).items():
            if current_ma is not None:
                joint = self.t.acts[sid - 1]["joint"]
                ma = current_ma.get(joint) if isinstance(current_ma, dict) else current_ma
                if ma is not None:
                    self.bus.write(sid, GOAL_CURRENT, int(ma / MA_PER_UNIT))
            self.bus.write(sid, GOAL_POSITION, self.zero[sid] + int(round(deg * COUNTS_PER_DEG)))

    def read(self):
        """(joint angles from the encoders, motor current in mA per joint)."""
        drums, amps = {}, {}
        for a in self.t.acts:
            drums[a["id"]] = (self.bus.read(a["id"], PRESENT_POSITION) - self.zero[a["id"]]) / COUNTS_PER_DEG
            amps[a["joint"]] = abs(self.bus.read(a["id"], PRESENT_CURRENT)) * MA_PER_UNIT
        return self.t.joints_from_drums(drums), amps

    def grip(self, closed_pose, strength=0.3, open_pose=None, dt=0.02, timeout=4.0, steps=60):
        """Close toward closed_pose and squeeze with `strength` (0..1 of stall current).

        Flexion joints get a current ceiling of strength * stall; the servo stops pushing harder
        than that, so the object sets where the fingers stop. Returns a report with which joints
        made contact (current at the ceiling and encoder short of target), where they stopped,
        and the estimated joint torque from the measured current.
        """
        strength = min(1.0, max(0.02, strength))
        start, _ = self.read()
        if open_pose:
            start.update(open_pose)
        target = self.t.clamp(closed_pose)
        ceiling = {}
        for a in self.t.acts:
            squeezing = abs(target[a["joint"]] - start[a["joint"]]) > 2.0
            ceiling[a["joint"]] = strength * STALL_MA[a["servo"]] if squeezing else 0.25 * STALL_MA[a["servo"]]
        t, k = 0.0, 0
        while t < timeout:
            k = min(steps, k + 1)
            f = k / steps
            pose = {j: start[j] + (target[j] - start[j]) * f for j in self.t.joints}
            self.command(pose, ceiling)
            self.bus.step(dt)
            t += dt
            q, amps = self.read()
            if k == steps and all(abs(q[j] - target[j]) < 1.0 or amps[j] >= 0.9 * ceiling[j] for j in self.t.joints):
                break
        q, amps = self.read()
        contact = {}
        for a in self.t.acts:
            j = a["joint"]
            if amps[j] >= 0.9 * ceiling[j] and target[j] - q[j] > 1.5:
                contact[j] = {"stopped_at_deg": round(q[j], 1), "target_deg": round(target[j], 1),
                              "current_ma": round(amps[j]),
                              "joint_torque_nmm": round(self.t.joint_torque_nmm(a["id"], amps[j]), 1)}
        return {"strength": strength, "contact": contact, "joints": q, "currents_ma": amps,
                "total_current_a": round(sum(amps.values()) / 1000.0, 2)}

    def release(self, pose=None):
        self.command(pose or {}, 250)


# ------------------------------------------------------------------ self-test
def selftest():
    spec = json.load(open(os.path.join(ROOT, "design", "hand_spec.json")))
    t = TendonMap(spec)
    assert len(t.acts) == 24 and len(set(t.joints)) == 24, "one actuator per joint"
    assert set(t.joints) == set(t.limits), "every joint in the model has an actuator"
    gestures = json.load(open(os.path.join(ROOT, "design", "gestures.json")))["gestures"]
    worst, most = 0.0, 0.0
    for name, pose in gestures.items():
        d = t.drums(pose)
        back = t.joints_from_drums(d)
        want = t.clamp(pose)
        worst = max(worst, max(abs(back[j] - want[j]) for j in t.joints))
        most = max(most, max(abs(x) for x in d.values()))
    assert worst < 1e-6, worst
    print("tendon map: %d gestures round-trip through drum angles, worst error %.1e deg" % (len(gestures), worst))
    print("largest drum rotation in any gesture: %.0f deg (multi-turn mode allows more)" % most)

    # closed pose for a power grasp: finger curl from the fist gesture, thumb closing around the object
    fist = dict(gestures["fist"], thumb_cmc_abd=38, thumb_cmc_flex=28, thumb_mcp=40, thumb_ip=45)
    # a ~40 mm cylinder in the palm: fingers meet it part-way through the curl
    stops = {}
    for f in ("index", "middle", "ring", "little"):
        stops.update({f + "_mcp_flex": 55.0, f + "_pip": 62.0, f + "_dip": 40.0})
    stops.update({"thumb_mcp": 22.0, "thumb_ip": 25.0})
    print("\ngrip on a simulated object at three strengths:")
    last = None
    for strength in (0.1, 0.3, 0.6):
        hand = Hand(SimBus(t, stops), spec)
        hand.start()
        hand.calibrate()
        r = hand.grip(fist, strength)
        c = r["contact"]
        assert set(c) == set(stops), sorted(set(stops) ^ set(c))
        for j, s in stops.items():
            assert abs(c[j]["stopped_at_deg"] - s) < 0.6, (j, c[j])
        ma = c["index_pip"]["current_ma"]
        assert abs(ma - strength * 1470) < 2, ma
        assert last is None or ma > last
        last = ma
        print("  strength %.1f: %d joints in contact, index PIP %4d mA -> %5.1f N*mm at the joint, bus draw %.1f A"
              % (strength, len(c), ma, c["index_pip"]["joint_torque_nmm"], r["total_current_a"]))
    # nothing in the hand: fingers reach the target and no contact is reported
    hand = Hand(SimBus(t), spec)
    hand.start()
    hand.calibrate()
    r = hand.grip(fist, 0.3)
    assert not r["contact"], r["contact"]
    assert max(abs(r["joints"][j] - t.clamp(fist)[j]) for j in t.joints) < 1.0
    print("  empty hand: closes fully, no contact reported")
    print("\nself-test passed (simulation only - not run on hardware)")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
    else:
        print(__doc__)
