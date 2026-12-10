#!/usr/bin/env python3
"""
NLESO + NTSMC trajectory tracking for a TurtleBot (ROS 2).

Implements: Wang, Zuo, Wang, Yang, "Composite control for trajectory tracking
of wheeled mobile robots with NLESO and NTSMC", IET CTA 15:1686-1694 (2021).

  - Chained-form transform (eqs 9-13):  z1 = th, z2 = X cos th + Y sin th,
                                        z3 = X sin th - Y cos th
  - Reference chained system (14-16), tracking errors (17)
  - NLESO 1 (25-26) + finite-time controller 1 (27)  -> angular velocity w
  - NLESO 2 (28-30) + NTSMC controller 2 (31)       -> linear velocity v
  - Gains from Table 1 of the paper.

Corrections to the paper applied here (see errata_Wang2021_NLESO_NTSMC.pdf):
  [E1] linear velocity:  v = z3*w + (v2* - z2*w_dot) / w      (paper omits "/ w")
       -> the only error that changes the robot's motion. Guarded for |w| -> 0.
  [E2] f2 = -(zr2*vr1)' + f2*  (sign). f2 is estimated by NLESO 2, so no code change.
  [E6] invariant set of e1:  |e1| >= (M1/k12)^(1/alpha)      -> e1_invariant_bound()
  [E7] sliding phase: e3_dot = -beta^(q/p) e3^(q/p),
       t_s = p / (beta^(q/p) (p-q)) |e3(t_r)|^(1-q/p)          -> sliding_time()
  [E3, E4, E5] are in the proof of Theorem 1 / labels only: nothing to implement.
  Notation: e1^alpha is used as sign(e1)|e1|^alpha, e4^(p/q) as sign(e4)|e4|^(p/q),
  e4 (not measured) is taken from the observer state e4_hat.

Self-test without ROS:   python3 nleso_ntsmc_tracker.py --selftest
Live monitor without ROS (simulated robot):
    python3 nleso_ntsmc_tracker.py --sim [--speed 2] [--seed 7] [--no-turbulence] [--on-path]
        [--log file.csv] [--recovery-enter 0.08] [--turb-lin 0.02] [--turb-ang 0.10]
        [--start-dist 0.1 | --start-min 0.05 --start-max 0.15]
        [--wind 0.03 --wind-dir 90 --wind-gust 0.5 --wind-yaw 0.05
         --wind-start 20 --wind-duration 20]      (air blower; speed in m/s)
        [--pose odom | slam | true]   (what the controller sees; odom cannot see wind)

Turbulence test (default): one lap of the circle with continuous turbulence, the
robot starting at a random spot 0.2-0.5 m off the circle (it drives onto it first).
    python3 nleso_ntsmc_tracker.py
    python3 nleso_ntsmc_tracker.py --ros-args -p turbulence:=false -p start:=on_path
  Parameters: turbulence (true), turbulence_lin (m/s), turbulence_ang (rad/s),
  turbulence_tau (s), seed (-1 = new random start and turbulence each run),
  start (random | on_path), laps (1.5), omega (0.15). The turbulence is added to the /cmd_vel the
  robot receives; the controller does not know about it (see Turbulence).

Pose source (parameter pose_source):
  slam (default): /odom corrected by SLAM's map->odom TF, so slip, gusts and
                  pushes that odometry cannot see are corrected. Needs a SLAM or
                  localisation node running (slam_toolbox, Cartographer or AMCL).
  odom:           wheel odometry only (the original behaviour).

Real-robot fixes (from the logs real_wind_map.csv / baseline_random.csv, no disturbance):
  - shape_command: the Burger's wheels saturate near 0.2 m/s. v = 0.22 with w = 0.8
    turned the robot at only 0.36 rad/s, so it drove wide loops. Now v gives way to w
    (|v| + |w|*0.08 <= 0.20), v >= 0 (the paper controller flipped to -0.16 m/s
    near the path) and v, w are rate limited (a -0.16 -> +0.22 m/s step made the
    wheels slip: 22 deg heading lost in 0.3 s).
  - MapOdomCorrection: the SLAM correction is applied smoothly at the control rate
    and at most slam_max_lin m/s; it used to arrive as 3-7 cm steps every 0.2 s.
  - The localisation itself moved the pose 37 cm and 85 cm sideways in those runs
    (wheels cannot do that). The node now warns when SLAM and odometry disagree by
    more than 15 cm. No controller can track better than its localisation.

Subscribes: /odom (nav_msgs/Odometry), TF map->odom (pose_source=slam)
Publishes:  /cmd_vel (geometry_msgs/Twist)
For TurtleBot3 on ROS 2 Humble /cmd_vel is Twist. If your robot needs
TwistStamped (Jazzy TB3), change the publisher type.
"""
import math
import random
import csv
import os



# ---------------------------------------------------------------- helpers
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def sgn(x):
    return (x > 0) - (x < 0)


def spow(x, a):
    """sign-preserving power: x^(p/q) with p,q odd == sign(x)|x|^(p/q)."""
    return sgn(x) * abs(x) ** a


def phi(e, R):
    """Segmented function phi(e) of the paper."""
    if e <= -math.pi / 2:
        return -1.0 / R
    if e >= math.pi / 2:
        return 1.0 / R
    return math.sin(e) / R


# ------------------------------------------------- what the robot can actually do
def shape_command(v, w, v_prev, w_prev, dt, P):
    """Limits a (v, w) command to what a differential-drive TurtleBot can execute.

    Found on the real robot (logs real_wind_map.csv / baseline_random.csv):
      1. Wheel saturation. Each wheel of a Burger tops out near 0.2 m/s. v = 0.22
         together with w = 0.8 asks the outer wheel for 0.28 m/s: it saturates and the
         robot turned only ~40 % of what was commanded (0.36 instead of 0.83 rad/s),
         drove wide and made the big loops. Here the TURN is kept and v is reduced
         so that |v| + |w| * track/2 <= wheel_max.
      2. Step changes. The command jumped from v = -0.16 to +0.22 m/s in one step;
         the wheels slipped and the robot spun 22 deg (odom: -2.4 rad/s). v and w
         are rate limited (acc_v, acc_w).
      3. No reversing (v_min = 0): the path is driven forwards only.
    Returns (v, w)."""
    wm, ht = P.get("wheel_max", 0.0), P.get("half_track", 0.08)
    w_cap = min(P["w_max"], wm / ht) if wm > 0 else P["w_max"]
    w = max(-w_cap, min(w_cap, w))
    aw = P.get("acc_w", 0.0)
    if aw > 0 and w_prev is not None:
        w = max(w_prev - aw * dt, min(w_prev + aw * dt, w))
    v = max(P.get("v_min", -P["v_max"]), min(P["v_max"], v))
    av = P.get("acc_v", 0.0)
    if av > 0 and v_prev is not None:
        v = max(v_prev - av * dt, min(v_prev + av * dt, v))
    if wm > 0:                                     # the turn wins over the speed
        v_room = max(0.0, wm - abs(w) * ht)
        v = max(-v_room, min(v_room, v))
    return v, w


# ------------------------------------------------- corrected formulas (errata)
def velocity_from_chained(v2s, w, z2, z3, dw, w_min=0.05):
    """[E1] Corrected conversion of Controller 2's output v2* into the linear velocity.

    From v2* = w*v2 + z2*w_dot  and  v2 = -z3*w + v   (eq. 13):
        v = z3*w + (v2* - z2*w_dot) / w
    The paper prints v = z3*w + v2* - z2*w_dot (missing the division by w).
    Singular at w = 0, so |w| is limited from below by w_min.
    Returns (v, w_used)."""
    wg = w if abs(w) > w_min else math.copysign(w_min, w if w != 0 else 1.0)
    return z3 * w + (v2s - z2 * dw) / wg, wg


def velocity_printed_in_paper(v2s, w, z2, z3, dw):
    """The formula as printed in the paper (WRONG, kept only for comparison)."""
    return z3 * w + v2s - z2 * dw


def sliding_time(e3_tr, beta, p, q):
    """[E7] Time to reach e3 = 0 once on the sliding surface s = 0.
    Corrected: t_s = p / (beta^(q/p) (p-q)) |e3(t_r)|^(1-q/p)
    (paper prints beta instead of beta^(q/p))."""
    return p / (beta ** (q / p) * (p - q)) * abs(e3_tr) ** (1 - q / p)


def e1_invariant_bound(M1, k12, alpha):
    """[E6] Radius of the set e1 converges to:  |e1| <= (M1/k12)^(1/alpha)
    (paper prints exponent alpha instead of 1/alpha)."""
    return (M1 / k12) ** (1.0 / alpha)


# ------------------------------------------------------------ reference
class CircleRef:
    """Xr = cx + r cos(w t + ph), Yr = cy + r sin(w t + ph)  (paper: r=0.8, w=0.2, ph=3pi/2)."""

    def __init__(self, r=0.8, w=0.2, ph=1.5 * math.pi, cx=0.0, cy=0.8):
        self.r, self.w, self.ph, self.cx, self.cy = r, w, ph, cx, cy

    def __call__(self, t):
        a = self.w * t + self.ph
        r, w = self.r, self.w
        X, Y = self.cx + r * math.cos(a), self.cy + r * math.sin(a)
        dX, dY = -r * w * math.sin(a), r * w * math.cos(a)
        ddX, ddY = -r * w * w * math.cos(a), -r * w * w * math.sin(a)
        return X, Y, dX, dY, ddX, ddY


class FigureEightRef:
    """Lissajous figure-8 (always curved except at instants; keeps w_r mostly non-zero)."""

    def __init__(self, A=0.8, w=0.15):
        self.A, self.w = A, w

    def __call__(self, t):
        A, w = self.A, self.w
        X = A * math.sin(w * t)
        Y = A * math.sin(2 * w * t) / 2
        dX = A * w * math.cos(w * t)
        dY = A * w * math.cos(2 * w * t)
        ddX = -A * w * w * math.sin(w * t)
        ddY = -2 * A * w * w * math.sin(2 * w * t)
        return X, Y, dX, dY, ddX, ddY


class LocalFrame:
    """Path frame anchored at the robot's pose when the node starts.

    The controller always works in the path's own frame (for the circle: origin at
    the circle centre). This matters because the chained transform z2, z3 depends on
    absolute position; far from the origin small heading errors get amplified.
    Odom does not need to be reset: any start pose / heading works.

    start = the robot's start pose in the path frame (X, Y, th). Default: exactly on
    the path at ref(0), facing along it (the paper's set-up). random_start() gives a
    start pose off the path."""

    def __init__(self, ref, x0, y0, th0, start=None):
        if start is None:
            Xb, Yb, dXb, dYb, _, _ = ref(0.0)
            start = (Xb, Yb, math.atan2(dYb, dXb))
        self.Xb, self.Yb, self.x0, self.y0 = start[0], start[1], x0, y0
        self.rot = start[2] - th0                      # world -> local rotation
        self.c, self.s = math.cos(self.rot), math.sin(self.rot)

    def to_local(self, x, y, th):
        dx, dy = x - self.x0, y - self.y0
        return (self.Xb + self.c * dx - self.s * dy,
                self.Yb + self.s * dx + self.c * dy, wrap(th + self.rot))

    def to_world(self, X, Y):
        dX, dY = X - self.Xb, Y - self.Yb
        return (self.x0 + self.c * dX + self.s * dY,
                self.y0 - self.s * dX + self.c * dY)


def random_start(radius, rng, d_min=0.2, d_max=0.5, max_heading_deg=60.0):
    """A random start pose OFF the circle (circle centre at the origin of the path frame):
    random point around the circle, d_min-d_max m inside or outside it, heading up to
    +-60 deg away from the direction of travel. Returns (start pose, phase of the
    nearest point on the circle), so the reference can start right next to the robot."""
    ph = rng.uniform(0.0, 2.0 * math.pi)
    d = rng.uniform(d_min, d_max) * rng.choice((-1.0, 1.0))
    d = max(d, 0.25 - radius)                      # stay at least 0.25 m from the centre
    rho = radius + d
    th = ph + math.pi / 2 + math.radians(rng.uniform(-max_heading_deg, max_heading_deg))
    return (rho * math.cos(ph), rho * math.sin(ph), wrap(th)), ph


# ------------------------------------------------------------ turbulence test
class Turbulence:
    """Applies continuous random turbulence only during a specified time window."""

    def __init__(self, lin=0.02, ang=0.10, tau=0.5, dt=0.02,
                 seed=None, enabled=True, start_time=20.0, duration=20.0):

        self.lin, self.ang, self.tau, self.dt = lin, ang, tau, dt
        self.enabled = enabled

        self.start_time = start_time
        self.duration = duration
        self.end_time = start_time + duration

        self.seed = seed if seed is not None and seed >= 0 else random.randrange(10000)
        self.rng = random.Random(self.seed)

        self.dv = 0.0
        self.dw = 0.0

    def velocity(self, v, w, t=0.0):
        """Apply turbulence only inside the specified time window."""

        if not self.enabled or not (self.start_time <= t < self.end_time):
            return v, w

        e = math.exp(-self.dt / self.tau)
        k = math.sqrt(1.0 - e * e)

        self.dv = e * self.dv + k * self.rng.gauss(0.0, self.lin)
        self.dw = e * self.dw + k * self.rng.gauss(0.0, self.ang)

        return v + self.dv, w + self.dw

    def describe(self):
        if not self.enabled:
            return "turbulence: off"

        return (
            f"turbulence: {self.lin:g} m/s, {self.ang:g} rad/s, "
            f"tau {self.tau:g} s, "
            f"active from {self.start_time:g} to {self.end_time:g} s "
            f"(seed {self.seed})"
        )



# ------------------------------------------------------------ wind (air blower) test
class Wind:
    """Air from a fan / blower pushing the robot (simulation only).

    The wind slides the robot over the floor: the TRUE pose moves with velocity
    (vx, vy) in the world, plus a small yaw rate, while the wheels do not register
    it - so wheel odometry does not see it. Model:
      drift speed = speed * (1 + gust * n(t)), n = random gusts (unit, time const tau),
      blowing TOWARDS direction_deg (world frame, 0 = +x, 90 = +y),
      ramped in/out over `ramp` s (a fan being switched on / off),
      yaw rate = yaw * (drift / speed) * sin(direction - heading)  (side wind turns it).
    Active from start_time for duration s."""

    def __init__(self, speed=0.03, direction_deg=90.0, gust=0.5, yaw=0.05, tau=1.0,
                 dt=0.02, seed=None, enabled=True, start_time=20.0, duration=20.0, ramp=1.0):
        self.speed, self.dir, self.gust, self.yaw, self.tau = speed, math.radians(direction_deg), gust, yaw, tau
        self.dt, self.enabled, self.ramp = dt, enabled and speed > 0, ramp
        self.start_time, self.end_time = start_time, start_time + duration
        self.rng = random.Random(f"wind-{seed}")
        self.n = 0.0

    def drift(self, t, th):
        """(vx, vy, yaw rate) the wind adds to the TRUE motion at time t."""
        if not self.enabled or not (self.start_time <= t < self.end_time):
            return 0.0, 0.0, 0.0
        e = math.exp(-self.dt / self.tau)
        self.n = e * self.n + math.sqrt(1 - e * e) * self.rng.gauss(0.0, 1.0)
        ramp = 1.0 if self.ramp <= 0 else min(1.0, (t - self.start_time) / self.ramp,
                                                (self.end_time - t) / self.ramp)
        mag = max(0.0, self.speed * (1.0 + self.gust * self.n)) * ramp
        wz = self.yaw * (mag / self.speed) * math.sin(self.dir - th)
        return mag * math.cos(self.dir), mag * math.sin(self.dir), wz

    def describe(self):
        if not self.enabled:
            return "wind: off"
        return (f"wind: {self.speed*100:g} cm/s towards {math.degrees(self.dir):g} deg, "
                f"gusts +-{self.gust*100:g}%, {self.start_time:g}-{self.end_time:g} s")


# ------------------------------------------------------------ SLAM pose correction
def compose(a, b):
    """Pose composition a * b, poses as (x, y, th)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


class MapOdomCorrection:
    """Turns the odometry pose into a map pose using SLAM's map->odom transform.

    Wheel odometry cannot see motion the wheels did not make: slip, a gust or a
    push that slides the robot, being lifted and put down. The controller then
    thinks it is still on the path and never comes back. SLAM (slam_toolbox,
    Cartographer, AMCL) matches the LiDAR scan to the map and publishes the
    correction map->odom. Here:  pose_map = (map->odom) * pose_odom.
    The fresh 30-50 Hz odometry keeps the loop smooth; the slower SLAM correction
    (a few Hz) removes the drift and the unseen displacement. Not part of the paper.

    SLAM corrections jitter from scan to scan, and the controller would chase every
    jump. On the real robot (real_wind_map.csv) the pose stepped 3-7 cm sideways and
    1-3 deg every 0.2 s - a robot on wheels cannot move sideways, so that was the
    localisation, not the robot. A 1 deg change of the map->odom rotation alone moves
    the pose by 3.5 cm when the robot is 2 m from the odom origin.
    So the corrected pose is moved towards SLAM's estimate gradually, at every control
    step (not in steps when a transform arrives), measured AT THE ROBOT:
      - low-pass with time constant `tau`,
      - at most `max_lin` m/s and `max_ang` rad/s (a bad scan match that jumps 0.5 m
        becomes a slow drift the controller can follow, instead of a step).
    A real displacement (push, slip) is still followed fully, within a few seconds."""

    def __init__(self, tau=0.0, max_lin=0.0, max_ang=0.0):
        self.T = (0.0, 0.0, 0.0)          # map->odom used now (filtered)
        self.T_target = self.T            # latest map->odom from SLAM
        self.valid = False
        self.tau, self.max_lin, self.max_ang = tau, max_lin, max_ang
        self.t_last = None

    def set(self, x, y, th, t=None):
        """New map->odom transform from SLAM. Returns how far it is from the one used
        now (m, at the odom origin)."""
        if not self.valid:
            self.T = self.T_target = (x, y, th)
            self.valid = True
            return 0.0
        self.T_target = (x, y, th)
        return math.hypot(x - self.T[0], y - self.T[1])

    def gap(self, pose_odom):
        """Distance (m) at the robot between SLAM's latest pose and the pose used now."""
        a, b = compose(self.T, pose_odom), compose(self.T_target, pose_odom)
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def apply(self, pose_odom, t=None):
        """Map pose of the robot. With t: the correction is advanced (filtered) to time t.
        Without t: the latest SLAM transform is used as it is."""
        if t is None or self.tau <= 0 and self.max_lin <= 0:
            self.T = self.T_target
        elif self.t_last is not None and t > self.t_last:
            dt = t - self.t_last
            cur, tgt = compose(self.T, pose_odom), compose(self.T_target, pose_odom)
            dx, dy, dth = tgt[0] - cur[0], tgt[1] - cur[1], wrap(tgt[2] - cur[2])
            a = dt / (self.tau + dt) if self.tau > 0 else 1.0
            dx, dy, dth = a * dx, a * dy, a * dth
            if self.max_lin > 0:
                d, lim = math.hypot(dx, dy), self.max_lin * dt
                if d > lim:
                    dx, dy = dx * lim / d, dy * lim / d
            if self.max_ang > 0:
                dth = max(-self.max_ang * dt, min(self.max_ang * dt, dth))
            new = (cur[0] + dx, cur[1] + dy, wrap(cur[2] + dth))
            self.T = compose(new, inverse(pose_odom))
        if t is not None:
            self.t_last = t
        return compose(self.T, pose_odom)


# ------------------------------------------------------------ delay compensation
class DelayCompensator:
    """Predicts where the robot will be when the next command takes effect.

    Over Wi-Fi the odometry is old and the command arrives late (0.2-0.4 s in
    total). The controller then corrects errors that are already gone, overshoots
    and reverses (V shapes). Fix: integrate the commands sent during the last
    `delay` seconds forward from the measured pose, and evaluate the reference at
    t + delay. Not part of the paper."""

    def __init__(self, delay, dt):
        from collections import deque
        self.n = max(0, int(round(delay / dt)))
        self.dt = dt
        self.hist = deque([(0.0, 0.0)] * self.n, maxlen=max(1, self.n))

    def predict(self, x, y, th, w_gain=1.0):
        for v, w in (self.hist if self.n else ()):
            x += self.dt * v * math.cos(th)
            y += self.dt * v * math.sin(th)
            th += self.dt * w * w_gain
        return x, y, th

    def push(self, v, w):
        if self.n:
            self.hist.append((v, w))


CSV_HEADER = [
    "time", "x", "y", "theta", "xr", "yr", "position_error",
    "v_cmd", "w_cmd", "v_applied", "w_applied", "v_measured", "w_measured",
    "disturbance_v", "disturbance_w", "e1", "e3", "f1_hat", "f2_hat",
    "sliding_surface", "mode", "k_turn",
    "x_meas", "y_meas", "theta_meas", "wind_vx", "wind_vy", "path_error",
]


def csv_row(t, pose, xr, yr, v, w, va, wa, vm, wm, d, meas=None, wind=(0.0, 0.0)):
    """pose = true pose (sim) / pose used (robot); meas = pose the controller saw."""
    meas = meas or pose
    nan = float("nan")
    return [t, pose[0], pose[1], pose[2], xr, yr, math.hypot(pose[0] - xr, pose[1] - yr),
            v, w, va, wa, vm, wm, va - v, wa - w,
            d.get("e1", nan), d.get("e3", nan), d.get("f1h", nan), d.get("f2h", nan),
            d.get("s", nan), d.get("mode", "unknown"), d.get("k_turn", nan),
            meas[0], meas[1], meas[2], wind[0], wind[1], d.get("path_err", nan)]


# ------------------------------------------------------------ recovery
class RecoveryTracker:
    """Kanayama tracking law (Kanayama et al., 1990). Used ONLY while the robot is
    far from the reference (e.g. pushed far away). Unlike the paper's chained-form
    controller, its steering uses the position error, so it can recover from
    large offsets. Not part of the paper."""

    # Gains tuned for the turbulence test (random start off the circle, continuous
    # turbulence, 0.3 s delay): ky=25, kth=6 pull the robot onto the line ~3x faster
    # than the classic kx=1, ky=6, kth=2.5 and halve the worst error under turbulence.
    def __init__(self, kx=2.0, ky=25.0, kth=6.0, v_max=0.22, w_max=2.0):
        self.kx, self.ky, self.kth, self.v_max, self.w_max = kx, ky, kth, v_max, w_max

    def step(self, X, Y, th, ref):
        Xr, Yr, dXr, dYr, ddXr, ddYr = ref
        thr = math.atan2(dYr, dXr)
        vr = math.hypot(dXr, dYr)
        wr = (ddYr * dXr - ddXr * dYr) / max(dXr ** 2 + dYr ** 2, 1e-9)
        dx, dy = Xr - X, Yr - Y
        ex = math.cos(th) * dx + math.sin(th) * dy       # ahead of robot
        ey = -math.sin(th) * dx + math.cos(th) * dy      # left of robot
        eth = wrap(thr - th)
        dist = math.hypot(dx, dy)
        # path following (Kanayama)
        v_k = vr * math.cos(eth) + self.kx * ex
        w_k = wr + vr * (self.ky * ey + self.kth * math.sin(eth))
        # drive towards the target point (only matters when far away)
        heading_err = wrap(math.atan2(dy, dx) - th)
        v_g = self.v_max * max(0.0, math.cos(heading_err))
        w_g = 1.5 * heading_err
        # smooth blend: 0 below 0.2 m, 1 above 0.6 m. A hard switch here made the
        # robot jerk (V shapes) whenever the error hovered around the threshold.
        a = min(1.0, max(0.0, (dist - 0.2) / 0.4))
        v = (1 - a) * v_k + a * v_g
        w = (1 - a) * w_k + a * w_g
        v = max(-self.v_max, min(self.v_max, v))
        w = max(-self.w_max, min(self.w_max, w))
        return v, w


# ------------------------------------------------------------ controller
class NlesoNtsmc:
    def __init__(self, P=None):
        # Table 1 of the paper
        self.P = dict(
            a01=1.0, a02=0.25, xi01=0.1, R1=1.0,           # NLESO 1
            k1=0.1, alpha=0.9,                             # Controller 1
            b01=1.5, b02=0.75, b03=0.125, xi02=0.1, R2=4.0,  # NLESO 2
            k2=3.5, beta=5.0, D=0.1, eta=0.01, p=103, q=101,  # Controller 2
            v_max=0.22, w_max=2.0,                         # TurtleBot3 Burger limits
            v1_min=0.05,                                   # guard for division by w
            substeps=10,                                   # observer integration substeps
            boundary_layer=0.02,                           # 0 = pure sign() as in the paper
            v_filter_tau=0.0,                              # s, 0 = no output filter
            printed_v_formula=False,                       # True = paper's WRONG formula [E1]
            use_w_estimate=False,                          # use w_cmd + f1_hat in the v conversion
            wheel_max=0.0,         # m/s per wheel, 0 = off (see shape_command)
            half_track=0.08,       # m, half the wheel separation (Burger 0.160 m)
            acc_v=0.0, acc_w=0.0,  # m/s^2, rad/s^2 rate limits, 0 = off
            v_floor=0.0,           # paper controller: v >= v_floor * reference speed (0 = off)
        )
        if P:
            self.P.update(P)
        self.reset()

    # Paper's Table 1 is used with pure sign() and no filter when paper_gains=True.
    # Default (robot) set: same controller gains, slower observers + anti-chatter,
    # tuned in simulation with 0.1 s delay, motor lag and odometry noise.
    ROBOT_TUNING = dict(xi01=0.2, xi02=0.5, boundary_layer=0.1, v_filter_tau=0.1, use_w_estimate=True,
                        # real-robot limits (see shape_command): forward only, wheels
                        # <= 0.20 m/s, no step changes that make the wheels slip
                        v_min=0.0, wheel_max=0.20, acc_v=0.5, acc_w=3.0,
                        # never brake below half the reference speed (see NlesoNtsmc.step)
                        v_floor=0.5,
                        # Controller 1 gain. On a circle, being ahead of / behind the target
                        # shows up only as the heading error e1 (gap = e1 * R). With the
                        # paper's k1 = 0.1 a 2 cm gap was corrected at 0.002 rad/s and took
                        # >15 s to go (run_odom.csv); k1 = 1.0 settles it in a few seconds.
                        k1=1.0)
    PAPER_TUNING = dict(xi01=0.1, xi02=0.1, boundary_layer=0.0, v_filter_tau=0.0)

    def reset(self):
        self.e1h = self.f1h = 0.0
        self.e3h = self.e4h = self.f2h = 0.0
        self.v1s_prev = self.v2s_prev = 0.0
        self.v1_prev = None
        self.dv1 = 0.0
        self.v_out = 0.0
        self.w_out = None
        self.initialised = False

    def step(self, X, Y, th, ref, dt):
        P = self.P
        Xr, Yr, dXr, dYr, ddXr, ddYr = ref

        # reference chained system (14)-(16)
        thr = math.atan2(dYr, dXr)
        vr = math.hypot(dXr, dYr)
        wr = (ddYr * dXr - ddXr * dYr) / max(dXr ** 2 + dYr ** 2, 1e-9)  # vr1
        zr1 = thr
        zr2 = Xr * math.cos(thr) + Yr * math.sin(thr)
        zr3 = Xr * math.sin(thr) - Yr * math.cos(thr)

        # robot chained states (9)-(11)
        z2 = X * math.cos(th) + Y * math.sin(th)
        z3 = X * math.sin(th) - Y * math.cos(th)

        # tracking errors (17)
        e1 = wrap(th - zr1)
        e3 = z3 - zr3

        if not self.initialised:
            self.e1h, self.e3h = e1, e3
            self.initialised = True

        # ---- NLESO 1 (25)-(26) and NLESO 2 (28)-(30), integrated with substeps
        h = dt / P["substeps"]
        a01, a02, x1, R1 = P["a01"], P["a02"], P["xi01"], P["R1"]
        b01, b02, b03, x2, R2 = P["b01"], P["b02"], P["b03"], P["xi02"], P["R2"]
        for _ in range(P["substeps"]):
            d1 = wrap(e1 - self.e1h)
            ph1 = phi(d1 / x1, R1)
            de1h = self.f1h + a01 / x1 * d1 + ph1 + self.v1s_prev
            df1h = a02 / x1 ** 2 * d1 + ph1 / x1

            d3 = e3 - self.e3h
            ph2 = phi(d3 / x2 ** 2, R2)
            de3h = self.e4h + b01 / x2 * d3 + x2 * ph2
            de4h = self.f2h + b02 / x2 ** 2 * d3 + ph2 + self.v2s_prev
            df2h = b03 / x2 ** 3 * d3 + ph2 / x2

            self.e1h = wrap(self.e1h + h * de1h)
            self.f1h += h * df1h
            self.e3h += h * de3h
            self.e4h += h * de4h
            self.f2h += h * df2h

        # ---- Controller 1 (27): angular velocity  (e1^alpha read as sign(e1)|e1|^alpha)
        v1s = -P["k1"] * sgn(e1) * abs(e1) ** P["alpha"] - self.f1h
        w = v1s + wr  # v1 = v1* + vr1
        _, w = shape_command(0.0, w, None, self.w_out, dt, P)   # limits + rate limit on w
        v1s = w - wr  # keep observer input consistent with saturation

        # derivative of v1 (needed by the transform), lightly filtered
        if self.v1_prev is not None:
            raw = (w - self.v1_prev) / dt
            self.dv1 = 0.8 * self.dv1 + 0.2 * raw
        self.v1_prev = w

        # ---- Controller 2 (31): NTSMC on (e3, e4), using observer e4_hat
        # (e4 = d(e3)/dt is not measured; powers are real odd roots: sign*|.|^a)
        beta, p, q = P["beta"], P["p"], P["q"]
        e4 = self.e4h
        s = e3 + spow(e4, p / q) / beta
        # sign(s) replaced by a boundary-layer saturation sat(s/bl): same behaviour
        # far from the surface, no step-to-step switching near it (anti-chattering).
        bl = P["boundary_layer"]
        sw = max(-1.0, min(1.0, s / bl)) if bl > 0 else sgn(s)
        v2s = -(beta * q / p * spow(e4, 2 - p / q) + P["k2"] * s
                + (P["D"] + P["eta"]) * sw) - self.f2h

        self.v2s_cmd = v2s
        # ---- back to the real input v  [E1, corrected]:  v = z3*w + (v2* - z2*w_dot)/w
        # The chained relations (13) and v2* = v1 v2 + z2 v1_dot hold for the ACTUAL
        # turn rate of the robot. If the robot does not turn exactly as commanded,
        # NLESO 1 sees the difference as f1 (e1_dot = w_cmd - wr + f1), so the actual
        # rate is estimated by w_eff = w_cmd + f1_hat.
        w_eff = w
        if P["use_w_estimate"] and not P["printed_v_formula"]:
            w_eff = w + self.f1h
            if w != 0:   # keep it within 0.3x .. 3x of the command (guards a bad estimate)
                lo, hi = sorted((0.3 * w, 3.0 * w))
                w_eff = min(hi, max(lo, w_eff))
        if P["printed_v_formula"]:
            v = velocity_printed_in_paper(v2s, w, z2, z3, self.dv1)
            v1g = w
        else:
            v, v1g = velocity_from_chained(v2s, w_eff, z2, z3, self.dv1, P["v1_min"])
        # output low-pass on v (real wheels can't follow step-to-step jumps anyway);
        # the observer below is fed the filtered value, so it stays consistent.
        v = max(P.get("v_min", -P["v_max"]), min(P["v_max"], v))
        # Speed floor. Outside the circle the paper controller can only tighten the
        # turn by slowing down (radius = v / w), and with a slow reference (w_r = 0.105)
        # the /w in the v formula makes it brake to v = 0 for a 1 cm error. On the real
        # robot (baseline_fixed.csv) it stopped, the target ran 5 cm ahead, recovery took
        # over, and this repeated every ~0.5 s. With the floor it slows down instead
        # of stopping, keeps up with the target and still closes the radius.
        if P.get("v_floor", 0.0) > 0:
            v = max(v, min(P["v_max"], P["v_floor"] * vr))
        tau = P["v_filter_tau"]
        if tau > 0:
            a = dt / (tau + dt)
            v = self.v_out + a * (v - self.v_out)
        # what the wheels can do (speed limits, rate limits, wheel saturation)
        v, w = shape_command(v, w, self.v_out, w, dt, P)
        self.v_out, self.w_out = v, w
        self.v1s_prev = v1s
        if P["printed_v_formula"]:
            # as in the paper: NLESO 2 (eq. 29) is fed the v2* from Controller 2
            self.v2s_prev = v2s
        else:
            # feed NLESO 2 the v2* that was actually applied (after limits / filter)
            self.v2s_prev = v1g * (v - z3 * w_eff) + z2 * self.dv1

        dbg = dict(e1=e1, e3=e3, f1h=self.f1h, f2h=self.f2h, s=s,
                   ex=X - Xr, ey=Y - Yr, Xr=Xr, Yr=Yr)
        return v, w, dbg


class CompositeTracker:
    """Paper controller (NLESO + NTSMC) near the path; recovery controller when the
    robot is far off (> enter_dist). Switches back once it is close again.

    The paper controller steers only by the heading error e1, so after a sideways
    push it does not turn back towards the path: it drives a long chord and a 15 cm
    push grows to ~50 cm, ~15 s to recover. The recovery controller steers by the
    position error, so switching to it early (5 cm) brings the robot back in ~5 s."""

    def __init__(self, tuning, recovery=True, enter_dist=0.05, exit_dist=0.02, exit_heading=0.3):
        self.paper = NlesoNtsmc(tuning)
        self.rec = RecoveryTracker(v_max=self.paper.P["v_max"], w_max=self.paper.P["w_max"])
        self.use_recovery = recovery
        self.enter, self.exit, self.exit_th = enter_dist, exit_dist, exit_heading
        self.mode = "paper"
        self.last_v = 0.0
        self.last_w = None
        # turning gain of the robot = actual turn rate / commanded turn rate,
        # learned from NLESO 1 while the paper controller runs (1.0 = turns as told)
        self.k_turn = 1.0
        self.k_min, self.k_max, self.k_tau = 0.75, 1.35, 20.0

    def step(self, X, Y, th, ref, dt):
        Xr, Yr, dXr, dYr, ddXr, ddYr = ref
        dist = math.hypot(X - Xr, Y - Yr)
        eth = abs(wrap(th - math.atan2(dYr, dXr)))
        if self.use_recovery:
            if self.mode == "paper" and dist > self.enter:
                self.mode = "recovery"
            elif self.mode == "recovery" and dist < self.exit and eth < self.exit_th:
                self.mode = "paper"
                self.paper.reset()               # restart observers from current errors
                self.paper.v_out = self.last_v   # no jump in v
                self.paper.w_out = self.last_w   # ... or in w
                wr = (ddYr * dXr - ddXr * dYr) / max(dXr ** 2 + dYr ** 2, 1e-9)
                self.paper.f1h = (self.k_turn - 1.0) * wr / self.k_turn  # keep what was learned
        if self.mode == "paper":
            v, w, dbg = self.paper.step(X, Y, th, ref, dt)
            # turning-gain estimate, learned only while the robot is settled on the
            # path. A disturbance on w (turbulence, a push) also shows up in f1_hat;
            # learned from it, k_turn fell from 1.0 to 0.56 in a turbulence test,
            # recovery then over-steered by 1/0.56 and the robot sat 2.5 cm inside
            # the circle for good. So: slow (time constant k_turn_tau), bounded,
            # and frozen while off the path.
            if abs(w) > 0.1 and dist < self.exit and abs(dbg["e1"]) < 0.1:
                k = min(self.k_max, max(self.k_min, (w + self.paper.f1h) / w))
                self.k_turn += min(1.0, dt / self.k_tau) * (k - self.k_turn)
        else:
            v, w = self.rec.step(X, Y, th, ref)
            # recovery has no observer: correct for the learned turning gain directly
            if self.paper.P.get("use_w_estimate"):
                w = max(-self.rec.w_max, min(self.rec.w_max, w / self.k_turn))
            # same limits as the paper controller: no jumps, no wheel saturation
            v, w = shape_command(v, w, self.last_v, self.last_w, dt, self.paper.P)
            dbg = dict(ex=X - Xr, ey=Y - Yr, Xr=Xr, Yr=Yr, f1h=0.0, f2h=0.0)
        self.last_v, self.last_w = v, w
        dbg["mode"] = self.mode
        dbg["k_turn"] = self.k_turn
        return v, w, dbg


class TrackingPipeline:
    """Everything between the odometry pose and the velocity command, shared by the
    ROS node and the offline simulations so both run exactly the same code:
    path frame -> delay prediction -> controller."""

    def __init__(self, base_ref, start_pose, tuning, recovery=True, delay_comp=0.0, dt=0.02,
                 recovery_enter=0.05, recovery_exit=0.02, start_local=None, recovery_exit_heading=0.3):
        self.ref = base_ref
        self.frame = LocalFrame(base_ref, *start_pose, start=start_local)
        self.ctrl = CompositeTracker(tuning, recovery=recovery,
                                     enter_dist=recovery_enter, exit_dist=recovery_exit,
                                     exit_heading=recovery_exit_heading)
        self.comp = DelayCompensator(delay_comp, dt)
        self.delay = delay_comp
        self.dt = dt

    def path_error(self, pose):
        """Distance from the robot to the PATH itself (m), not to the moving target.
        After a push the robot can be back on the circle but still behind the target
        point, which kept moving; position_error shows both, this only the first.
        Circle only (nan for other paths)."""
        if not isinstance(self.ref, CircleRef):
            return float("nan")
        X, Y, _ = self.frame.to_local(*pose)
        return abs(math.hypot(X - self.ref.cx, Y - self.ref.cy) - self.ref.r)

    def command(self, t, pose):
        x, y, th = self.comp.predict(*pose, w_gain=self.ctrl.k_turn)
        v, w, d = self.ctrl.step(*self.frame.to_local(x, y, th), self.ref(t + self.delay), self.dt)
        self.comp.push(v, w)
        # target point *now* (for plots / error), in the pose frame (odom or map)
        d["xr_now"], d["yr_now"] = self.frame.to_world(*self.ref(t)[:2])
        d["path_err"] = self.path_error(pose)
        return v, w, d


def lap_circle(radius, omega, start_off_path, rng, d_min=0.05, d_max=0.15):
    """Circle for a one-lap run. start_off_path=True: the robot starts at a random spot
    off the circle (random_start) and the reference starts at the nearest point on it,
    so the robot first drives onto the circle and then follows it. False: the robot
    starts on the circle (paper set-up). Returns (ref, start pose in the path frame or
    None, time for one lap [s])."""
    if start_off_path:
        start, ph = random_start(radius, rng, d_min, d_max)
    else:
        start, ph = None, 1.5 * math.pi
    return CircleRef(r=radius, w=omega, ph=ph, cx=0.0, cy=0.0), start, 2 * math.pi / abs(omega)


# ------------------------------------------------------------ live plot
class History:
    """Thread-safe store of what the plot shows."""

    def __init__(self):
        import threading
        self.lock = threading.Lock()
        self.t, self.x, self.y, self.xr, self.yr, self.mode = [], [], [], [], [], []
        self.err, self.v_cmd, self.w_cmd, self.v_meas, self.w_meas = [], [], [], [], []
        self.path_err = []
        self.th = 0.0
        self.ref_full = None          # whole reference path, set once start pose is known
        self.events = []              # (t, text) e.g. pushes, drawn as vertical lines
        self.label = ""               # extra text for the title (e.g. turbulence level)

    def add(self, t, x, y, th, xr, yr, v_cmd, w_cmd, v_meas, w_meas, mode="paper",
            path_err=float("nan")):
        with self.lock:
            self.t.append(t); self.x.append(x); self.y.append(y)
            self.xr.append(xr); self.yr.append(yr); self.th = th
            self.err.append(math.hypot(x - xr, y - yr)); self.mode.append(mode)
            self.path_err.append(path_err)
            self.v_cmd.append(v_cmd); self.w_cmd.append(w_cmd)
            self.v_meas.append(v_meas); self.w_meas.append(w_meas)

    def add_event(self, t, text):
        with self.lock:
            self.events.append((t, text))

    def snapshot(self):
        with self.lock:
            return {k: (list(v) if isinstance(v, list) else v)
                    for k, v in self.__dict__.items() if k != "lock"}


def lap_summary(hist, near=0.03):
    """One line for the end of a run: when the robot reached the path (first time the
    paper controller drives with the error below `near`) and the error from then on."""
    d = hist.snapshot()
    i = next((k for k, (e, m) in enumerate(zip(d["err"], d["mode"]))
              if e < near and m == "paper"), None)
    if i is None:
        return f"never got within {near*100:.0f} cm of the path"
    on = d["err"][i:]
    rms = math.sqrt(sum(e * e for e in on) / len(on))
    return (f"on the path after {d['t'][i]:.1f} s, then error RMS {rms*100:.1f} cm, "
            f"max {max(on)*100:.1f} cm")


def run_live_plot(hist, is_running, save_path="tracking_run.png", w_lim=3.0):
    """Blocking matplotlib window, refreshed 10x per second. Saves a PNG when closed."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    nan = float("nan")
    fig = plt.figure(figsize=(12, 7))
    fig.canvas.manager.set_window_title("NLESO + NTSMC live monitor")
    gs = fig.add_gridspec(3, 2, width_ratios=[1.2, 1])
    ax_xy = fig.add_subplot(gs[:, 0])
    ax_e = fig.add_subplot(gs[0, 1])
    ax_v = fig.add_subplot(gs[1, 1], sharex=ax_e)
    ax_w = fig.add_subplot(gs[2, 1], sharex=ax_e)

    l_ref, = ax_xy.plot([], [], "--", color="0.6", lw=1, label="reference path")
    l_path, = ax_xy.plot([], [], color="tab:blue", lw=2, label="robot: paper controller")
    l_rec, = ax_xy.plot([], [], color="tab:green", lw=2, label="robot: recovery mode")
    p_ref, = ax_xy.plot([], [], "o", color="tab:red", ms=8, label="target point now")
    p_bot, = ax_xy.plot([], [], "o", color="tab:blue", ms=9)
    l_head, = ax_xy.plot([], [], color="tab:blue", lw=2)
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.set_xlabel("x [m]"); ax_xy.set_ylabel("y [m]")
    ax_xy.grid(alpha=0.3); ax_xy.legend(loc="upper right", fontsize=8)

    l_err, = ax_e.plot([], [], color="tab:red", label="to target point")
    l_perr, = ax_e.plot([], [], color="tab:blue", lw=1, label="to the path")
    ax_e.legend(fontsize=8, loc="upper left")
    ax_e.set_ylabel("pos. error [m]"); ax_e.grid(alpha=0.3)
    l_vc, = ax_v.plot([], [], color="tab:orange", label="commanded", zorder=3)
    l_vm, = ax_v.plot([], [], color="tab:blue", label="measured", lw=0.8)
    ax_v.set_ylabel("v [m/s]"); ax_v.grid(alpha=0.3); ax_v.legend(fontsize=8, loc="upper left")
    ax_v.set_ylim(-0.3, 0.3)
    l_wc, = ax_w.plot([], [], color="tab:orange", label="commanded", zorder=3)
    l_wm, = ax_w.plot([], [], color="tab:blue", label="measured", lw=0.8)
    ax_w.set_ylabel("w [rad/s]"); ax_w.set_xlabel("t [s]"); ax_w.grid(alpha=0.3)
    ax_w.set_ylim(-w_lim, w_lim)       # odom glitches (e.g. -125 rad/s) are clipped
    title = fig.suptitle("waiting for /odom ...", fontsize=10)
    state = {"ref_drawn": False, "events": 0}

    def update(_):
        d = hist.snapshot()
        if not d["t"]:
            return
        if not state["ref_drawn"] and d["ref_full"]:
            l_ref.set_data([p[0] for p in d["ref_full"]], [p[1] for p in d["ref_full"]])
            state["ref_drawn"] = True
        t = d["t"]
        rec = [m == "recovery" for m in d["mode"]]
        l_path.set_data([x if not r else nan for x, r in zip(d["x"], rec)],
                        [y if not r else nan for y, r in zip(d["y"], rec)])
        l_rec.set_data([x if r else nan for x, r in zip(d["x"], rec)],
                       [y if r else nan for y, r in zip(d["y"], rec)])
        p_ref.set_data([d["xr"][-1]], [d["yr"][-1]])
        hx, hy = d["x"][-1], d["y"][-1]
        p_bot.set_data([hx], [hy])
        l_head.set_data([hx, hx + 0.15 * math.cos(d["th"])], [hy, hy + 0.15 * math.sin(d["th"])])
        l_err.set_data(t, d["err"])
        l_perr.set_data(t, d["path_err"])
        l_vc.set_data(t, d["v_cmd"]); l_vm.set_data(t, d["v_meas"])
        l_wc.set_data(t, d["w_cmd"]); l_wm.set_data(t, d["w_meas"])
        for te, text in d["events"][state["events"]:]:      # pushes: vertical line + label
            for ax in (ax_e, ax_v, ax_w):
                ax.axvline(te, color="tab:purple", ls="--", lw=1)
            ax_e.text(te, 0.95, " " + text, transform=ax_e.get_xaxis_transform(),
                      va="top", color="tab:purple", fontsize=8, clip_on=True)
            i = min(range(len(t)), key=lambda k: abs(t[k] - te))
            ax_xy.plot(d["x"][i], d["y"][i], "x", color="tab:purple", ms=10, mew=2)
        state["events"] = len(d["events"])
        ax_e.relim(); ax_e.autoscale_view()
        ax_e.set_xlim(max(0, t[-1] - 90), t[-1] + 1)   # last 90 s (a 1.5-lap run is 63 s)
        ax_xy.relim(); ax_xy.autoscale_view()
        title.set_text(f"t = {t[-1]:5.1f} s    mode = {d['mode'][-1]:8s}   "
                       f"error = {d['err'][-1]*100:5.1f} cm    max = {max(d['err'])*100:5.1f} cm"
                       + (f"\n{d['label']}" if d["label"] else ""))

    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    fig.tight_layout()
    try:
        plt.show()
    finally:
        update(None)
        fig.savefig(save_path, dpi=120)
        print(f"plot saved to {save_path}")
        is_running[0] = False


# ------------------------------------------------------------ ROS 2 node
def main():
    import threading
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist

    class TrackerNode(Node):
        def __init__(self):
            super().__init__("nleso_ntsmc_tracker")
            self.declare_parameter("rate", 50.0)
            self.declare_parameter("log_file", "tracking_log.csv")
            self.declare_parameter("path", "circle")       # circle | eight
            self.declare_parameter("radius", 0.8)
            self.declare_parameter("omega", 0.15)          # rad/s on the circle (0.12 m/s at r = 0.8); faster settling than 0.105 on the real robot (run_omega015.csv)
            self.declare_parameter("laps", 1.5)            # run length, in laps of the path (1.5 laps = 63 s at omega 0.15)
            self.declare_parameter("start", "random")      # random (off the circle) | on_path
            self.declare_parameter("start_min", 0.05)      # m, random start: distance from the circle
            self.declare_parameter("start_max", 0.15)
            self.declare_parameter("plot", True)
            self.declare_parameter("paper_gains", False)
            self.declare_parameter("recovery", True)
            self.declare_parameter("recovery_enter", 0.05)   # m, switch to recovery above this error
            self.declare_parameter("recovery_exit", 0.02)    # m, back to the paper controller below
            self.declare_parameter("printed_v_formula", False)   # paper's wrong formula [E1]
            self.declare_parameter("v_floor", 0.5)   # paper controller never slower than 0.5 x reference speed (0 = off)
            self.declare_parameter("delay_comp", 0.3)   # s, Wi-Fi delay to predict over (0 = off)
            # pose source: "odom" = wheel odometry only (cannot see slip / gusts / pushes)
            #              "slam" = odometry corrected by SLAM's map->odom transform (TF)
            # self.declare_parameter("pose_source", "slam")
            self.declare_parameter("pose_source", "odom")
            self.declare_parameter("map_frame", "map")
            self.declare_parameter("odom_frame", "")       # "" = take it from /odom header
            self.declare_parameter("slam_timeout", 2.0)    # s without a TF update -> warn
            self.declare_parameter("slam_smoothing", 1.0)  # s, low-pass on the SLAM correction
            self.declare_parameter("slam_max_lin", 0.10)   # m/s, fastest the correction may move the pose
            self.declare_parameter("slam_max_ang", 0.20)   # rad/s, ... and turn it
            # turbulence test: continuous random disturbance on /cmd_vel (see Turbulence)
            self.declare_parameter("turbulence", True)
            self.declare_parameter("turbulence_lin", 1.00)
            self.declare_parameter("turbulence_ang", 1.50)
            self.declare_parameter("turbulence_tau", 0.20)


            self.declare_parameter("turbulence_start", 15.0)
            self.declare_parameter("turbulence_duration", 30.0)

            self.declare_parameter("seed", -1)               # -1 = new random run each time
            g = lambda n: self.get_parameter(n).value
            seed = g("seed") if g("seed") >= 0 else random.randrange(10000)
            self.turb = Turbulence(
                lin=g("turbulence_lin"),
                ang=g("turbulence_ang"),
                tau=g("turbulence_tau"),
                dt=1.0 / g("rate"),
                seed=seed,
                enabled=g("turbulence"),
                start_time=g("turbulence_start"),
                duration=g("turbulence_duration")
            )
            if g("start") not in ("random", "on_path"):
                raise ValueError(f"start must be 'random' or 'on_path', not {g('start')!r}")
            self.use_slam = g("pose_source") == "slam"
            self.map_frame, self.odom_frame = g("map_frame"), g("odom_frame")
            self.slam_timeout = g("slam_timeout")
            self.corr = MapOdomCorrection(g("slam_smoothing"), g("slam_max_lin"), g("slam_max_ang"))
            self.pose_odom = None
            self.last_T = None
            self.last_tf_ok = None
            self.push_seen = False     # a displacement SLAM saw and odometry did not
            self.last_push = -1e9
            if self.use_slam:
                import tf2_ros
                self.tf_buf = tf2_ros.Buffer()
                self.tf_lis = tf2_ros.TransformListener(self.tf_buf, self)
                self.get_logger().info(
                    f"pose source: SLAM ({self.map_frame} -> odom from TF, composed with /odom)")
            else:
                self.get_logger().warning(
                    "pose source: wheel odometry only - slip, gusts and pushes that slide "
                    "the robot are NOT seen and will not be corrected")
            self.plot = g("plot")
            self.hist = History()
            self.hist.label = self.turb.describe()
            if self.turb.enabled:
                self.get_logger().warning(
                    f"TURBULENCE TEST: continuous random disturbance added to /cmd_vel "
                    f"({self.turb.describe()}). Repeat this exact run with -p seed:={seed}")
            self.vel = (0.0, 0.0)
            if g("path") == "eight":
                w8 = g("omega") * 0.75
                self.base_ref = FigureEightRef(A=g("radius"), w=w8)
                self.start_local, lap = None, 2 * math.pi / w8
            else:
                # circle centred at the origin of the path frame; with start=random the
                # robot starts 0.2-0.5 m off it and the reference starts at the nearest point
                self.base_ref, self.start_local, lap = lap_circle(
                    g("radius"), g("omega"), g("start") == "random", random.Random(f"start-{seed}"),
                    g("start_min"), g("start_max"))
                if self.start_local:
                    X, Y, th = self.start_local
                    self.get_logger().info(
                        f"random start: {abs(math.hypot(X, Y) - g('radius'))*100:.0f} cm "
                        f"{'outside' if math.hypot(X, Y) > g('radius') else 'inside'} the circle, "
                        f"heading {math.degrees(wrap(th - math.atan2(Y, X) - math.pi/2)):+.0f} deg "
                        f"from the direction of travel. The circle is placed around the robot: "
                        f"leave about {g('radius')*2 + 1:.1f} m of free space.")
            self.duration = g("laps") * lap
            self.get_logger().info(f"run: {g('laps'):g} lap(s) = {self.duration:.1f} s")
            self.pipe = None   # built from the robot's pose at the first odom message
            tuning = dict(NlesoNtsmc.PAPER_TUNING if g("paper_gains") else NlesoNtsmc.ROBOT_TUNING)
            tuning["printed_v_formula"] = g("printed_v_formula")
            if not g("paper_gains"):
                tuning["v_floor"] = g("v_floor")
            self.tuning, self.recovery, self.delay_comp = tuning, g("recovery"), g("delay_comp")
            self.rec_enter, self.rec_exit = g("recovery_enter"), g("recovery_exit")
            self.get_logger().info(
                f"tuning: {'paper Table 1' if g('paper_gains') else 'robot'} {tuning}, "
                f"recovery mode: {g('recovery')} (enter > {self.rec_enter*100:.0f} cm, "
                f"exit < {self.rec_exit*100:.0f} cm), delay compensation: {g('delay_comp')} s")
            self.k_warned = False
            if g("printed_v_formula"):
                self.get_logger().warning(
                    "USING THE PAPER'S PRINTED (WRONG) v FORMULA - for comparison only. "
                    "Expect the robot not to return after a push; be ready to stop it.")
            else:
                self.get_logger().info("v formula: corrected  v = z3*w + (v2* - z2*w_dot)/w")
            self.dt = 1.0 / g("rate")
            self.finished = False
            self.pose = None
            self.t0 = None
            self.last_mode = None
            self.create_subscription(Odometry, "/odom", self.odom_cb, 20)
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_timer(self.dt, self.loop)
            self.log_i = 0
            # CSV logging
            self.log_file = open(
                g("log_file"), "w", newline="", buffering=1
            )

            self.csv_writer = csv.writer(self.log_file)

            self.csv_writer.writerow(CSV_HEADER)

            self.get_logger().info(
                f"CSV logging to {os.path.abspath(g('log_file'))}"
            )

        def odom_cb(self, m):
            p, o = m.pose.pose.position, m.pose.pose.orientation
            th = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y ** 2 + o.z ** 2))
            self.pose_odom = (p.x, p.y, th)
            self.vel = (m.twist.twist.linear.x, m.twist.twist.angular.z)
            if not self.odom_frame:
                self.odom_frame = m.header.frame_id or "odom"

        def update_slam(self, now):
            """Read the latest map->odom from TF. Returns False if none is known yet."""
            from rclpy.time import Time
            try:
                tf = self.tf_buf.lookup_transform(self.map_frame, self.odom_frame, Time())
            except Exception as ex:  # noqa: BLE001  (tf2 raises several types)
                if not self.corr.valid:
                    self.get_logger().info(
                        f"waiting for TF {self.map_frame} -> {self.odom_frame} "
                        f"(is SLAM running?): {ex}", throttle_duration_sec=2.0)
                elif now - self.last_tf_ok > self.slam_timeout:
                    self.get_logger().warning(
                        "no SLAM update for %.1f s - running on odometry only"
                        % (now - self.last_tf_ok), throttle_duration_sec=2.0)
                return self.corr.valid
            tr, q = tf.transform.translation, tf.transform.rotation
            T = (tr.x, tr.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
            if stamp != self.last_T:              # a new SLAM transform was published
                self.last_T, self.last_tf_ok = stamp, now
                self.corr.set(*T, now)
                gap = self.corr.gap(self.pose_odom)
                # manual disturbance (push / fan): the robot moved without its wheels,
                # so SLAM jumps away from odometry. Mark it on the plot (purple line).
                if (gap > 0.08 and not self.push_seen and self.t0 is not None
                        and now - self.last_push > 3.0):      # one marker per push
                    self.push_seen, self.last_push = True, now
                    self.hist.add_event(now - self.t0, f"moved {gap*100:.0f} cm")
                    self.get_logger().warning(
                        f"t={now - self.t0:5.1f}  DISPLACEMENT DETECTED: SLAM puts the robot "
                        f"{gap*100:.0f} cm from where odometry says (push, fan, slip)")
                elif gap < 0.03:
                    self.push_seen = False
                if gap > 0.15:
                    self.get_logger().warning(
                        f"SLAM and the pose in use differ by {gap*100:.0f} cm at the robot. With no "
                        f"push or wind this is the localisation jumping (featureless area, "
                        f"bad initial pose, map mismatch); the pose follows it at most "
                        f"{self.corr.max_lin*100:.0f} cm/s.", throttle_duration_sec=2.0)
            return True

        def loop(self):
            if self.pose_odom is None:
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.use_slam:
                if not self.update_slam(now):
                    self.pub.publish(Twist())   # don't start before SLAM gives a pose
                    return
                self.pose = self.corr.apply(self.pose_odom, now)
            else:
                self.pose = self.pose_odom
            if self.t0 is None:
                # place the path around the robot as it stands now (start_local: on it,
                # or at the random spot off it)
                self.t0 = now
                self.pipe = TrackingPipeline(self.base_ref, self.pose, self.tuning,
                                             recovery=self.recovery, delay_comp=self.delay_comp,
                                             dt=self.dt, recovery_enter=self.rec_enter,
                                             recovery_exit=self.rec_exit,
                                             start_local=self.start_local)
                self.hist.ref_full = [self.pipe.frame.to_world(*self.base_ref(k * 0.1)[:2])
                                      for k in range(int(self.duration / 0.1) + 2)]
                self.get_logger().info(
                    f"start pose x={self.pose[0]:.2f} y={self.pose[1]:.2f} "
                    f"th={math.degrees(self.pose[2]):.0f} deg")
            t = now - self.t0
            cmd = Twist()
            if t < self.duration:
                v, w, d = self.pipe.command(t, self.pose)
                # turbulence test: added to what the robot receives (controller doesn't know)
                # Apply turbulence
                v_applied, w_applied = self.turb.velocity(v, w, t)

                cmd.linear.x = v_applied
                cmd.angular.z = w_applied

                # Actual disturbance added to controller output
                disturbance_v = v_applied - v
                disturbance_w = w_applied - w

                xr, yr = d["xr_now"], d["yr_now"]
                err = math.hypot(self.pose[0] - xr, self.pose[1] - yr)
                self.hist.add(t, *self.pose, xr, yr, v, w, *self.vel, d["mode"], d["path_err"])
                # Position tracking error
                position_error = math.hypot(
                    self.pose[0] - xr,
                    self.pose[1] - yr
                )

                # Write experimental data
                self.csv_writer.writerow([
                    t,
                    self.pose[0],
                    self.pose[1],
                    self.pose[2],

                    xr,
                    yr,
                    position_error,

                    v,
                    w,

                    v_applied,
                    w_applied,

                    self.vel[0],
                    self.vel[1],

                    disturbance_v,
                    disturbance_w,

                    d.get("e1", float("nan")),
                    d.get("e3", float("nan")),

                    d.get("f1h", float("nan")),
                    d.get("f2h", float("nan")),

                    d.get("s", float("nan")),

                    d.get("mode", "unknown"),
                    d.get("k_turn", float("nan")),
                    self.pose[0], self.pose[1], self.pose[2],
                    float("nan"), float("nan"),
                    d["path_err"],
                ])

                # Ensure data is regularly written to disk
                if self.log_i % 25 == 0:
                    self.log_file.flush()

                if d["mode"] != self.last_mode:
                    self.get_logger().info(f"t={t:5.1f}  mode -> {d['mode']}")
                    self.last_mode = d["mode"]
                k = d["k_turn"]
                # (not with turbulence on: the noise on w makes this estimate wander)
                if t > 15 and not self.k_warned and not self.turb.enabled and not 0.8 < k < 1.25:
                    self.k_warned = True
                    self.get_logger().warning(
                        f"The robot turns about {k:.2f}x the commanded rate (according to /odom). "
                        f"The controller compensates, but check TURTLEBOT3_MODEL on the robot "
                        f"(burger) and do the rotation test.")
                self.log_i += 1
                if self.log_i % 25 == 0:
                    self.get_logger().info(
                        f"t={t:5.1f} [{d['mode']}] err={err*100:5.1f}cm "
                        f"v={v:+.3f} w={w:+.3f} turn-gain={k:.2f} "
                        f"f1^={d['f1h']:+.3f} f2^={d['f2h']:+.3f}")
            elif not self.finished:
                self.finished = True
                self.stop_count = 0
                summary = lap_summary(self.hist)
                self.hist.label += "    " + summary
                self.get_logger().info(
                    f"LAP DONE - robot stopped. {summary}. Close the plot window before "
                    f"starting the next run.")
            if self.finished:
                # send "stop" for 1 s, then go silent: a finished run whose plot window
                # is still open must not keep publishing on /cmd_vel and fight the
                # next run (two publishers -> the robot gets a mix of both commands)
                self.stop_count += 1
                if self.stop_count > int(1.0 / self.dt):
                    return
            self.pub.publish(cmd)

    rclpy.init()
    node = TrackerNode()
    try:
        if node.plot:
            # ROS runs in a background thread, the plot window in the main thread
            running = [True]
            th = threading.Thread(target=lambda: _spin_until(node, running), daemon=True)
            th.start()
            run_live_plot(node.hist, running)   # returns when the window is closed
            running[0] = False
            th.join(timeout=1.0)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            node.pub.publish(Twist())   # stop the robot
        node.log_file.close()
        node.destroy_node()
        rclpy.shutdown()


def _spin_until(node, running):
    import rclpy
    while running[0] and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)


def run_sim(hist, running, turbulence=True, start_off_path=True, seed=-1, speed=1.0,
            laps=1.5, dt=0.02, radius=0.8, omega=0.15, log_file="tracking_sim_log.csv",
            recovery_enter=0.05, turb_lin=0.02, turb_ang=0.10, start_min=0.05, start_max=0.15,
            wind=0.0, wind_dir=90.0, wind_gust=0.5, wind_yaw=0.05, wind_start=20.0,
            wind_duration=20.0, pose_source="odom"):
    """Simulated robot for the live monitor, no ROS needed. Runs the same code as the
    ROS node (lap_circle + TrackingPipeline + Turbulence) on a unicycle.

    Two poses are simulated: the TRUE pose (what really happens, plotted and logged as
    x, y, theta) and the pose the controller is given (x_meas, y_meas, theta_meas):
      pose_source="odom":  wheel odometry - does NOT see the wind drift (real TurtleBot
                           with /odom only)
      pose_source="slam":  odometry corrected by a simulated SLAM (5 Hz, 0.2 s late,
                           1 cm noise), like pose_source:=slam on the robot
      pose_source="true":  perfect position (e.g. motion capture)
    speed = how many times faster than real time (0 = as fast as possible).
    Returns the seed used."""
    import time
    seed = seed if seed >= 0 else random.randrange(10000)
    ref, start, lap = lap_circle(radius, omega, start_off_path, random.Random(f"start-{seed}"),
                                 start_min, start_max)
    if start is None:
        X, Y, dX, dY, _, _ = ref(0.0)
        start = (X, Y, math.atan2(dY, dX))
    turb = Turbulence(lin=turb_lin, ang=turb_ang, dt=dt, seed=seed, enabled=turbulence)
    wnd = Wind(speed=wind, direction_deg=wind_dir, gust=wind_gust, yaw=wind_yaw, dt=dt,
               seed=seed, start_time=wind_start, duration=wind_duration)
    hist.label = f"SIM  pose: {pose_source}   {turb.describe()}   {wnd.describe()}"
    true = odom = start                         # the plot is in the circle's own frame
    corr = MapOdomCorrection(1.0, 0.10, 0.20)
    corr.set(0.0, 0.0, 0.0)
    slam_rng, past = random.Random(f"slam-{seed}"), []
    pipe = TrackingPipeline(ref, start, NlesoNtsmc.ROBOT_TUNING, recovery=True,
                            delay_comp=0.0, dt=dt, start_local=start,
                            recovery_enter=recovery_enter)
    print(f"seed {seed}, start {math.hypot(start[0], start[1]) - radius:+.2f} m from the circle, "
          f"pose: {pose_source}, {turb.describe()}, {wnd.describe()}, "
          f"recovery above {recovery_enter*100:.0f} cm")
    duration = laps * lap
    hist.ref_full = [pipe.frame.to_world(*ref(k * 0.1)[:2]) for k in range(int(duration / 0.1) + 2)]
    log = open(log_file, "w", newline="")
    writer = csv.writer(log)
    writer.writerow(CSV_HEADER)
    print(f"CSV logging to {os.path.abspath(log_file)}")
    t0 = time.time()
    for i in range(int(round(duration / dt))):
        if not running[0]:
            break
        t = i * dt
        # the pose the controller gets
        if pose_source == "true":
            meas = true
        elif pose_source == "slam":
            past.append((t, compose(true, inverse(odom))))       # true map->odom
            if i % 10 == 0:                                       # 5 Hz, 0.2 s late
                _, T = next(p for p in past if p[0] >= t - 0.2 - 1e-9)
                corr.set(T[0] + slam_rng.gauss(0, 0.01), T[1] + slam_rng.gauss(0, 0.01),
                         T[2] + slam_rng.gauss(0, 0.005), t)
                past = [p for p in past if p[0] >= t - 1.0]
            meas = corr.apply(odom, t)
        else:
            meas = odom
        v, w, d = pipe.command(t, meas)
        va, wa = turb.velocity(v, w, t)           # what the wheels do
        wx, wy, wz = wnd.drift(t, true[2])        # what the wind adds (wheels don't see it)
        d["path_err"] = pipe.path_error(true)
        hist.add(t, *true, d["xr_now"], d["yr_now"], v, w, va, wa, d["mode"], d["path_err"])
        writer.writerow(csv_row(t, true, d["xr_now"], d["yr_now"], v, w, va, wa, va, wa, d,
                                meas=meas, wind=(wx, wy)))
        x, y, th = true
        true = (x + dt * (va * math.cos(th) + wx), y + dt * (va * math.sin(th) + wy),
                wrap(th + dt * (wa + wz)))
        x, y, th = odom
        odom = (x + dt * va * math.cos(th), y + dt * va * math.sin(th), wrap(th + dt * wa))
        if speed > 0:
            time.sleep(max(0.0, t0 + (i + 1) * dt / speed - time.time()))
    log.close()
    if running[0]:
        summary = lap_summary(hist)
        hist.label += "\n" + summary
        print(f"lap done (seed {seed}): {summary}")
    return seed


def sim_main(turbulence, start_off_path, seed, speed, log_file="tracking_sim_log.csv", **kw):
    import threading
    hist, running = History(), [True]
    th = threading.Thread(target=run_sim, daemon=True,
                          args=(hist, running, turbulence, start_off_path, seed, speed),
                          kwargs=dict(log_file=log_file, **kw))
    th.start()
    run_live_plot(hist, running, save_path="tracking_sim.png")
    running[0] = False
    th.join(timeout=1.0)


def slip_scenario(source, seed=0, T=70.0, slip=(0.0, 0.15), t_slip=20.0, dt=0.02,
                  slam_period=0.2, slam_lag=0.2, slam_noise=0.01, slam_tau=2.0):
    """Robot is displaced at t_slip without the wheels turning (gust / slide / lift).
    source='odom': controller sees wheel odometry only.
    source='slam': odometry corrected by a simulated SLAM map->odom (5 Hz, 0.2 s
    late, 1 cm noise). Returns the RMS of the TRUE position error over the last 20 s, in cm."""
    import random
    rnd = random.Random(seed)
    ref = CircleRef(0.8, 0.2, cx=0.0, cy=0.0)
    true = (0.3, -0.2, 0.4)          # arbitrary start pose in the map
    odom = (0.0, 0.0, 0.0)           # odometry starts at its own origin
    corr = MapOdomCorrection(slam_tau)
    T0 = compose(true, inverse(odom))   # map->odom before anything slips
    corr.set(*T0)
    past = []                        # (t, true map->odom) for the SLAM lag
    pipe = None
    sq, n = 0.0, 0
    for i in range(int(T / dt)):
        t = i * dt
        if i == int(t_slip / dt):    # displacement odometry does not register
            true = (true[0] + slip[0], true[1] + slip[1], true[2])
        past.append((t, compose(true, inverse(odom))))
        if source == "slam" and i % int(slam_period / dt) == 0:
            tl, T_mo = next(p for p in past if p[0] >= t - slam_lag - 1e-9)
            corr.set(T_mo[0] + rnd.gauss(0, slam_noise), T_mo[1] + rnd.gauss(0, slam_noise),
                     T_mo[2] + rnd.gauss(0, slam_noise / 2), t)
            past = [p for p in past if p[0] >= t - 1.0]
        pose = corr.apply(odom, t) if source == "slam" else odom
        if pipe is None:
            pipe = TrackingPipeline(ref, pose, NlesoNtsmc.ROBOT_TUNING, recovery=True,
                                    delay_comp=0.0, dt=dt)
            start_frame = pipe.frame
        v, w, _ = pipe.command(t, pose)
        if t >= T - 20.0:   # true error: reference in the frame the path was anchored to
            xr, yr = start_frame.to_world(*ref(t)[:2])
            if source == "odom":   # anchored in the odom frame: put it in the map
                xr, yr, _ = compose(T0, (xr, yr, 0.0))
            sq += (true[0] - xr) ** 2 + (true[1] - yr) ** 2
            n += 1
        step = (dt * v, 0.0, dt * w)      # body-frame motion (small step)
        true = compose(true, step)
        odom = compose(odom, step)
    return math.sqrt(sq / n) * 100


def selftest():
    """Checks the corrected formulas numerically. No ROS needed."""
    import random
    ok = True

    def check(name, cond, detail=""):
        nonlocal ok
        ok &= bool(cond)
        print(f"  [{'PASS' if cond else 'FAIL'}] {name} {detail}")

    print("Corrected formulas:")
    # [E1] the corrected v delivers exactly the requested v2* to the plant:
    #      plant: d(e4)/dt = w*v2 + z2*w_dot + f2,  v2 = v - z3*w
    worst = 0.0
    for _ in range(1000):
        w = random.choice([-1, 1]) * random.uniform(0.06, 2.0)
        z2, z3, dw, v2s = (random.uniform(-2, 2) for _ in range(4))
        v, _ = velocity_from_chained(v2s, w, z2, z3, dw)
        delivered = w * (v - z3 * w) + z2 * dw
        worst = max(worst, abs(delivered - v2s))
    check("[E1] corrected v delivers the requested v2*", worst < 1e-9, f"(max error {worst:.1e})")
    w, z2, z3, dw, v2s = 0.2, 0.0, 0.8, 0.0, 0.05
    vp = velocity_printed_in_paper(v2s, w, z2, z3, dw)
    delivered = w * (vp - z3 * w) + z2 * dw
    check("[E1] printed formula does NOT (w=0.2, v2*=0.05)", abs(delivered - v2s) > 1e-3,
          f"(delivers {delivered:.3f} instead of {v2s:.3f}, 1/w = 5x too little)")

    # [E7] sliding time against numerical integration of e3_dot = -beta^(q/p) e3^(q/p)
    beta, p, q, e0 = 5.0, 103, 101, 0.5
    e, t, h = e0, 0.0, 1e-5
    while e > 0:
        e -= h * beta ** (q / p) * e ** (q / p)
        t += h
    ts = sliding_time(e0, beta, p, q)
    check("[E7] t_s formula matches integration", abs(ts - t) < 0.01, f"({ts:.3f} s vs {t:.3f} s)")

    # [E6] e1 bound: at |e1| = bound, k12 - M1 |e1|^-alpha = 0
    M1, k12, al = 0.02, 0.05, 0.9
    b = e1_invariant_bound(M1, k12, al)
    check("[E6] e1 bound solves k12 = M1 |e1|^-alpha", abs(k12 - M1 * b ** (-al)) < 1e-12, f"(|e1| = {b:.4f})")

    print("Closed loop (paper's circle, 15 cm push at 20 s, ideal robot):")
    for printed in (False, True):
        c = NlesoNtsmc(dict(NlesoNtsmc.PAPER_TUNING, boundary_layer=0.02, printed_v_formula=printed))
        ref = CircleRef(0.8, 0.2, cx=0.0, cy=0.0)
        X, Y, th, dt = 0.0, -0.8, 0.0, 0.02
        for i in range(int(70 / dt)):
            if i == int(20 / dt):
                Y += 0.15
            v, w, d = c.step(X, Y, th, ref(i * dt), dt)
            X += dt * v * math.cos(th); Y += dt * v * math.sin(th); th += dt * w
        err = math.hypot(d["ex"], d["ey"]) * 100
        name = "printed (paper)" if printed else "corrected"
        if printed:
            check(f"{name:16s} fails to return after the push", err > 10, f"(error at 70 s: {err:.1f} cm)")
        else:
            check(f"{name:16s} returns to the path", err < 1, f"(error at 70 s: {err:.2f} cm)")

    print("Slip the encoders cannot see (robot slid 15 cm at 20 s, wheels did not turn;\n"
          "SLAM simulated at 5 Hz, 0.2 s late, 1 cm noise):")
    for source in ("odom", "slam"):
        err = slip_scenario(source, seed=1)
        if source == "odom":
            check("odometry only stays off the path", err > 10, f"(true RMS error, last 20 s: {err:.1f} cm)")
        else:
            check("SLAM-corrected returns to the path", err < 3, f"(true RMS error, last 20 s: {err:.1f} cm)")
    print("ALL PASSED" if ok else "SOME CHECKS FAILED")
    return ok


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv:
        sys.exit(0 if selftest() else 1)
    if "--sim" in sys.argv:
        def opt(name, default):
            return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else default
        sim_main(turbulence="--no-turbulence" not in sys.argv,
                 start_off_path="--on-path" not in sys.argv,
                 seed=int(opt("--seed", "-1")), speed=float(opt("--speed", "1")),
                 log_file=opt("--log", "tracking_sim_log.csv"),
                 recovery_enter=float(opt("--recovery-enter", "0.05")),
                 turb_lin=float(opt("--turb-lin", "0.02")),
                 turb_ang=float(opt("--turb-ang", "0.10")),
                 start_min=float(opt("--start-dist", opt("--start-min", "0.05"))),
                 start_max=float(opt("--start-dist", opt("--start-max", "0.15"))),
                 wind=float(opt("--wind", "0")),
                 wind_dir=float(opt("--wind-dir", "90")),
                 wind_gust=float(opt("--wind-gust", "0.5")),
                 wind_yaw=float(opt("--wind-yaw", "0.05")),
                 wind_start=float(opt("--wind-start", "20")),
                 wind_duration=float(opt("--wind-duration", "20")),
                 pose_source=opt("--pose", "odom"))
        sys.exit(0)
    main()
