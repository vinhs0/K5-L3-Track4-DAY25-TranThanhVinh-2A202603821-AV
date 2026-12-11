"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = (float(q) for q in state[:4])
    lr = wheelbase / 2.0
    beta = math.atan(lr / wheelbase * math.tan(steer))
    return np.array([x + v * math.cos(yaw + beta) * dt,
                     y + v * math.sin(yaw + beta) * dt,
                     yaw + v / lr * math.sin(beta) * dt,
                     max(0.0, v + accel * dt)])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    if abs(steer) < 1e-12:
        return math.inf
    return wheelbase / math.tan(steer)
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    b = np.asarray(blocked, bool)
    H, W = b.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    if b[start] or b[goal]:
        return None
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    h = lambda r, c: math.hypot(r - goal[0], c - goal[1])
    g_cost = {start: 0.0}
    parent = {}
    closed = set()
    pq = [(h(*start), 0.0, start)]
    while pq:
        _, g, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1]
        closed.add(cur)
        r, c = cur
        for dr, dc, w in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < H and 0 <= nc < W) or b[nr, nc]:
                continue
            if dr and dc and (b[r, nc] or b[nr, c]):   # no corner cutting
                continue
            ng = g + w
            if ng < g_cost.get((nr, nc), math.inf):
                g_cost[(nr, nc)] = ng
                parent[(nr, nc)] = cur
                heapq.heappush(pq, (ng + h(nr, nc), ng, (nr, nc)))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    grid = np.asarray(env.grid, bool)
    cell = env.cell
    sr, sc = env.cell_of(env.start[0], env.start[1])
    gr, gc = env.cell_of(env.goal[0], env.goal[1])

    def clear(a, b):
        d = b - a
        ln = float(np.hypot(*d))
        if ln < 1e-9:
            return True
        hd = math.atan2(d[1], d[0])
        nrm = np.array([-math.sin(hd), math.cos(hd)])
        for u in np.append(np.arange(0.0, ln, 0.25), ln):
            p = a + d * (u / ln)
            for off in (0.0, margin, -margin):
                q = p + nrm * off
                if not env.pose_free(q[0], q[1], hd):
                    return False
        return True

    def build(m, extra):
        blocked = inflate(grid, m) | extra
        blocked[sr, sc] = False
        blocked[gr, gc] = False
        cells = astar(blocked, (sr, sc), (gr, gc))
        if cells is None:
            return None
        pts = np.array([[(c + 0.5) * cell, (r + 0.5) * cell] for r, c in cells], float)
        pts[0] = env.start[:2]
        pts[-1] = env.goal[:2]
        keep, i = [pts[0]], 0
        while i < len(pts) - 1:             # drop waypoints while the straight shortcut stays clear
            j = len(pts) - 1
            while j > i + 1 and not clear(pts[i], pts[j]):
                j -= 1
            keep.append(pts[j])
            i = j
        path = fillet(np.array(keep), radius, lambda x, y, h: env.pose_free(x, y, h))
        return resample(path, spacing)

    first = None
    rr, cc = np.mgrid[0:grid.shape[0], 0:grid.shape[1]]
    for m in range(int(margin_cells) + 1, -1, -1):   # thickest margin first, thinner if no path or no drivable path
        extra = np.zeros_like(grid)
        for _ in range(8):                           # replan around the spot where a test drive hit something
            cand = build(m, extra)
            if cand is None:
                break
            if first is None:
                first = cand
            chk = env.check_path(cand)
            run = env.follow(cand)
            if chk["valid"] and chk["curvature_ok"] and run["reached"] and not run["collision"]:
                return cand
            x, y = run["traj"][-1][:2]
            r0, c0 = env.cell_of(x, y)
            near = grid & ((rr - r0) ** 2 + (cc - c0) ** 2 <= 3.5 ** 2)   # obstacles the car touched: keep further away
            extra |= inflate(near, m + 2)
    return first
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    T = float(T)
    c0, c1, c2 = d0, d_dot0, 0.0
    # d(T) = d1, d'(T) = 0, d''(T) = 0 give a 3x3 linear system for c3, c4, c5
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    rhs = np.array([d1 - (c0 + c1 * T + c2 * T ** 2), -(c1 + 2 * c2 * T), -2 * c2])
    c3, c4, c5 = np.linalg.solve(A, rhs)
    coeffs = np.array([c0, c1, c2, c3, c4, c5], float)
    n = int(round(T / dt))
    t = np.append(np.arange(n) * dt, T) if abs(n * dt - T) > 1e-9 else np.arange(n + 1) * dt
    d = np.polynomial.polynomial.polyval(t, coeffs)
    jerk = 6 * c3 + 24 * c4 * t + 60 * c5 * t ** 2
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    return {"t": t, "s": s, "d": d, "xy": np.stack([x, y], axis=1), "jerk_cost": float(np.sum(jerk ** 2) * dt),
            "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(float(D))
    if D < 1e-9:
        return 0.0
    t_acc = math.sqrt(10.0 / math.sqrt(3.0) * D / a_lat_max)    # from a_peak = 10 D / (sqrt(3) T^2)
    t_jerk = (60.0 * D / j_lat_max) ** (1.0 / 3.0)               # from j_peak = 60 D / T^3
    return max(t_acc, t_jerk)
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = max(-i_limit, min(i_limit, integral + err * dt))   # anti wind-up: clamp the integral itself
    deriv = 0.0 if prev is None else (err - prev) / dt            # 0 on the first call: no derivative kick
    u = kp * err + ki * integral + kd * deriv
    return max(-limit, min(limit, u)), (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    dx, dy = float(target[0]) - x, float(target[1]) - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy      # target in the car frame
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    l2 = lx * lx + ly * ly
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = (float(q) for q in pose[:3])
    fx, fy = x + 0.5 * wheelbase * math.cos(yaw), y + 0.5 * wheelbase * math.sin(yaw)   # front axle
    p = np.asarray(path_xy, float)
    i = int(np.argmin((p[:, 0] - fx) ** 2 + (p[:, 1] - fy) ** 2))
    yp = float(path_yaw[i])
    e = -(fx - p[i, 0]) * math.sin(yp) + (fy - p[i, 1]) * math.cos(yp)   # > 0 when the axle is left of the path
    return _wrap(yp - yaw) + math.atan2(-k * e, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        dt = 0.05
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        if self.lane_d is None:                                   # remember the lane we start in
            self.lane_d = float(self.road.lane_d(self.road.lane_index(d)))
        L = WHEELBASE
        if self.law == "stanley":
            ss = s + np.arange(-5.0, 45.0, 0.5)                   # centre of our lane around the car
            px, py, pyaw = self.road.to_xy(ss, self.lane_d)
            steer = stanley((x, y, yaw), max(v, 0.5), np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:
                s_f = s + 0.5 * L
                kap = float(self.road.curvature_at(s_f))
                steer += math.atan(L * kap / (1.0 - kap * self.lane_d))
        else:
            ld = max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = self.road.to_xy(s + ld, self.lane_d)
            steer = pure_pursuit((x, y, yaw), (float(tx), float(ty)))
        v_ref = curve_speed(self.road, s, self.v_set)
        u, self.pid = pid_step(self.pid, v_ref - v, dt, self.kp_v, self.ki_v, limit=2.0, i_limit=5.0)
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), float(u)
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        self.accel_alpha = float(scaffold_kw.pop("accel_alpha", 0.15))   # smoothing of the acceleration command
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.src = None        # lane we are leaving during a lane change
        self.accel = 0.0
        self.accel_out = 0.0   # filtered acceleration actually commanded
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        p = self.plan
        if p is not None:
            tau = t - p["t0"]
            if tau < p["T"]:
                return float(np.polynomial.polynomial.polyval(tau, p["coeffs"]))
            return float(self.road.lane_d(self.target))     # plan finished: sit on the lane centre
        return float(lane_d)
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        t, dt = obs["t"], 0.05
        road = self.road
        dpsi = _wrap(float(obs["ego"][2]) - float(self.road.at(s)[2]))   # heading vs the interpolated road yaw
        if self.target is None:                               # first call: the lane we start in
            self.target = int(road.lane_index(d))
        if self.plan is not None and t - self.plan["t0"] >= self.plan["T"]:
            self.plan = None
            self.cooldown = max(self.cooldown, 2.0)
        self.cooldown = max(0.0, self.cooldown - dt)
        if self.plan is not None or self.cooldown > 0.0:
            return
        cur_d = float(road.lane_d(self.target))
        new = None
        if self.blocked_ahead(cur_d, s, v, acts):             # a slower car blocks us: pick the best safe neighbour lane
            best = -1.0
            for lane in (self.target - 1, self.target + 1):
                if not 0 <= lane < road.lanes or not self.lane_is_safe(lane, s, d, v, acts):
                    continue
                lead = self.lead_gap(float(road.lane_d(lane)), s, acts)
                free_speed = 99.0 if lead is None else lead[1]    # speed we could keep behind the car ahead
                lead_now = self.lead_gap(cur_d, s, acts)
                if free_speed > lead_now[1] + 1.0 and free_speed > best:
                    best, new = free_speed, lane
        elif self.target > 0:                                  # right lane free again: keep right
            right = self.target - 1
            lead = self.lead_gap(float(road.lane_d(right)), s, acts)
            if (lead is None or (lead[0] > 60.0 and lead[1] > v - 1.0)) and self.lane_is_safe(right, s, d, v, acts):
                new = right
        if new is None:
            return
        d1 = float(road.lane_d(new))
        T = max(self.t_lc, min_duration(d1 - d, 2.0, 4.0))
        self.plan = quintic_lane_change(road, s, d, v * math.sin(dpsi), d1, v, T)
        self.plan["t0"], self.plan["T"] = t, T
        self.src, self.target = self.target, new
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        dt = 0.05
        t = obs["t"]
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d, _ = (float(q) for q in obs["frenet"])
        road = self.road
        dpsi = _wrap(yaw - float(road.at(s)[2]))   # the frenet d_psi uses the nearest 1 m sample: jumps in a bend
        acts = self.perceive(obs)
        self._decide(obs, s, d, v, acts)
        lane_d = float(road.lane_d(self.target))
        # lateral reference and its slope (path heading relative to the road)
        d_ref = self._d_ref(t, lane_d)
        if self.plan is not None and t - self.plan["t0"] < self.plan["T"]:
            c = self.plan["coeffs"]
            tau = t - self.plan["t0"]
            d_dot = float(np.polynomial.polynomial.polyval(tau, np.polynomial.polynomial.polyder(c)))
        else:
            d_dot = 0.0
        # Stanley on the planned d, measured at the front axle, plus curvature feed-forward
        d_front = d + 0.5 * WHEELBASE * math.sin(dpsi)
        e = d_front - d_ref
        psi_ref = math.atan2(d_dot, max(v, 1.0))
        kap = float(road.curvature_at(s + 0.5 * WHEELBASE))
        steer = (psi_ref - dpsi) + math.atan2(-self.k_lat * e, v + self.k_soft) + math.atan(WHEELBASE * kap / (1.0 - kap * d_ref))
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        lanes = [lane_d] + ([float(road.lane_d(self.src))] if self.plan is not None else [])
        self.accel = self.speed_command(s, d, v, lanes, acts, self.accel, dt)
        # the perceived lead car is noisy: a first-order filter keeps its jitter out of the jerk
        self.accel_out += self.accel_alpha * (self.accel - self.accel_out)
        return steer, float(self.accel_out), {"target_lane": self.target, "d_ref": d_ref}
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
