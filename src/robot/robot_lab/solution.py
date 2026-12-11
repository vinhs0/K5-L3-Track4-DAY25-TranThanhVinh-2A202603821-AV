"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = float(q[0]), float(q[1])
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = x * x + y * y
    c2 = (r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if c2 > 1.0 + 1e-12 or c2 < -1.0 - 1e-12:
        return None
    c2 = min(1.0, max(-1.0, c2))
    s2 = math.sqrt(max(0.0, 1.0 - c2 * c2))
    q2 = -math.atan2(s2, c2) if elbow_up else math.atan2(s2, c2)
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([float(wrap(q1)), float(wrap(q2))])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    if radius <= 0:
        return occ.copy()
    r = int(math.floor(radius / res + 1e-9))
    out = occ.copy()
    nx, ny = occ.shape
    ii, jj = np.nonzero(occ)
    if len(ii) == 0:
        return out
    for di in range(-r, r + 1):
        for dj in range(-r, r + 1):
            if (di * res) ** 2 + (dj * res) ** 2 <= radius * radius + 1e-12:
                a, b = ii + di, jj + dj
                ok = (a >= 0) & (a < nx) & (b >= 0) & (b < ny)
                out[a[ok], b[ok]] = True
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    ranges = np.asarray(ranges, float)
    angles = np.asarray(angles, float)
    sel = ranges < max_range
    if sel.any():
        a = angles[sel] + pose[2]
        px = pose[0] + ranges[sel] * np.cos(a)
        py = pose[1] + ranges[sel] * np.sin(a)
        i = np.floor((px - spec.x0) / spec.res).astype(int)
        j = np.floor((py - spec.y0) / spec.res).astype(int)
        ok = (i >= 0) & (i < spec.nx) & (j >= 0) & (j < spec.ny)
        hits[i[ok], j[ok]] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, bool)
    nx, ny = occ.shape
    start, goal = (int(start[0]), int(start[1])), (int(goal[0]), int(goal[1]))
    for c in (start, goal):
        if not (0 <= c[0] < nx and 0 <= c[1] < ny) or occ[c]:
            return None, 0
    sq2 = math.sqrt(2.0)

    def h(c):
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (sq2 - 1.0) * min(dx, dy)

    g = {start: 0.0}
    parent = {}
    closed = set()
    heap = [(h(start), 0, start)]
    n_exp, tie = 0, 0
    while heap:
        _, _, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        n_exp += 1
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1], n_exp
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                n = (cur[0] + di, cur[1] + dj)
                if not (0 <= n[0] < nx and 0 <= n[1] < ny) or occ[n] or n in closed:
                    continue
                if di != 0 and dj != 0 and (occ[cur[0] + di, cur[1]] or occ[cur[0], cur[1] + dj]):
                    continue
                ng = g[cur] + (sq2 if di != 0 and dj != 0 else 1.0)
                if ng < g.get(n, math.inf):
                    g[n] = ng
                    parent[n] = cur
                    tie += 1
                    heapq.heappush(heap, (ng + h(n), tie, n))
    return None, n_exp
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start = np.asarray(start, float)[:2]
    goal = np.asarray(goal, float)[:2]
    xmin, ymin, xmax, ymax = bounds
    pts = [start]
    parent = [-1]
    cost = [0.0]
    best, best_cost, first_iter = None, math.inf, None   # best = index of node that connects to goal

    for it in range(n_iter):
        if rng.random() < goal_bias:
            sample = goal
        else:
            sample = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        P = np.asarray(pts)
        d = np.linalg.norm(P - sample, axis=1)
        k = int(np.argmin(d))
        near = P[k]
        dist = d[k]
        if dist < 1e-9:
            continue
        new = near + (sample - near) * (min(step, dist) / dist)
        if not is_free(near, new):
            continue
        dn = np.linalg.norm(P - new, axis=1)
        nbrs = np.flatnonzero(dn <= radius)
        # choose parent
        bp, bc = k, cost[k] + float(np.linalg.norm(new - near))
        for j in nbrs:
            c = cost[j] + float(dn[j])
            if c < bc and is_free(P[j], new):
                bp, bc = int(j), c
        pts.append(new)
        parent.append(bp)
        cost.append(bc)
        ni = len(pts) - 1
        # rewire
        for j in nbrs:
            j = int(j)
            if j == bp:
                continue
            c = bc + float(dn[j])
            if c < cost[j] - 1e-12 and is_free(new, P[j]):
                delta = c - cost[j]
                parent[j] = ni
                cost[j] = c
                # propagate the cost change to descendants
                stack = [j]
                while stack:
                    u = stack.pop()
                    for v in range(len(pts)):
                        if parent[v] == u and v != ni:
                            cost[v] += delta
                            stack.append(v)
        # goal connection
        dg = float(np.linalg.norm(new - goal))
        if dg <= goal_tol and is_free(new, goal):
            if first_iter is None:
                first_iter = it
        # (re)evaluate the best goal-connecting node among all nodes near the goal
    Pn = np.asarray(pts)
    dgoal = np.linalg.norm(Pn - goal, axis=1)
    for j in np.flatnonzero(dgoal <= goal_tol):
        c = cost[j] + float(dgoal[j])
        if c < best_cost and is_free(Pn[j], goal):
            best, best_cost = int(j), c
    if best is None:
        return None, {"n_nodes": len(pts), "cost": math.inf, "first_iter": first_iter}
    chain = []
    u = best
    while u != -1:
        chain.append(pts[u])
        u = parent[u]
    path = np.array(chain[::-1] + [goal])
    if np.linalg.norm(path[-1] - path[-2]) < 1e-12 and len(path) > 2:
        path = path[:-1]
    path[-1] = goal
    cost_path = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": len(pts), "cost": cost_path, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = [np.asarray(q, float) for q in path]
    for _ in range(n_iter):
        if len(p) <= 2:
            break
        i, j = sorted(rng.choice(len(p), size=2, replace=False))
        if j - i < 2:
            continue
        if is_free(p[i], p[j]):
            p = p[:i + 1] + p[j:]
    return np.array(p)
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b - a, c - b, a - c
    cross = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]        # 2 * signed area
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.where(den > 1e-12, 2.0 * cross / np.maximum(den, 1e-12), 0.0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    path = np.asarray(path, float)
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    p = np.array([x, y])
    n = len(path)
    idx = int(min(max(idx, 0), n - 1))
    # closest point, searching forward over at most 2*lookahead metres of path
    seg = np.linalg.norm(np.diff(path[idx:], axis=0), axis=1)
    arc = np.r_[0.0, np.cumsum(seg)]
    end = idx + int(np.searchsorted(arc, 2.0 * lookahead, side="right"))
    end = min(end, n)
    win = path[idx:end]
    idx = idx + int(np.argmin(np.linalg.norm(win - p, axis=1)))
    # target: first point at least lookahead away, from idx forward
    d = np.linalg.norm(path[idx:] - p, axis=1)
    far = np.flatnonzero(d >= lookahead)
    t = idx + (int(far[0]) if len(far) else len(d) - 1)
    target = path[t].copy()
    alpha = float(wrap(math.atan2(target[1] - y, target[0] - x) - yaw))
    if abs(alpha) > math.pi / 2:
        return 0.0, w_max * (1.0 if alpha >= 0 else -1.0), idx, target
    L = max(float(np.linalg.norm(target - p)), 1e-9)
    v = v_ref
    w = 2.0 * v * math.sin(alpha) / L
    if abs(w) > w_max:
        v = v * w_max / abs(w)
        w = w_max * (1.0 if w > 0 else -1.0)
    return float(v), float(w), idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    path = resample(path, 0.05)
    start = world.start if start_pose is None else start_pose
    state = np.array([start[0], start[1], start[2], 0.0, 0.0], float)
    traj = [state.copy()]
    goal = path[-1]
    idx = 0
    status = "timeout"
    n_steps = int(round(max_time / DT))
    for _ in range(n_steps):
        dist = float(np.linalg.norm(state[:2] - goal))
        if dist <= goal_tol:
            status = "goal"
            break
        vr = v_ref
        if dist < lookahead:
            vr = max(v_ref * dist / lookahead, 0.1)
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, vr)
        state = unicycle_step(state, v, w, DT)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
            break
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
