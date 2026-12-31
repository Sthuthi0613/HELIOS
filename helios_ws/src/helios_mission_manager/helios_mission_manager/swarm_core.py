"""swarm_core.py - the ROS-free "brain" of one HELIOS swarm robot.

Everything a robot decides lives here, so it can be tested without Gazebo
(see tools/sim_test.py).  swarm_node.py is only a thin ROS wrapper around it.

What one robot does
  1. MAP      builds an occupancy grid from its own LiDAR (true pose from Gazebo)
  2. SHARE    broadcasts heartbeats, events and its local map to the other robots
  3. EXPLORE  picks a frontier (edge of the known map) that no peer has claimed,
              plans a path with Dijkstra and drives it
  4. DEAD END tells peers when a branch has nothing left, so they do not follow
  5. PEOPLE   a simulated life-sign sensor finds miners (needs line of sight)
  6. LOSS     a peer that stays silent is declared LOST; the nearest robot goes
              to its last known position, and its unfinished work is taken over
"""
import heapq
import math

import numpy as np

# ---------------------------------------------------------------- grid ----
RES = 0.25            # metres per cell
ORIGIN = -11.5        # world coordinate of the grid's lower-left corner
N = 92                # 92 * 0.25 = 23 m  (maze is 22.5 m wide)
LIMIT = 11.25         # outer edge of the maze; everything beyond is "outside"
ENTRANCE = (0.0, -10.5)

_c = ORIGIN + (np.arange(N) + 0.5) * RES
OUTSIDE = (np.abs(_c)[None, :] > LIMIT) | (np.abs(_c)[:, None] > LIMIT)


def w2c(x, y):
    return int(math.floor((x - ORIGIN) / RES)), int(math.floor((y - ORIGIN) / RES))


def c2w(ix, iy):
    return ORIGIN + (ix + 0.5) * RES, ORIGIN + (iy + 0.5) * RES


def inside(ix, iy):
    return 0 <= ix < N and 0 <= iy < N


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _shift(a, dy, dx):
    return np.roll(np.roll(a, dy, axis=0), dx, axis=1)


def dilate(mask, r):
    out = mask.copy()
    rr = int(math.ceil(r))
    for dy in range(-rr, rr + 1):
        for dx in range(-rr, rr + 1):
            if (dx or dy) and dx * dx + dy * dy <= r * r + 1e-6:
                out |= _shift(mask, dy, dx)
    return out


# ------------------------------------------------------------- mapping ----
class OccMap:
    """Log-odds occupancy grid filled from LiDAR scans."""

    def __init__(self):
        self.L = np.zeros((N, N), np.float32)
        self.seen = np.zeros((N, N), bool)
        self._steps = np.arange(0.0, 12.5, RES * 0.5)

    def integrate(self, x, y, yaw, ranges, amin, ainc, rmin, rmax, ignore=()):
        r = np.asarray(ranges, dtype=np.float64)
        n = r.size
        ang = yaw + amin + ainc * np.arange(n)
        finite = np.isfinite(r)
        hit = finite & (r >= rmin) & (r < rmax - 0.05)
        reach = np.where(finite, np.clip(r, rmin, rmax), rmax)
        cs, sn = np.cos(ang), np.sin(ang)
        steps = self._steps
        mask = steps[:, None] < (reach[None, :] - 0.15)
        X = x + steps[:, None] * cs[None, :]
        Y = y + steps[:, None] * sn[None, :]
        ix = np.floor((X - ORIGIN) / RES).astype(int)
        iy = np.floor((Y - ORIGIN) / RES).astype(int)
        ok = mask & (ix >= 0) & (ix < N) & (iy >= 0) & (iy < N)
        idx = np.unique(iy[ok] * N + ix[ok])
        fl, fs = self.L.reshape(-1), self.seen.reshape(-1)
        fl[idx] = np.maximum(fl[idx] - 0.4, -2.5)
        fs[idx] = True
        if hit.any():
            d = r[hit] + 0.06                      # push the hit inside the obstacle cell
            hx = x + d * cs[hit]
            hy = y + d * sn[hit]
            good = np.ones(hx.size, bool)
            for (px, py) in ignore:                # do not map other robots as walls
                good &= np.hypot(hx - px, hy - py) > 0.85
            hix = np.floor((hx - ORIGIN) / RES).astype(int)
            hiy = np.floor((hy - ORIGIN) / RES).astype(int)
            good &= (hix >= 0) & (hix < N) & (hiy >= 0) & (hiy < N)
            hidx = np.unique(hiy[good] * N + hix[good])
            fl[hidx] = np.minimum(fl[hidx] + 0.9, 3.0)
            fs[hidx] = True

    def state(self):
        """int8 grid: -1 unknown, 0 free, 100 occupied."""
        s = np.full((N, N), -1, np.int8)
        s[self.seen & (self.L < -0.3)] = 0
        s[self.seen & (self.L > 0.6)] = 100
        return s


def merge_states(states):
    free = np.zeros((N, N), bool)
    occ = np.zeros((N, N), bool)
    for s in states:
        free |= (s == 0)
        occ |= (s == 100)
    out = np.full((N, N), -1, np.int8)
    out[free] = 0
    out[occ] = 100          # occupied wins
    out[OUTSIDE] = 100
    return out


# ------------------------------------------------------------ planning ----
def build_costmap(state, inflate=2):
    occ = state == 100
    blocked = dilate(occ, inflate)
    near = dilate(occ, 3.0) & ~blocked
    trav = (state == 0) & ~blocked
    return trav, near


_NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]


def nearest_cell(mask, cell, radius):
    cx, cy = cell
    best, bd = None, 1e9
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            x, y = cx + dx, cy + dy
            if inside(x, y) and mask[y, x] and dx * dx + dy * dy < bd:
                best, bd = (x, y), dx * dx + dy * dy
    return best


def dijkstra(trav, near, start):
    T = trav.tolist()
    NR = near.tolist()
    inf = float('inf')
    D = [[inf] * N for _ in range(N)]
    P = [[-1] * N for _ in range(N)]
    sx, sy = start
    D[sy][sx] = 0.0
    pq = [(0.0, sx, sy)]
    while pq:
        d, x, y = heapq.heappop(pq)
        if d > D[y][x]:
            continue
        for dx, dy, c in _NB:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < N and 0 <= ny < N) or not T[ny][nx]:
                continue
            if dx and dy and not (T[y][nx] and T[ny][x]):
                continue                      # no corner cutting
            nd = d + c * (1.8 if NR[ny][nx] else 1.0)   # prefer the corridor centre
            if nd < D[ny][nx]:
                D[ny][nx] = nd
                P[ny][nx] = y * N + x
                heapq.heappush(pq, (nd, nx, ny))
    return np.array(D), np.array(P)


def extract_path(P, start, goal):
    path = []
    x, y = goal
    for _ in range(N * N):
        path.append((x, y))
        if (x, y) == tuple(start):
            path.reverse()
            return path
        p = int(P[y, x])
        if p < 0:
            return None
        y, x = divmod(p, N)
    return None


def frontier_clusters(state):
    free = state == 0
    unk = state == -1
    f = free & (_shift(unk, 1, 0) | _shift(unk, -1, 0) | _shift(unk, 0, 1) | _shift(unk, 0, -1))
    ys, xs = np.nonzero(f)
    cells = set(zip(xs.tolist(), ys.tolist()))
    clusters = []
    while cells:
        seed = cells.pop()
        comp, stack = [seed], [seed]
        while stack:
            cx, cy = stack.pop()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cx + dx, cy + dy)
                    if nb in cells:
                        cells.remove(nb)
                        comp.append(nb)
                        stack.append(nb)
        clusters.append(comp)
    return clusters


def line_clear(state, x0, y0, x1, y1):
    """True if no occupied cell lies on the straight line (a wall between = False)."""
    d = math.hypot(x1 - x0, y1 - y0)
    n = max(2, int(d / (RES * 0.5)))
    for i in range(n + 1):
        ix, iy = w2c(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n)
        if inside(ix, iy) and state[iy, ix] == 100:
            return False
    return True


# --------------------------------------------------------------- agent ----
class SwarmAgent:
    V_MAX = 0.55
    W_MAX = 1.0
    SAFE_FRONT = 0.40
    HB_TIMEOUT = 5.0
    DETECT_RANGE = 5.0
    GUARD_TIME = 2.0
    ASSIST_HOLD = 5.0
    DEAD_RADIUS = 4.0
    MIN_CLUSTER = 2

    def __init__(self, name, names, people, io):
        """people = {id: (x, y)}  ground truth used by the simulated life-sign sensor.
        io needs: send_cmd(v, w), send_heartbeat(d), send_event(d), log(text)."""
        self.name = name
        self.names = list(names)
        self.idx = self.names.index(name)
        self.people_truth = dict(people)
        self.io = io

        self.map = OccMap()
        self.remote = {}                  # peer name -> its local state grid
        self.pose = None                  # (x, y, yaw) ground truth from Gazebo
        self.scan = None
        self.last_integrate = -9.0

        self.peers = {}                   # name -> dict(x, y, yaw, state, target, rx)
        self.lost = {}                    # name -> last known (x, y)
        self.assisted = set()
        self.assist_tries = {}
        self.people = {}                  # id -> dict(x, y, by, t)
        self.routes = {}                  # id -> [(x, y), ...] person -> entrance
        self.route_announced = set()
        self.dead_ends = []               # [(x, y, by)]
        self.blacklist = []               # [(x, y, expiry)] areas to skip for a while

        self.failed = False
        self.state = 'EXPLORE'            # EXPLORE GUARD ASSIST ASSIST_HOLD DONE FAILED
        self.path = []
        self.target = None                # world (x, y)
        self.pending_check = None
        self.first_plan = None
        self.pending_dead = None
        self.target_len = 0.0
        self.assist_name = None
        self.hold_until = 0.0
        self.backoff_until = 0.0
        self.replan_now = True
        self.wait_ticks = 0
        self.hist = []                    # (t, x, y) for stuck detection
        self.last_route_calc = -99.0
        self.merged_cache = None
        self.rescue_pid = None
        self.trail = []
        self.escort_told = False
        self.last_move = 0.0
        self.home = None                  # where I started: I park here when the mission is over
        self.stuck_hits = []              # times of STUCK events (3 in 90 s -> ask for a tow)
        self.mission_told = False
        self.signal_tries = 0
        self.idle_since = None
        self.jam_n = 0
        self.follow_t = -999.0
        self.jam_last = -999.0
        self.recoverable = False

    # ---------------------------------------------------------- inputs ----
    def on_pose(self, x, y, yaw, now):
        self.pose = (x, y, yaw)
        if self.home is None:
            self.home = (x, y)

    def on_scan(self, ranges, amin, ainc, rmin, rmax, now):
        if self.failed or self.pose is None:
            return
        self.scan = (np.asarray(ranges, dtype=np.float64), amin, ainc, rmin, rmax)
        if now - self.last_integrate < 0.18:
            return
        self.last_integrate = now
        x, y, yaw = self.pose
        ignore = [(p['x'], p['y']) for p in self.peers.values()]
        ignore += [(p['x'], p['y']) for p in self.people.values()]
        self.map.integrate(x, y, yaw, ranges, amin, ainc, rmin, rmax, ignore)
        self._detect_people(now)

    def on_heartbeat(self, d, now):
        n = d.get('id')
        if n == self.name or n not in self.names or self.failed:
            return
        self.peers[n] = dict(x=d['x'], y=d['y'], yaw=d.get('yaw', 0.0),
                             state=d.get('state', '?'), target=d.get('target'),
                             rescue=d.get('rescue'), rx=now)
        for pid, xy in (d.get('carry') or {}).items():
            if pid in self.people:
                self.people[pid]['x'], self.people[pid]['y'] = xy[0], xy[1]
                self.people[pid]['status'] = 'ESCORT'
                self.people[pid]['rescuer'] = n
        if n in self.lost:
            del self.lost[n]
            self.assisted.discard(n)
            self.people.pop(n, None)
            self.routes.pop(n, None)
            self.io.log(f'[{self.name}] {n} is BACK ONLINE - rejoining the swarm.')

    def on_remote_map(self, name, state):
        if not self.failed:
            self.remote[name] = state

    def on_event(self, d, now):
        if d.get('type') == 'RECOVER_SIGNAL' and d.get('lost') == self.name and self.failed:
            if self.recoverable:
                self.io.log(f'[{self.name}] got the recovery signal from {d["from"]} - back on '
                            f'track, rejoining the swarm.')
                self.recover()
            else:
                self.io.log(f'[{self.name}] (hardware dead) no reaction to the recovery signal.')
            return
        if self.failed or d.get('from') == self.name:
            return
        t = d.get('type')
        if t == 'PERSON' and d['id'] not in self.people:
            self.people[d['id']] = dict(x=d['x'], y=d['y'], by=d['from'], t=now)
            self.io.log(f"[{self.name}] heard: {d['id']} found by {d['from']} at "
                        f"({d['x']:.1f},{d['y']:.1f}).")
        elif t == 'DEAD_END':
            if not any(math.hypot(d['x'] - ex, d['y'] - ey) < 2.0 for ex, ey, _ in self.dead_ends):
                self.dead_ends.append((d['x'], d['y'], d['from']))
                self.io.log(f"[{self.name}] heard: DEAD END at ({d['x']:.1f},{d['y']:.1f}) from "
                            f"{d['from']} - I will NOT follow that way.")
        elif t == 'ASSIST_DONE':
            self.assisted.add(d['lost'])
        elif t == 'PICKUP' and d['id'] in self.people:
            self.people[d['id']]['status'] = 'ESCORT'
            self.people[d['id']]['rescuer'] = d['from']
        elif t == 'SAFE' and d['id'] in self.people:
            self.people[d['id']]['status'] = 'SAFE'
            if 'x' in d and 'y' in d:
                self.people[d['id']]['x'], self.people[d['id']]['y'] = d['x'], d['y']
            self.routes.pop(d['id'], None)
        elif t == 'DROP' and d['id'] in self.people:
            self.people[d['id']]['status'] = 'TRAPPED'
            self.people[d['id']]['unreach'] = now + 30.0
        elif t == 'UNREACH' and d['id'] in self.people:
            self.people[d['id']]['unreach'] = now + 30.0
        elif t == 'ROUTE':
            self.route_announced.add(d['id'])

    def fail(self, recoverable=False):
        self.recoverable = recoverable
        self.failed = True
        self.state = 'FAILED'
        self.path = []
        self.io.send_cmd(0.0, 0.0)

    def recover(self):
        self.stuck_hits = []
        self.peers, self.lost, self.assisted = {}, {}, set()   # forget stale views, listen again
        self.first_plan = None
        self.failed = False
        self.state = 'EXPLORE'
        self.path, self.target = [], None
        self.replan_now = True

    # --------------------------------------------------------- helpers ----
    def alive_names(self, now):
        out = [] if self.failed else [self.name]
        out += [n for n in self.peers if n not in self.lost]
        return sorted(out, key=self.names.index)

    def merged(self):
        states = [self.map.state()] + list(self.remote.values())
        self.merged_cache = merge_states(states)
        return self.merged_cache

    def _my_cell(self):
        return w2c(self.pose[0], self.pose[1])

    def _start_cell(self, trav):
        c = self._my_cell()
        if inside(*c) and trav[c[1], c[0]]:
            return c
        return nearest_cell(trav, c, 4)

    def _front_min(self):
        if self.scan is None:
            return 9.0
        r, amin, ainc, rmin, rmax = self.scan
        ang = amin + ainc * np.arange(r.size)
        m = (np.abs(ang) < math.radians(25)) & np.isfinite(r) & (r >= rmin)
        return float(r[m].min()) if m.any() else 9.0

    def _open_side(self):
        r, amin, ainc, rmin, rmax = self.scan
        ang = amin + ainc * np.arange(r.size)
        ok = np.isfinite(r) & (r >= rmin)
        left = r[ok & (ang > math.radians(25)) & (ang < math.radians(100))]
        right = r[ok & (ang < -math.radians(25)) & (ang > -math.radians(100))]
        lm = left.mean() if left.size else 12.0
        rm = right.mean() if right.size else 12.0
        return 1.0 if lm >= rm else -1.0

    def _blacklisted(self, x, y, now):
        self.blacklist = [b for b in self.blacklist if b[2] > now]
        return any(math.hypot(x - bx, y - by) < 2.5 for bx, by, _ in self.blacklist)

    def _blacklist(self, x, y, now, secs):
        self.blacklist.append((x, y, now + secs))

    # ---------------------------------------------------------- people ----
    def _detect_people(self, now):
        if self.scan is None or self.state in ('FAILED',):
            return
        r, amin, ainc, rmin, rmax = self.scan
        x, y, yaw = self.pose
        for pid, (px, py) in self.people_truth.items():
            if pid in self.people:
                continue
            d = math.hypot(px - x, py - y)
            if d > self.DETECT_RANGE:
                continue
            b = wrap(math.atan2(py - y, px - x) - yaw)
            i = int(round((b - amin) / ainc))
            clear = False
            for k in (-2, -1, 0, 1, 2):
                v = r[(i + k) % r.size]
                if (np.isinf(v) and v > 0) or (np.isfinite(v) and v >= d - 0.8):
                    clear = True
            if clear:
                self.people[pid] = dict(x=px, y=py, by=self.name, t=now)
                self.io.log(f'[{self.name}] PERSON FOUND: {pid} at ({px:.1f},{py:.1f}), '
                            f'{d:.1f} m away. Reporting to the swarm; guarding for '
                            f'{self.GUARD_TIME:.0f} s.')
                self.io.send_event(dict(type='PERSON', id=pid, x=px, y=py, **{'from': self.name}))
                if self.state == 'EXPLORE':
                    self.state = 'GUARD'
                    self.hold_until = now + self.GUARD_TIME
                    self.path, self.target = [], None

    def _update_routes(self, merged, now):
        alive = self.alive_names(now)
        if not alive or alive[0] != self.name or not self.people:
            return
        if now - self.last_route_calc < 5.0:
            return
        self.last_route_calc = now
        trav, near = build_costmap(merged, 1)      # people can use tighter gaps than robots
        start = nearest_cell(trav, w2c(*ENTRANCE), 4)
        if start is None:
            return
        D, P = dijkstra(trav, near, start)
        reach = np.isfinite(D)
        for pid, p in self.people.items():
            if p.get('status') == 'SAFE':
                self.routes.pop(pid, None)
                continue
            goal = nearest_cell(reach, w2c(p['x'], p['y']), 12)
            path = extract_path(P, start, goal) if goal else None
            if path is None:
                self.routes.pop(pid, None)
                continue
            pts = [c2w(*c) for c in path][::-1]          # person -> entrance
            self.routes[pid] = pts
            if pid not in self.route_announced:
                self.route_announced.add(pid)
                length = float(D[goal[1], goal[0]]) * RES
                self.io.log(f'[{self.name}] RESCUE ROUTE for {pid}: known exit path, about '
                            f'{length:.0f} m to the entrance (see /helios/rescue/{pid}).')
                self.io.send_event(dict(type='ROUTE', id=pid, **{'from': self.name}))

    # ------------------------------------------------------- liveness -----
    def _update_liveness(self, now):
        for n, p in list(self.peers.items()):
            if n not in self.lost and now - p['rx'] > self.HB_TIMEOUT:
                self.lost[n] = (p['x'], p['y'])
                for pid, pp in self.people.items():
                    if pp.get('status') == 'ESCORT' and pp.get('rescuer') == n:
                        pp['status'] = 'TRAPPED'
                        if self.alive_names(now) and self.alive_names(now)[0] == self.name:
                            self._alert(f'ALERT: {n} lost signal while leading {pid}. {pid} is '
                                        f'waiting at ({pp["x"]:.1f},{pp["y"]:.1f}); another robot '
                                        f'is being sent.')
                self.io.log(f'[{self.name}] SIGNAL LOST from {n} (silent {self.HB_TIMEOUT:.0f} s). '
                            f"Last known position ({p['x']:.1f},{p['y']:.1f}). "
                            f'Releasing its work for the swarm.')

    # ------------------------------------------------------------ plan ----
    def tick_plan(self, now):
        if self.failed or self.pose is None:
            return
        if self.first_plan is None:
            self.first_plan = now
        if len(self.peers) < len(self.names) - 1 and now - self.first_plan < 2.5:
            return                      # listen for the other robots before choosing anything
        self._update_liveness(now)
        merged = self.merged()
        trav, near = build_costmap(merged, 2)
        self._block_lost(trav)
        self._update_routes(merged, now)

        if self.state == 'GUARD':
            if now < self.hold_until:
                return
            self.state = 'EXPLORE'
            self.replan_now = True
        if self.state == 'ASSIST_HOLD':
            if now < self.hold_until:
                return
            if self.assist_name in self.lost and self.signal_tries < 2:
                self.hold_until = now + self.ASSIST_HOLD
                self._send_signal()
                return
            if self.assist_name not in self.lost:
                self.io.log(f'[{self.name}] {self.assist_name} answered and is back on track.')
            if self.assist_name in self.lost:
                self._alert(f'ALERT: {self.assist_name} did not answer 2 recovery signals - leaving it '
                            f'marked on the map and continuing the mission.')
            self.io.send_event(dict(type='ASSIST_DONE', lost=self.assist_name,
                                    **{'from': self.name}))
            if self.assist_name in self.lost:
                self.assisted.add(self.assist_name)
            self.state = 'EXPLORE'
            self.replan_now = True
        if self.state == 'ASSIST':
            return

        start = self._start_cell(trav)
        if start is None:
            return
        D, P = dijkstra(trav, near, start)

        if self._rescue_tick(D, P, start, now):
            return

        # ---- mission over?  everybody (people and robots) is out: drive back to the start spot
        if self._all_safe(now):
            if not self.mission_told and self.alive_names(now) and self.alive_names(now)[0] == self.name:
                self.mission_told = True
                self._alert('MISSION COMPLETE: every miner and every robot is out of the tunnel. '
                            'Robots are returning to their parking spots.')
            if self.state == 'PARKED':
                return
            if self.state == 'HOME' and self.path:
                return
            if self.home and math.hypot(self.pose[0] - self.home[0], self.pose[1] - self.home[1]) > 0.8:
                path = self._route(self.home[0], self.home[1], 6, D, P, start)
                if path:
                    self.path = self._smooth(path)
                    self.target = None
                    self.state = 'HOME'
                    self.io.log(f'[{self.name}] mission over - driving back to my parking spot.')
                    return
            self.state = 'PARKED'
            self.path = []
            return
        if self.state in ('HOME', 'PARKED') and self.mission_told:
            self.mission_told = False            # a robot was lost again: back to work
            self.state = 'EXPLORE'
            self.path, self.target = [], None

        # ---- should I go and look for a lost peer?  (nearest alive robot goes)
        for ln, (lx, ly) in self.lost.items():
            if ln in self.assisted:
                continue
            if self.assist_tries.get(ln, 0) >= 2:
                self.assisted.add(ln)
                self.io.log(f'[{self.name}] cannot get to {ln} (blocked) - leaving it marked on the map.')
                continue
            alive = [n for n in self.alive_names(now)
                     if n == self.name or self.peers[n].get('state') not in self.BUSY]
            if not alive:
                continue
            nearest = min(alive, key=lambda n: (self._dist_to(n, lx, ly), self.names.index(n)))
            if nearest == self.name:
                reach = np.isfinite(D)
                goal = nearest_cell(reach, w2c(lx, ly), 20)
                path = extract_path(P, start, goal) if goal else None
                if path:
                    while len(path) > 2 and math.hypot(c2w(*path[-1])[0] - lx,
                                                       c2w(*path[-1])[1] - ly) < 1.2:
                        path.pop()                  # stop beside it, not on top of it
                    self.path = self._smooth(path)
                    self.target = c2w(*path[-1])
                    self.assist_tries[ln] = self.assist_tries.get(ln, 0) + 1
                    self.state = 'ASSIST'
                    self.signal_tries = 0
                    self.assist_name = ln
                    self.io.log(f'[{self.name}] I am the closest robot to {ln}: going to its last '
                                f'known position ({lx:.1f},{ly:.1f}) to check on it.')
                    return
            else:
                pass                      # someone closer handles it (asked again if it gives up)

        clusters = [c for c in frontier_clusters(merged) if len(c) >= self.MIN_CLUSTER]

        # ---- keep / drop the current target
        if self.target is not None and self.state == 'EXPLORE':
            tx, ty = self.target
            still = any(math.hypot(c2w(*cell)[0] - tx, c2w(*cell)[1] - ty) < 1.5
                        for cl in clusters for cell in cl)
            if not still:
                if self.target_len >= 3.5:
                    self.pending_dead = (tx, ty)
                self.target, self.path = None, []
            else:
                for n, p in self.peers.items():          # conflict resolution
                    if n in self.lost or not p.get('target'):
                        continue
                    pt = p['target']
                    if math.hypot(tx - pt[0], ty - pt[1]) < 3.0:
                        mine = (math.hypot(self.pose[0] - tx, self.pose[1] - ty), self.idx)
                        theirs = (math.hypot(p['x'] - pt[0], p['y'] - pt[1]), self.names.index(n))
                        if theirs < mine:
                            self.io.log(f'[{self.name}] {n} is closer to the frontier near '
                                        f'({tx:.1f},{ty:.1f}) and claims it - I pick another one.')
                            self._blacklist(tx, ty, now, 12.0)
                            self.target, self.path = None, []
                            break
        if self.pending_check is not None:
            if self.target_len >= 3.5:
                self.pending_dead = self.pending_check
            self.pending_check = None

        if self.target is None:
            choice, claimed = self._choose(D, clusters, merged, now)
            if self.pending_dead is not None:
                px, py = self.pending_dead
                self.pending_dead = None
                near = any(math.hypot(c2w(*cell)[0] - px, c2w(*cell)[1] - py) < self.DEAD_RADIUS
                           and line_clear(merged, px, py, *c2w(*cell))
                           for cl in clusters for cell in cl)
                close = math.hypot(self.pose[0] - px, self.pose[1] - py) < 3.0
                if close and not near and (choice is None or choice[2] >= 6.0):
                    self._declare_dead_end(px, py)
            if choice is None and len(self.people) < len(self.people_truth):
                # not everybody is found yet: after a quiet minute forget old dead ends / skips and retry
                if self.idle_since is None:
                    self.idle_since = now
                elif now - self.idle_since > 60.0 and (self.dead_ends or self.blacklist):
                    self.io.log(f'[{self.name}] miners still missing - forgetting old dead-end marks '
                                f'and looking again.')
                    self.blacklist = []
                    self.forget_n = getattr(self, 'forget_n', 0) + 1
                    if self.forget_n >= 3:
                        self.dead_ends = []
                        self.forget_n = 0
                    self.idle_since = None
                    self.replan_now = True
            else:
                self.idle_since = None
            if choice is None and self.idle_since is not None and now - self.idle_since > 15.0:
                for margin in (1.5, 1.0):
                    trav1, near1 = build_costmap(merged, margin)
                    self._block_lost(trav1)
                    s1 = nearest_cell(trav1, self._my_cell(), 4)
                    if s1 is None:
                        continue
                    D1, P1 = dijkstra(trav1, near1, s1)
                    c2, cl2 = self._choose(D1, clusters, merged, now)
                    if c2 is not None:
                        choice, claimed, D, P, start = c2, cl2, D1, P1, s1
                        self.io.log(f'[{self.name}] using a tighter safety margin ({margin}) to reach a narrow passage.')
                        break
            if choice is None and self.state in ('HOME', 'PARKED'):
                if not self._all_safe(now):
                    self._follow_leader(D, P, start, now)
            elif choice is None:
                new = 'WAIT' if claimed else 'DONE'
                if new == 'WAIT' and self.state == 'FOLLOW':
                    self._follow_leader(D, P, start, now)
                elif self.state != new:
                    self.state = new
                    self.path = []
                    if new == 'WAIT':
                        self.io.log(f'[{self.name}] every open frontier is already claimed by a '
                                    f'peer - following an explorer so I am ready to branch off.')
                        self._follow_leader(D, P, start, now)
                    else:
                        self.io.log(f'[{self.name}] no reachable frontier left: my part of the '
                                    f'exploration is DONE.')
                        self._follow_leader(D, P, start, now)
                        if self.state != 'FOLLOW' and self.home and math.hypot(
                                self.pose[0] - self.home[0], self.pose[1] - self.home[1]) > 0.8:
                            hp = self._route(self.home[0], self.home[1], 6, D, P, start)
                            if hp:                    # do not block the corridors: wait in the hall
                                self.path = self._smooth(hp)
                                self.state = 'HOME'
                                self.io.log(f'[{self.name}] standing by at my parking spot.')
            else:
                cell, (wx, wy), cost = choice
                path = extract_path(P, start, cell)
                if path:
                    self.path = self._smooth(path)
                    self.target = (wx, wy)
                    self.target_len = sum(math.hypot(self.path[i + 1][0] - self.path[i][0],
                                                     self.path[i + 1][1] - self.path[i][1])
                                          for i in range(len(self.path) - 1))
                    if self.state in ('DONE', 'WAIT'):
                        self.io.log(f'[{self.name}] a frontier is free again - back to exploring.')
                    self.state = 'EXPLORE'
                    self.io.log(f'[{self.name}] new target ({wx:.1f},{wy:.1f}), '
                                f'about {self.target_len:.0f} m away.')
        self.replan_now = False

    def _follow_leader(self, D, P, start, now):
        """No free frontier: drive behind the nearest exploring robot (about 3 m back)."""
        if now - self.follow_t < 4.0:
            return
        self.follow_t = now
        lead = [n for n in self.alive_names(now)
                if n != self.name and self.peers[n].get('state') == 'EXPLORE']
        if not lead:
            return
        n = min(lead, key=lambda m: self._dist_to(m, self.pose[0], self.pose[1]))
        lx, ly = self.peers[n]['x'], self.peers[n]['y']
        if math.hypot(lx - self.pose[0], ly - self.pose[1]) < 3.2:
            return
        path = self._route(lx, ly, 6, D, P, start)
        if path and len(path) > 6:
            path = path[:-5]                       # stop about 1.25 m before the leader's cell
            self.path = self._smooth(path)
            self.target = None
            self.state = 'FOLLOW'

    def _dist_to(self, n, x, y):
        if n == self.name:
            return math.hypot(self.pose[0] - x, self.pose[1] - y)
        p = self.peers[n]
        return math.hypot(p['x'] - x, p['y'] - y)

    def _smooth(self, cells):
        pts = [c2w(*c) for c in cells]
        out = pts[::2]
        if out[-1] != pts[-1]:
            out.append(pts[-1])
        return out

    def _declare_dead_end(self, tx, ty):
        if ty < -8.0:   # the start corridor is the way out, never a dead end
            return
        if any(math.hypot(tx - ex, ty - ey) < 2.0 for ex, ey, _ in self.dead_ends):
            return
        self.dead_ends.append((tx, ty, self.name))
        self.io.log(f'[{self.name}] DEAD END near ({tx:.1f},{ty:.1f}): branch fully seen, nothing '
                    f'left (closed end or blocked passage). Telling my peers not to follow; '
                    f'I will reroute.')
        self.io.send_event(dict(type='DEAD_END', x=tx, y=ty, **{'from': self.name}))

    def _choose(self, D, clusters, merged, now):
        """-> ((cell, world_xy, cost) or None, any_claimed_frontier)"""
        me = (self.pose[0], self.pose[1])
        alive_peers = [(n, p) for n, p in self.peers.items() if n not in self.lost]
        best, claimed = None, False
        for cl in clusters:
            cx = sum(c2w(*c)[0] for c in cl) / len(cl)
            cy = sum(c2w(*c)[1] for c in cl) / len(cl)
            if self._blacklisted(cx, cy, now):
                continue
            if any(math.hypot(cx - ex, cy - ey) < self.DEAD_RADIUS and line_clear(merged, ex, ey, cx, cy)
                   for ex, ey, _ in self.dead_ends):
                continue
            bc, bcell = float('inf'), None
            for (ix, iy) in cl:
                for dx in range(-2, 3):
                    for dy in range(-2, 3):
                        nx, ny = ix + dx, iy + dy
                        if inside(nx, ny) and D[ny, nx] < bc:
                            bc, bcell = D[ny, nx], (nx, ny)
            if bcell is None or not math.isfinite(bc):
                continue
            cost = bc * RES
            d_me = math.hypot(cx - me[0], cy - me[1])
            skip = False
            for n, p in alive_peers:
                if p.get('target') and math.hypot(cx - p['target'][0], cy - p['target'][1]) < 3.0:
                    skip = True                       # a peer already claimed this area
                if math.hypot(cx - p['x'], cy - p['y']) < d_me - 1.0:
                    cost += 8.0                       # a peer is much closer to it
            if skip:
                claimed = True
                continue
            if best is None or cost < best[2]:
                best = (bcell, c2w(*bcell), cost)
        return best, claimed

    # --------------------------------------------------------- control ----
    def tick_control(self, now):
        """10 Hz.  Sends one velocity command."""
        if self.failed or self.pose is None or self.scan is None:
            return
        x, y, yaw = self.pose
        self._update_carried(now)
        if self.state in ('EXPLORE', 'ASSIST', 'RESCUE_GO', 'ESCORT', 'HOME', 'FOLLOW') and self.path \
                and now >= self.backoff_until:
            self.hist.append((now, x, y))
            self.hist = [h for h in self.hist if now - h[0] < 8.0]
        else:
            self.hist = []

        if self.state in ('GUARD', 'ASSIST_HOLD', 'DONE', 'WAIT', 'PARKED'):
            self.io.send_cmd(0.0, 0.0)
            return
        if now < self.backoff_until:
            self.io.send_cmd(-0.2, 0.0)
            return
        if not self.path:
            self.io.send_cmd(0.0, 0.0)
            return

        while len(self.path) > 1 and math.hypot(self.path[0][0] - x, self.path[0][1] - y) < 0.35:
            self.path.pop(0)
        gx, gy = self.path[-1]
        if len(self.path) == 1 and math.hypot(gx - x, gy - y) < 0.5:
            self.path = []
            self.io.send_cmd(0.0, 0.0)
            if self.state == 'ASSIST':
                self.state = 'ASSIST_HOLD'
                self.hold_until = now + self.ASSIST_HOLD
                self._send_signal()
            elif self.state == 'RESCUE_GO':
                self._pickup(now)
            elif self.state == 'ESCORT':
                self._deliver(now)
            elif self.state == 'HOME':
                self.state = 'PARKED'
            elif self.state == 'FOLLOW':
                self.state = 'WAIT'
                self.path = []
            else:
                self._arrived(now)
            return

        if now < getattr(self, 'recover_until', 0.0):
            self.io.send_cmd(getattr(self, 'recover_v', -0.10), self.recover_w)
            return
        # stuck detection
        if len(self.hist) > 20 and now - self.hist[0][0] > 7.5:
            if math.hypot(x - self.hist[0][1], y - self.hist[0][2]) < 0.10 and self.wait_ticks == 0:
                blockers = [n for n, (lx, ly) in self.lost.items()
                            if math.hypot(lx - x, ly - y) < 2.0]
                if blockers:
                    self.io.log(f'[{self.name}] corridor BLOCKED by disabled {blockers[0]} - cannot '
                                f'pass (1.5 m tunnel). Rerouting; this needs manual recovery.')
                else:
                    try:
                        fm = float(self._front_min())
                    except Exception:
                        fm = -1.0
                    others = [(math.hypot(q['x'] - x, q['y'] - y), n) for n, q in self.peers.items() if n != self.name]
                    nd, nn = min(others) if others else (99.0, '-')
                    self.io.log(f'[{self.name}] STUCK at ({x:.1f},{y:.1f}) state={self.state} front={fm:.2f}m nearest_robot={nn}@{nd:.1f}m nearest_is_lost={nn in self.lost} - backing up and choosing another target.')
                    self.stuck_hits = [s for s in self.stuck_hits if now - s < 120.0] + [now]
                    q_nn = self.peers.get(nn) or {}
                    if nd < 1.3 and self.state == 'ESCORT' and not q_nn.get('rescue') and getattr(self, 'esc_wait', 0) < 6:
                        self.esc_wait = getattr(self, 'esc_wait', 0) + 1
                        self.hist = []
                        self.io.log(f'[{self.name}] lane blocked by {nn} - I have a miner, waiting for it to back out.')
                        return
                    if nd < 1.3 and self.state != 'ESCORT' and q_nn.get('rescue'):
                        self.recover_v = -0.25
                        self.recover_w = 0.0
                        self.recover_until = now + 6.0
                        self.hist = []
                        self.io.log(f'[{self.name}] YIELD: {nn} is leading a miner through this lane - backing out to let it pass.')
                        if self.state == 'RESCUE_GO' and self.rescue_pid in self.people:
                            self.people[self.rescue_pid]['unreach'] = now + 40.0
                            self._rescue_end()
                        else:
                            if self.target:
                                self._blacklist(self.target[0], self.target[1], now, 40.0)
                            self.path, self.target = [], None
                        return
                    if fm < 0.6:
                        try:
                            self.recover_w = 0.8 * self._open_side()
                        except Exception:
                            self.recover_w = 0.8
                        self.recover_until = now + 2.5
                        self.recover_v = -0.10
                        self.hist = []
                        self.io.log(f'[{self.name}] facing an obstacle at {fm:.2f} m - reversing and turning to the open side.')
                    if len(self.stuck_hits) >= 8 and self.state in ('EXPLORE', 'HOME', 'WAIT', 'DONE', 'FOLLOW'):
                        self.io.log(f'[{self.name}] STUCK 8 times in 2 minutes - I stop moving and '
                                    f'my link drops (simulated). A teammate will send me a signal.')
                        self.fail(recoverable=True)
                        self.hist = []
                        return
                if self.target:
                    self._blacklist(self.target[0], self.target[1], now, 30.0)
                self.backoff_until = now + 1.5
                self.path, self.target = [], None
                if self.state == 'ASSIST':
                    self.state = 'EXPLORE'
                    self.assisted.add(self.assist_name)
                elif self.state == 'RESCUE_GO':
                    pp = self.people.get(self.rescue_pid)
                    if pp is not None:
                        pp['unreach'] = now + 25.0
                    self._rescue_end()
                elif self.state == 'ESCORT':
                    self.path = []
                    self.esc_hits = [t0 for t0 in getattr(self, 'esc_hits', []) if now - t0 < 120.0] + [now]
                    pid_e = self.rescue_pid
                    if len(self.esc_hits) >= 6 and pid_e in self.people:
                        # wedged while leading a miner: hand him back so a teammate can try another way
                        pp = self.people[pid_e]
                        pp['status'] = 'TRAPPED'
                        pp['drops'] = pp.get('drops', 0) + 1
                        pp['unreach'] = now + 30.0 * min(pp['drops'], 8)
                        self._alert(f'ALERT: {self.name} is wedged while leading {pid_e}. {pid_e} waits at '
                                    f'({pp["x"]:.1f},{pp["y"]:.1f}) for another robot.')
                        self.io.send_event(dict(type='DROP', id=pid_e, **{'from': self.name}))
                        self.esc_hits = []
                        self._rescue_end()
                        self.backoff_until = now + 6.0
                self.hist = []
                return

        tx, ty = self.path[-1]
        for p in self.path:
            if math.hypot(p[0] - x, p[1] - y) >= 0.6:
                tx, ty = p
                break
        err = wrap(math.atan2(ty - y, tx - x) - yaw)

        # another robot ahead?  keep right so two robots can pass in a 1.5 m corridor
        bias = 0.0
        for n, p in self.peers.items():
            dx, dy = p['x'] - x, p['y'] - y
            fx = dx * math.cos(yaw) + dy * math.sin(yaw)
            fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if 0.0 < fx < 1.8 and abs(fy) < 0.8:
                bias = 0.4
            if 0.0 < fx < 0.6 and abs(fy) < 0.3:
                self.wait_ticks += 1
                limit = 25 if self.idx > self.names.index(n) else 70     # lower id has priority
                if self.wait_ticks > limit:
                    self.jam_n = self.jam_n + 1 if now - self.jam_last < 60.0 else 1
                    self.jam_last = now
                    self.io.log(f'[{self.name}] corridor jam with {n} (#{self.jam_n}): backing up and '
                                f'choosing another way.')
                    # the lower-priority robot backs up longer, so the other one can get through
                    extra = min(self.jam_n, 4) * 2.0 if self.idx > self.names.index(n) else 0.0
                    self.backoff_until = now + 1.8 + extra
                    if self.target:
                        self._blacklist(self.target[0], self.target[1], now, 40.0)
                    self.path, self.target = [], None
                    self.wait_ticks = 0
                    self.hist = []
                    return
                self.io.send_cmd(0.0, 0.0)
                return
        self.wait_ticks = 0
        if bias:
            h = math.atan2(ty - y, tx - x)
            tx += bias * math.sin(h)
            ty -= bias * math.cos(h)
            err = wrap(math.atan2(ty - y, tx - x) - yaw)

        front = self._front_min()
        if front < self.SAFE_FRONT and abs(err) < 0.8:
            self.io.send_cmd(0.0, 0.5 * self._open_side())     # obstacle the map does not know yet
            return
        if abs(err) > 0.6:
            v, w = 0.0, max(-self.W_MAX, min(self.W_MAX, 2.0 * err))
        else:
            v = (0.4 if self.state == 'ESCORT' else self.V_MAX) * (1.0 - 0.5 * abs(err) / 0.6)
            v = min(v, max(0.0, (front - 0.35) * 0.8))
            w = max(-self.W_MAX, min(self.W_MAX, 2.2 * err))
        self.io.send_cmd(v, w)

    def _arrived(self, now):
        """Reached the end of my path: remember it for the dead-end check, ask for a new plan."""
        if self.target is not None:
            self._blacklist(self.target[0], self.target[1], now, 20.0)
            self.pending_check = self.target
        self.target = None
        self.replan_now = True

    # ------------------------------------------------------------ comms ---
    def heartbeat(self, now):
        if self.failed or self.pose is None:
            return None
        d = dict(id=self.name, x=round(self.pose[0], 2), y=round(self.pose[1], 2),
                 yaw=round(self.pose[2], 2), state=self.state,
                 target=[round(self.target[0], 2), round(self.target[1], 2)] if self.target else None,
                 rescue=self.rescue_pid if self.state in ('RESCUE_GO', 'ESCORT') else None,
                 carry=({self.rescue_pid: [round(self.people[self.rescue_pid]['x'], 2),
                                           round(self.people[self.rescue_pid]['y'], 2)]}
                        if self.state == 'ESCORT' and self.rescue_pid in self.people else None))
        self.io.send_heartbeat(d)
        return d

    def local_state(self):
        return self.map.state()

    # ================================================================ RESCUE ====
    # A found miner is TRAPPED -> the nearest free robot goes to him (RESCUE_GO),
    # he starts FOLLOWING that robot (ESCORT) and is led along the known route to
    # the tunnel exit, where he is SAFE.  Every step raises an ALERT for the operator.
    PICKUP_DIST = 1.0
    FOLLOW_LAG = 1.4
    BUSY = ('RESCUE_GO', 'ESCORT', 'ASSIST', 'ASSIST_HOLD', 'FAILED')

    def _all_safe(self, now):
        """True when every expected miner is SAFE and no robot still waits for a tow."""
        for pid in self.people_truth:
            if self.people.get(pid, {}).get('status') != 'SAFE':
                return False
        for pid, p in self.people.items():
            if p.get('kind') == 'robot' and p.get('status') != 'SAFE' and p.get('unreach', 0.0) <= now:
                return False
        return True

    def _send_signal(self):
        self.signal_tries += 1
        self.io.log(f'[{self.name}] sending recovery signal to {self.assist_name} '
                    f'(try {self.signal_tries} of 2).')
        self.io.send_event(dict(type='RECOVER_SIGNAL', lost=self.assist_name, **{'from': self.name}))

    def _alert(self, text):
        fn = getattr(self.io, 'alert', None)
        (fn or self.io.log)(text)

    def _move_person(self, pid, x, y):
        fn = getattr(self.io, 'move_person', None)
        if fn:
            fn(pid, x, y)

    def _claimed(self, pid):
        return any(p.get('rescue') == pid for n, p in self.peers.items() if n not in self.lost)

    def _rescue_end(self, state='EXPLORE'):
        self.rescue_pid = None
        self.trail = []
        self.path, self.target = [], None
        self.state = state
        self.replan_now = True

    def _block_lost(self, trav):
        """A disabled robot is a physical obstacle: plan around it (it is not drawn as a wall)."""
        for n, (lx, ly) in self.lost.items():
            cx, cy = w2c(lx, ly)
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    if inside(cx + dx, cy + dy) and math.hypot(dx, dy) * RES <= 0.55:
                        trav[cy + dy, cx + dx] = False

    def _route(self, gx, gy, radius, D, P, start):
        """Path to (gx, gy); if the careful map has no way, retry with a tighter safety margin."""
        goal = nearest_cell(np.isfinite(D), w2c(gx, gy), radius)
        path = extract_path(P, start, goal) if goal else None
        if path:
            return path
        trav1, near1 = build_costmap(self.merged_cache, 1.5)
        self._block_lost(trav1)
        s1 = nearest_cell(trav1, self._my_cell(), 4)
        if s1 is None:
            return None
        D1, P1 = dijkstra(trav1, near1, s1)
        goal = nearest_cell(np.isfinite(D1), w2c(gx, gy), radius)
        path = extract_path(P1, s1, goal) if goal else None
        if path or radius not in (10, 16):
            return path
        trav2, near2 = build_costmap(self.merged_cache, 1.0)    # people can squeeze through gaps
        self._block_lost(trav2)
        s2 = nearest_cell(trav2, self._my_cell(), 4)
        if s2 is None:
            return None
        D2, P2 = dijkstra(trav2, near2, s2)
        goal = nearest_cell(np.isfinite(D2), w2c(gx, gy), radius)
        return extract_path(P2, s2, goal) if goal else None

    def _plan_to_person(self, pid, D, P, start):
        p = self.people[pid]
        path = self._route(p['x'], p['y'], 16, D, P, start)
        if not path:
            return False
        while len(path) > 2 and math.hypot(c2w(*path[-1])[0] - p['x'],
                                           c2w(*path[-1])[1] - p['y']) < self.PICKUP_DIST:
            path.pop()
        self.path = self._smooth(path)
        return True

    def _plan_to_exit(self, D, P, start):
        path = self._route(ENTRANCE[0], ENTRANCE[1], 10, D, P, start)
        if not path:
            trav, near = build_costmap(self.merged_cache, 1.0)
            self._block_lost(trav)
            s = nearest_cell(trav, self._my_cell(), 4)
            if s is None:
                why = 'my own cell is boxed in'
            else:
                Dx, Px = dijkstra(trav, near, s)
                g = nearest_cell(np.isfinite(Dx), w2c(ENTRANCE[0], ENTRANCE[1]), 10)
                why = f'reachable cells={int(np.isfinite(Dx).sum())}, exit reachable={g is not None}'
            ex, ey = w2c(ENTRANCE[0], ENTRANCE[1])
            if s is not None:
                ys, xs = np.nonzero(np.isfinite(Dx))
                if xs.size:
                    why += f', closest reachable cell to exit={float(np.min(np.hypot(xs - ex, ys - ey))) * RES:.1f} m'
            why += f', exit cell free={bool(trav[ey, ex])}'
            self._alert(f'DEBUG: no exit route at ({self.pose[0]:.1f},{self.pose[1]:.1f}): {why}; lost={list(self.lost)}')
            return False
        self.path = self._smooth(path)
        return True

    def _rescue_tick(self, D, P, start, now):
        """Called once per planning tick.  True = this tick is used up by rescue work."""
        if self.state in ('RESCUE_GO', 'ESCORT'):
            pid = self.rescue_pid
            p = self.people.get(pid)
            if p is None or p.get('status') == 'SAFE':
                self._rescue_end()
                return False
            if self.state == 'RESCUE_GO':
                for n, q in self.peers.items():
                    if n not in self.lost and q.get('rescue') == pid and self.names.index(n) < self.idx:
                        self.io.log(f'[{self.name}] {n} already goes to {pid} - I go back to exploring.')
                        self._rescue_end()
                        return False
                if not self.path and not self._plan_to_person(pid, D, P, start):
                    p['unreach'] = now + 30.0
                    self._rescue_end()
                return True
            if not self.path:                                    # ESCORT: need a way out
                if self._plan_to_exit(D, P, start):
                    if not self.escort_told:
                        self.escort_told = True
                        pts = [(p['x'], p['y'])] + list(self.path)
                        if p.get('kind') != 'robot':
                            self._alert(f'GUIDE: {pid} is following {self.name}. Directions out of '
                                        f'the tunnel: ' + directions_text(pts))
                else:
                    dmouth = math.hypot(p['x'] - ENTRANCE[0], p['y'] - ENTRANCE[1])
                    if dmouth <= 5.5:                 # already at the tunnel mouth: he can walk the rest
                        p['status'] = 'SAFE'
                        self.routes.pop(pid, None)
                        self.io.send_event(dict(type='SAFE', id=pid, **{'from': self.name}))
                        self._alert(f'SAFE: {pid} has been led to the tunnel mouth, about {dmouth:.0f} m '
                                    f'from the exit. The robots in the hall block the last stretch, '
                                    f'so he walks out on foot. Rescue complete.')
                        self._rescue_end()
                        return False
                    p['status'] = 'TRAPPED'
                    p['drops'] = p.get('drops', 0) + 1
                    p['unreach'] = now + 30.0 * min(p['drops'], 8)
                    self._alert(f'ALERT: {self.name} found NO safe way out for {pid} (route blocked). '
                                f'{pid} stays at ({p["x"]:.1f},{p["y"]:.1f}) - send the human rescue team.')
                    self.io.send_event(dict(type='DROP', id=pid, **{'from': self.name}))
                    self._rescue_end()
                    return False
            return True

        if self.state not in ('EXPLORE', 'DONE', 'WAIT', 'HOME', 'PARKED', 'FOLLOW') or self.failed:
            return False
        todo = [(pid, p) for pid, p in self.people.items()
                if p.get('status', 'TRAPPED') == 'TRAPPED' and p.get('unreach', 0.0) <= now
                and not self._claimed(pid)]
        todo.sort(key=lambda it: math.hypot(it[1]['x'] - self.pose[0], it[1]['y'] - self.pose[1]))
        for pid, p in todo:
            cands = [(math.hypot(p['x'] - self.pose[0], p['y'] - self.pose[1]), self.idx, self.name)]
            for n, q in self.peers.items():
                if n in self.lost or q.get('state') in self.BUSY:
                    continue
                cands.append((math.hypot(p['x'] - q['x'], p['y'] - q['y']), self.names.index(n), n))
            if min(cands)[2] != self.name:
                continue
            if not self._plan_to_person(pid, D, P, start):
                p['unreach'] = now + 30.0
                near = self._route(p['x'], p['y'], 80, D, P, start)   # not mapped yet: go and look
                if near and len(near) > 4:
                    self.path = self._smooth(near)
                    self.io.log(f'[{self.name}] {pid} is in unmapped tunnel - driving closer to map it.')
                self._alert(f'ALERT: {pid} at ({p["x"]:.1f},{p["y"]:.1f}) cannot be reached by the '
                            f'robots right now (blocked). Send the human rescue team.')
                self.io.send_event(dict(type='UNREACH', id=pid, **{'from': self.name}))
                continue
            self.rescue_pid = pid
            self.state = 'RESCUE_GO'
            self.target = None
            self.escort_told = False
            if p.get('kind') == 'robot':
                self._alert(f'ALERT: {pid} is DISABLED at ({p["x"]:.1f},{p["y"]:.1f}). '
                            f'{self.name} is on the way to tow it out.')
            else:
                self._alert(f'ALERT: {pid} is TRAPPED at ({p["x"]:.1f},{p["y"]:.1f}). '
                            f'{self.name} is on the way to lead him out.')
            return True
        return False

    def _pickup(self, now):
        pid = self.rescue_pid
        p = self.people.get(pid)
        x, y, _ = self.pose
        if p is None:
            self._rescue_end()
            return
        if math.hypot(p['x'] - x, p['y'] - y) > 2.5:
            self.path = []                        # not close enough yet: plan again
            return
        p['status'] = 'ESCORT'
        p['rescuer'] = self.name
        self.trail = [(p['x'], p['y']), (x, y)]
        self.state = 'ESCORT'
        self.path = []
        self.escort_told = False
        self.replan_now = True
        self.io.send_event(dict(type='PICKUP', id=pid, **{'from': self.name}))
        if p.get('kind') == 'robot':
            self._alert(f'RESCUE: {self.name} reached {pid} and is towing it to the exit.')
        else:
            self._alert(f'RESCUE: {self.name} reached {pid}. He is alive and now FOLLOWS the robot.')

    def _deliver(self, now):
        pid = self.rescue_pid
        p = self.people.get(pid)
        x, y, _ = self.pose
        if p is not None:
            p['status'] = 'SAFE'
            p['x'], p['y'] = x, y
            if p.get('kind') == 'robot':
                self._move_person(pid, x, y)
            else:                                   # the miner walks out of the tunnel and away
                tail = str(pid).split('_')[-1]
                k = int(tail) if tail.isdigit() else 0
                self._move_person(pid, -4.0 + 1.5 * k, -13.0)
            self.routes.pop(pid, None)
        self.io.send_event(dict(type='SAFE', id=pid, **{'from': self.name}))
        if p is not None and p.get('kind') == 'robot':
            self._alert(f'SAFE: robot {pid} has been towed to the tunnel exit by {self.name}.')
        else:
            self._alert(f'SAFE: {pid} has been led to the tunnel exit by {self.name}. Rescue complete.')
        self._rescue_end()

    def _update_carried(self, now):
        """The rescued miner trails FOLLOW_LAG metres behind the robot along its path."""
        if self.state != 'ESCORT' or self.rescue_pid not in self.people:
            return
        x, y, _ = self.pose
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.08:
            self.trail.append((x, y))
            if len(self.trail) > 600:
                self.trail = self.trail[-600:]
        need = self.FOLLOW_LAG
        px, py = self.trail[-1]
        for i in range(len(self.trail) - 1, 0, -1):
            ax, ay = self.trail[i]
            bx, by = self.trail[i - 1]
            seg = math.hypot(ax - bx, ay - by)
            if seg >= need and seg > 0:
                f = need / seg
                px, py = ax + (bx - ax) * f, ay + (by - ay) * f
                break
            need -= seg
            px, py = bx, by
        # MIN_GAP_OK: never stand in the robot's way (the trail doubles back in a 1.5 m corridor)
        if math.hypot(px - self.pose[0], py - self.pose[1]) < 1.0:
            for tx_, ty_ in reversed(self.trail):
                if math.hypot(tx_ - self.pose[0], ty_ - self.pose[1]) >= 1.0:
                    px, py = tx_, ty_
                    break
        p = self.people[self.rescue_pid]
        p['x'], p['y'] = px, py
        if now - self.last_move > 0.25:
            self.last_move = now
            self._move_person(self.rescue_pid, px, py)


def directions_text(pts):
    """Turn a list of (x, y) points into spoken-style directions: 'Walk EAST 6 m, turn left ...'"""
    if len(pts) < 2:
        return 'You are already at the exit.'
    vec = {'NORTH': (0, 1), 'EAST': (1, 0), 'SOUTH': (0, -1), 'WEST': (-1, 0)}
    legs = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        dx, dy = x1 - x0, y1 - y0
        d = ('EAST' if dx > 0 else 'WEST') if abs(dx) >= abs(dy) else ('NORTH' if dy > 0 else 'SOUTH')
        L = math.hypot(dx, dy)
        if legs and legs[-1][0] == d:
            legs[-1][1] += L
        else:
            legs.append([d, L])
    while len(legs) > 1:
        short = [i for i, l in enumerate(legs) if l[1] < 1.5]
        if not short:
            break
        i = short[0]
        j = i - 1 if i > 0 else i + 1
        legs[j][1] += legs[i][1]
        del legs[i]
        k = 1
        while k < len(legs):
            if legs[k][0] == legs[k - 1][0]:
                legs[k - 1][1] += legs[k][1]
                del legs[k]
            else:
                k += 1
    out = []
    prev = None
    for d, L in legs:
        m = max(1, int(round(L)))
        if prev is None:
            out.append(f'walk {d} for {m} m')
        else:
            ax, ay = vec[prev]
            bx, by = vec[d]
            cross = ax * by - ay * bx
            turn = 'turn left' if cross > 0 else ('turn right' if cross < 0 else 'turn around')
            out.append(f'{turn} and walk {d} for {m} m')
        prev = d
    return 'Follow the robot: ' + ', then '.join(out) + ', then you are at the tunnel EXIT.'
