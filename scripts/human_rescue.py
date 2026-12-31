"""Human rescue team: when robots cannot reach a miner, two rescuers enter at the portal,
follow the route to the nearest robot, walk the rest on foot, and walk the miner out."""
import os, re, time, json, math, heapq, threading, subprocess
H = os.path.expanduser('~/HELIOS')
WORLD, LOG = 'helios_world', H + '/alerts.log'
ROBOTS = ['helios_robot', 'helios_robot2', 'helios_robot3', 'helios_robot4']
MIN_ALERTS, SPEED, GAP, TICK = 6, 0.9, 1.0, 0.6
OUT = (7, -1)
SLOT = [0]
RE_UNREACH = re.compile(r'(miner_\d+) at \((-?[\d.]+),(-?[\d.]+)\) cannot be reached')
RE_SAFE = re.compile(r'SAFE: (miner_\d+)')
RE_TRAP = re.compile(r'(miner_\d+) is TRAPPED at \((-?[\d.]+),(-?[\d.]+)\)')
RE_NOWAY = re.compile(r'found NO safe way out for (miner_\d+)')
RE_WEDGE = re.compile(r'wedged while leading (miner_\d+)\. \1 waits at \((-?[\d.]+),(-?[\d.]+)\)')

def c2w(c): return (-10.5 + 1.5 * c[0], -10.5 + 1.5 * c[1])
def w2c(x, y): return (round((x + 10.5) / 1.5), round((y + 10.5) / 1.5))

def load_free():
    src = open(H + '/worlds/' + __import__('os').environ.get('HELIOS_WORLD', 'helios_silkyara') + '.sdf').read()
    blocked = set()
    for m in re.finditer(r'<model name="(?:wall|debris|rockfall)_\d+_\d+">.*?<pose>\s*(\S+)\s+(\S+)', src, re.S):
        blocked.add(w2c(float(m.group(1)), float(m.group(2))))
    free = {(c, r) for c in range(15) for r in range(15) if (c, r) not in blocked}
    free |= {(c, -1) for c in range(5, 10)}
    return free

def route(free, a, b):
    D, P, pq = {a: 0}, {}, [(0, a)]
    while pq:
        d, u = heapq.heappop(pq)
        if u == b: break
        if d > D[u]: continue
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            v = (u[0] + dc, u[1] + dr)
            if v in free and d + 1 < D.get(v, 1e9):
                D[v] = d + 1; P[v] = u; heapq.heappush(pq, (d + 1, v))
    if b not in D: return None
    out = [b]
    while out[-1] != a: out.append(P[out[-1]])
    return out[::-1]

def snap(free, x, y):
    c = w2c(x, y)
    return c if c in free else min(free, key=lambda f: (f[0] - c[0]) ** 2 + (f[1] - c[1]) ** 2)

def at(pts, s):
    for i in range(len(pts) - 1):
        l = math.dist(pts[i], pts[i + 1])
        if s <= l:
            t = s / l if l else 0.0
            return (pts[i][0] + t * (pts[i + 1][0] - pts[i][0]), pts[i][1] + t * (pts[i + 1][1] - pts[i][1]),
                    math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]))
        s -= l
    return (pts[-1][0], pts[-1][1], 0.0)

def alert(text):
    line = f'{time.strftime("%H:%M:%S", time.gmtime())} {text}'
    with open(LOG, 'a') as f: f.write(line + '\n')
    print(line, flush=True)

def set_pose(name, x, y, yaw=0.0):
    req = (f'name: "{name}", position: {{x: {x:.3f}, y: {y:.3f}, z: 0.0}}, '
           f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.4f}, w: {math.cos(yaw / 2):.4f}}}')
    return subprocess.Popen(['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
                             '--reptype', 'gz.msgs.Boolean', '--timeout', '800', '--req', req],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

# A rescuer drawn as a person: (shape, height z, size x, size y, size z, colour r g b)
PARTS = [
    ('cyl', 0.40, 0.30, 0.30, 0.80, (0.10, 0.15, 0.45)),   # legs: dark blue
    ('cyl', 1.15, 0.42, 0.42, 0.70, (1.00, 0.50, 0.00)),   # hi-vis vest: orange
    ('cyl', 1.15, 0.44, 0.44, 0.08, (0.95, 0.95, 0.80)),   # reflective stripe
    ('sph', 1.62, 0.26, 0.26, 0.26, (0.95, 0.75, 0.60)),   # head
    ('sph', 1.76, 0.32, 0.32, 0.20, (1.00, 1.00, 1.00)),   # white helmet
]
HUM = [None]
def show(cur):
    if HUM[0] is None: return
    try:
        from visualization_msgs.msg import Marker, MarkerArray
        arr = MarkerArray()
        for i, (nm, (x, y)) in enumerate(cur.items()):
            if not nm.startswith('rescuer'): continue
            shapes = {'cyl': Marker.CYLINDER, 'sph': Marker.SPHERE}
            for k, (shape, z, sx, sy, sz, col) in enumerate(PARTS):
                m = Marker(); m.header.frame_id = 'world'; m.ns = 'human_team'; m.id = 10 * i + k
                m.action = Marker.ADD; m.pose.orientation.w = 1.0; m.lifetime.sec = 2
                m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
                m.type = shapes[shape]; m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
                m.color.r, m.color.g, m.color.b, m.color.a = col[0], col[1], col[2], 1.0
                arr.markers.append(m)
            t = Marker(); t.header.frame_id = 'world'; t.ns = 'human_team'; t.id = 10 * i + 9
            t.action = Marker.ADD; t.pose.orientation.w = 1.0; t.lifetime.sec = 2
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y, 2.25
            t.type = Marker.TEXT_VIEW_FACING; t.scale.z = 0.5
            t.text = nm.replace('_', ' ').upper()
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 1.0, 1.0, 1.0
            arr.markers.append(t)
        HUM[0].publish(arr)
    except Exception:
        pass

def walk(order, pts):
    L = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
    s, mx = 0.0, max(o for _, o in order)
    while s < L + mx + 0.01:
        t0 = time.time(); procs = []
        cur = {}
        for nm, off in order:
            x, y, yaw = at(pts, max(0.0, min(L, s - off)))
            cur[nm] = (x, y)
            procs.append(set_pose(nm, x, y, yaw))
        show(cur)
        for p in procs:
            try: p.wait(timeout=6)
            except Exception: p.kill()
        s += SPEED * TICK
        time.sleep(max(0.0, TICK - (time.time() - t0)))

def rescue(free, poses, pub, pid, mx, my):
    rob = min(poses, key=lambda n: math.dist(poses[n], (mx, my)))
    rc, mc = snap(free, *poses[rob]), snap(free, mx, my)
    a, b = route(free, OUT, rc), route(free, rc, mc)
    if not a or not b:
        alert(f'ALERT: human team found no walking route to {pid}.'); return
    pts = [c2w(c) for c in a + b[1:]] + [(mx, my)]
    alert(f'HUMAN TEAM: entering the tunnel behind {rob} to reach {pid} at ({mx:.1f},{my:.1f}), '
          f'{len(pts) * 1.5:.0f} m on foot.')
    walk([('rescuer_1', 0.0), ('rescuer_2', GAP)], pts)
    alert(f'HUMAN TEAM: reached {pid}. He is alive and follows the team out.')
    time.sleep(3)
    walk([('rescuer_1', 0.0), (pid, GAP), ('rescuer_2', 2 * GAP)], pts[::-1])
    sx, sy = 5.0 + 1.5 * SLOT[0], -13.0
    SLOT[0] += 1
    try: set_pose(pid, sx, sy).wait(timeout=6)
    except Exception: pass
    pub(json.dumps({'type': 'SAFE', 'id': pid, 'from': 'human_team', 'x': sx, 'y': sy}))
    alert(f'SAFE: {pid} has been led to the tunnel exit by the HUMAN RESCUE TEAM. Rescue complete.')

def monitor(free, poses, pub):
    for i, (x, y) in enumerate([(0.0, -12.0), (0.6, -12.6)]):
        subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', H + '/models/miner/model.sdf',
                        '-name', f'rescuer_{i + 1}', '-x', str(x), '-y', str(y), '-z', '0.0'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print('human team ready outside the portal; waiting for an unreachable miner', flush=True)
    wedge = {}
    noway = {}
    cnt, last, safe, done = {}, {}, set(), set()
    f = open(LOG)
    while True:
        line = f.readline()
        if not line:
            time.sleep(1.0); continue
        m = RE_SAFE.search(line)
        if m: safe.add(m.group(1))
        m = RE_UNREACH.search(line)
        if m:
            pid = m.group(1); cnt[pid] = cnt.get(pid, 0) + 1
            last[pid] = (float(m.group(2)), float(m.group(3)))
            if cnt[pid] >= MIN_ALERTS and pid not in safe and pid not in done and poses:
                done.add(pid)
                rescue(free, poses, pub, pid, *last[pid])
        m2 = RE_TRAP.search(line)
        if m2:
            last[m2.group(1)] = (float(m2.group(2)), float(m2.group(3)))
        m3 = RE_NOWAY.search(line)
        if m3:
            pid = m3.group(1); noway[pid] = noway.get(pid, 0) + 1
            if noway[pid] >= 2 and pid not in safe and pid not in done and poses and pid in last:
                done.add(pid)
                rescue(free, poses, pub, pid, *last[pid])
        m = RE_WEDGE.search(line)
        if m:
            pid = m.group(1); wedge[pid] = wedge.get(pid, 0) + 1
            last[pid] = (float(m.group(2)), float(m.group(3)))
            if wedge[pid] >= 3 and pid not in safe and pid not in done and poses:
                done.add(pid)
                rescue(free, poses, pub, pid, *last[pid])

if __name__ == '__main__':
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    free = load_free(); poses = {}
    rclpy.init(); node = Node('human_rescue')
    for n in ROBOTS:
        node.create_subscription(Odometry, f'/model/{n}/pose_gt',
                                 lambda m, n=n: poses.__setitem__(n, (m.pose.pose.position.x, m.pose.pose.position.y)),
                                 qos_profile_sensor_data)
    ev = node.create_publisher(String, '/swarm/events', 10)
    from visualization_msgs.msg import MarkerArray
    HUM[0] = node.create_publisher(MarkerArray, '/helios/humans', 10)
    threading.Thread(target=monitor, args=(free, poses, lambda t: ev.publish(String(data=t))), daemon=True).start()
    rclpy.spin(node)
