import os, re, random
from collections import deque
ATMOSPHERE = True
TERRAIN = True
EXTRA_ROCKFALLS = True
HEADLIGHTS = False
MINER_LAMPS = False
H = os.path.expanduser('~/HELIOS')
random.seed(7)
free = set()
def hline(r, c0, c1):
    for c in range(c0, c1 + 1): free.add((c, r))
def vline(c, r0, r1):
    for r in range(r0, r1 + 1): free.add((c, r))
hline(1, 1, 13); free.add((7, 0)); vline(7, 1, 13)
vline(2, 1, 10); hline(8, 2, 7); hline(10, 2, 7)
vline(12, 1, 12); hline(12, 7, 12); hline(6, 7, 12)
for cell in [(4,2),(4,3),(10,2),(10,3),(10,5),(3,5),(4,5),(8,13)]: free.add(cell)
vline(5, 11, 13); vline(3, 11, 13); vline(10, 7, 9)
debris = {(7, 4), (7, 5)}
extra = {(10, 12), (4, 8), (10, 4)}
free -= debris | extra
mcells = [(4, 5), (10, 5), (7, 9), (5, 13), (12, 9), (7, 13)]
def xy(c, r): return round(-10.5 + 1.5 * c, 2), round(-10.5 + 1.5 * r, 2)
def bfs(start, cells):
    d = {start: 0}; q = deque([start])
    while q:
        c, r = q.popleft()
        for dc, dr in ((1,0),(-1,0),(0,1),(0,-1)):
            n = (c + dc, r + dr)
            if n in cells and n not in d: d[n] = d[(c, r)] + 1; q.append(n)
    return d
D = bfs((7, 0), free)
assert all(m in D for m in mcells), 'a miner is NOT reachable - nothing written'
assert len(D) == len(free), 'some tunnel cells are cut off - nothing written'
print('MAP (north at top):  # wall  . tunnel  X collapse  R extra rockfall  P portal  1-6 miners')
mc = {m: i + 1 for i, m in enumerate(mcells)}
for r in range(14, -1, -1):
    print(''.join(str(mc[(c, r)]) if (c, r) in mc else 'P' if (c, r) == (7, 0) else 'X' if (c, r) in debris else 'R' if (c, r) in extra else '.' if (c, r) in free else '#' for c in range(15)))
for i, m in enumerate(mcells):
    print(f'miner_{i+1} at {xy(*m)}: {D[m]*1.5:.1f} m from the portal')

ROCK_TEXTURE = True
def _png(path, arr):
    import zlib, struct
    h, w, _ = arr.shape
    raw = b''.join(b'\x00' + arr[i].tobytes() for i in range(h))
    def chunk(t, d):
        return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    open(path, 'wb').write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                           + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))
def _noise(n, seed, octaves, base):
    import numpy as np
    rng = np.random.RandomState(seed); out = np.zeros((n, n)); amp = 1.0; tot = 0.0
    for o in range(octaves):
        k = base * 2 ** o
        g = rng.rand(k + 1, k + 1)
        xs = np.linspace(0, k, n, endpoint=False); i = xs.astype(int); f = xs - i
        fx = f[None, :]; fy = f[:, None]
        a = g[np.ix_(i, i)]; b = g[np.ix_(i, i + 1)]; c = g[np.ix_(i + 1, i)]; d = g[np.ix_(i + 1, i + 1)]
        out += amp * (a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy)
        tot += amp; amp *= 0.55
    return out / tot
def gen_textures():
    import numpy as np
    d = H + '/textures'; os.makedirs(d, exist_ok=True); n = 256
    def make(name, base, seed, crack, speck):
        v = _noise(n, seed, 5, 4)
        shade = 0.45 + 1.1 * v
        if crack:
            c = _noise(n, seed + 10, 4, 6)
            shade = shade * np.where(np.abs(c - 0.5) < 0.025, 0.35, 1.0)
        if speck:
            shade = shade * (0.85 + 0.3 * _noise(n, seed + 20, 2, 32))
        arr = np.clip(np.array(base, dtype=float)[None, None, :] * shade[..., None], 0, 255).astype(np.uint8)
        _png(d + '/' + name, arr)
    make('rock.png', (96, 90, 84), 1, True, False)
    make('dirt.png', (112, 92, 70), 3, False, True)
    make('rubble.png', (128, 90, 54), 5, True, True)
TEXMAP = {'0.35 0.35 0.4 1': 'rock.png', '0.33 0.33 0.38 1': 'rock.png',
          '0.45 0.30 0.15 1': 'rubble.png', '0.55 0.55 0.5 1': 'dirt.png'}
def MAT(col):
    if ROCK_TEXTURE and col in TEXMAP:
        return ('<material><ambient>%s</ambient><diffuse>%s</diffuse><pbr><metal><albedo_map>file://%s/textures/%s'
                '</albedo_map><roughness>0.95</roughness><metalness>0.0</metalness></metal></pbr></material>') % (col, col, H, TEXMAP[col])
    return '<material><ambient>%s</ambient><diffuse>%s</diffuse></material>' % (col, col)
if ROCK_TEXTURE: gen_textures()
MAT_ROUND = MAT('0.33 0.33 0.38 1')
def box_model(name, x, y, z, sx, sy, sz, rpy, col, coll=True, transp=None):
    c = f'<collision name="collision"><geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry></collision>\n' if coll else ''
    t = f'<transparency>{transp}</transparency>' if transp else ''
    return (f'<model name="{name}">\n<static>true</static>\n<link name="link">\n{c}<visual name="visual">\n<geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box></geometry>\n{MAT(col)}{t}\n</visual>\n<pose>{x:g} {y:g} {z:g} {rpy[0]:g} {rpy[1]:g} {rpy[2]:g}</pose>\n</link>\n</model>\n\n')
def bump_model(name, x, y, vertical):
    rpy = '0 1.5708 0' if vertical else '1.5708 0 0'
    g = '<geometry><cylinder><radius>2.5</radius><length>1.4</length></cylinder></geometry>'
    return (f'<model name="{name}">\n<static>true</static>\n<link name="link">\n<collision name="collision">{g}</collision>\n<visual name="visual">{g}<material><ambient>0.30 0.27 0.23 1</ambient><diffuse>0.30 0.27 0.23 1</diffuse></material></visual>\n<pose>{x:g} {y:g} -2.46 {rpy}</pose>\n</link>\n</model>\n\n')
def heap_model(name, x, y, z0):
    v = ''
    for k in range(5):
        sx, sy, sz = random.uniform(.5, .9), random.uniform(.5, .9), random.uniform(.35, .6)
        col = random.choice(['0.30 0.25 0.20 1', '0.22 0.20 0.18 1', '0.40 0.32 0.22 1'])
        v += (f'<visual name="r{k}"><pose>{random.uniform(-.45,.45):.2f} {random.uniform(-.45,.45):.2f} {sz/2 + random.uniform(0,.25):.2f} {random.uniform(-.4,.4):.2f} {random.uniform(-.4,.4):.2f} {random.uniform(0,3.1):.2f}</pose>'
              f'<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry><material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>\n')
    return f'<model name="{name}">\n<static>true</static>\n<link name="link">\n{v}<pose>{x:g} {y:g} {z0} 0 0 0</pose>\n</link>\n</model>\n\n'
def round_model(name, x, y):
    g = '<geometry><cylinder><radius>0.75</radius><length>2.5</length></cylinder></geometry>'
    return (f'<model name="{name}">\n<static>true</static>\n<link name="link">\n<collision name="collision">{g}</collision>\n<visual name="visual">{g}{MAT_ROUND}</visual>\n<pose>{x:g} {y:g} 1.25 0 0 0</pose>\n</link>\n</model>\n\n')
src = open(H + '/worlds/helios_tunnel.sdf').read()
wall_re = re.compile(r'<model name="wall_\d+_\d+">.*?</model>\n?', re.S)
assert len(wall_re.findall(src)) > 100, 'old walls not found - nothing written'
body = wall_re.sub('', src)
assert body.count('</world>') == 1, 'unexpected world file - nothing written'
parts = []
if ROCK_TEXTURE:
    _v = ''
    for (_c, _r) in sorted(free):
        _x, _y = xy(_c, _r)
        _v += '<visual name="d%d_%d"><pose>%g %g 0.002 0 0 0</pose><geometry><box><size>1.5 1.5 0.004</size></box></geometry>%s</visual>\n' % (_c, _r, _x, _y, MAT('0.55 0.55 0.5 1'))
    parts.append('<model name="dirt_floor">\n<static>true</static>\n<link name="link">\n' + _v + '</link>\n</model>\n\n')
for r in range(15):
    for c in range(15):
        if (c, r) in free: continue
        x, y = xy(c, r); R = 14 - r
        if (c, r) in debris or (c, r) in extra:
            nm = f'debris_{R}_{c}' if (c, r) in debris else f'rockfall_{R}_{c}'
            parts.append(box_model(nm, x, y, 0.8, 1.5, 1.5, 1.6, (0, 0, 0), '0.45 0.30 0.15 1'))
            if ATMOSPHERE: parts.append(heap_model(f'heap_{R}_{c}', x, y, 1.6))
        else:
            o = lambda dc, dr: (c + dc, r + dr) in free
            if (o(0,1) and o(1,0)) or (o(0,1) and o(-1,0)) or (o(0,-1) and o(1,0)) or (o(0,-1) and o(-1,0)):
                parts.append(round_model(f'wall_{R}_{c}', x, y))
            else:
                parts.append(box_model(f'wall_{R}_{c}', x, y, 1.25, 1.5, 1.5, 2.5, (0, 0, 0), '0.35 0.35 0.4 1'))
if TERRAIN:
    skip = {(c, 1) for c in range(4, 11)} | {(7, 0)} | set(mcells)
    n = 0
    for (c, r) in sorted(free):
        if (c, r) in skip: continue
        for _ in range(random.choice([0, 1, 1, 2])):
            x, y = xy(c, r); x += random.uniform(-.5, .5); y += random.uniform(-.5, .5)
            h = random.uniform(.025, .04)
            parts.append(box_model(f'pebble_{n}', x, y, h / 2, random.uniform(.10, .28), random.uniform(.08, .20), h, (0, 0, random.uniform(0, 3.1)), random.choice(['0.30 0.28 0.25 1', '0.22 0.20 0.18 1'])))
            n += 1
    bumps = [((2, 3), True), ((2, 6), True), ((12, 5), True), ((12, 8), True), ((9, 6), False), ((5, 10), False), ((7, 11), True)]
    for k, ((c, r), vert) in enumerate(bumps):
        assert (c, r) in free and (c, r) not in mcells, 'bad bump cell'
        x, y = xy(c, r); parts.append(bump_model(f'bump_{k}', x, y, vert))
    print(f'terrain: {n} small stones + {len(bumps)} climbable humps (6 cm)')
if ATMOSPHERE:
    for k, (c, r) in enumerate([(7, 2), (7, 3), (2, 4), (12, 7), (8, 12)]):
        x, y = xy(c, r)
        parts.append(box_model(f'seep_{k}', x + .1, y - .1, 0.003, 0.9, 0.6, 0.004, (0, 0, 0.3 * k), '0.05 0.12 0.2 1', coll=False, transp=0.35))
    for i, (c, r) in enumerate([(5, 1), (9, 1), (2, 4), (12, 4), (7, 8), (10, 6)]):
        x, y = xy(c, r)
        parts.append(f'<light type="point" name="lamp_{i}">\n<pose>{x:g} {y:g} 2.2 0 0 0</pose>\n<diffuse>1 0.78 0.42 1</diffuse>\n<specular>0.3 0.25 0.15 1</specular>\n<attenuation><range>6</range><constant>0.3</constant><linear>0.12</linear><quadratic>0.04</quadratic></attenuation>\n<cast_shadows>false</cast_shadows>\n</light>\n\n')
    parts.append('<model name="exit_sign">\n<static>true</static>\n<link name="link">\n<visual name="visual">\n<geometry><box><size>1.0 0.08 0.3</size></box></geometry>\n<material><ambient>0 0.6 0.2 1</ambient><diffuse>0 0.6 0.2 1</diffuse><emissive>0 1 0.3 1</emissive></material>\n</visual>\n<pose>0 -10.9 2.0 0 0 0</pose>\n</link>\n</model>\n\n')
    parts.append('<light type="point" name="exit_glow">\n<pose>0 -11.6 1.2 0 0 0</pose>\n<diffuse>0.7 0.9 1 1</diffuse>\n<specular>0.2 0.2 0.2 1</specular>\n<attenuation><range>9</range><constant>0.3</constant><linear>0.08</linear><quadratic>0.02</quadratic></attenuation>\n<cast_shadows>false</cast_shadows>\n</light>\n\n')
    parts.append(box_model('outside_ground', 0, -13.4, -0.1, 18, 4.3, 0.2, (0, 0, 0), '0.55 0.55 0.5 1'))
    new_scene = '<scene><ambient>0.06 0.06 0.08 1</ambient><background>0.01 0.01 0.02 1</background><shadows>false</shadows></scene>'
    b2 = re.sub(r'<scene>.*?</scene>', new_scene, body, count=1, flags=re.S)
    assert b2 != body, 'scene block not found - nothing written'
    old = '<diffuse>0.8 0.8 0.8 1</diffuse>'
    assert body.find('<light name="maze_sun"') != -1 and b2.find(old) != -1, 'sun light not found - nothing written'
    body = b2.replace(old, '<diffuse>0.12 0.12 0.16 1</diffuse>', 1)
out = body.replace('</world>', ''.join(parts) + '</world>')
import xml.dom.minidom as md
md.parseString(out)
open(H + '/worlds/helios_maze3.sdf', 'w').write(out)
L = open(H + '/swarm_headless.launch.py').read()
mtxt = 'MINERS = [' + ', '.join(f"('miner_{i+1}', {xy(*m)[0]}, {xy(*m)[1]})" for i, m in enumerate(mcells)) + ']'
L2 = re.sub(r'MINERS = \[[^\]]*\]', mtxt, L, count=1)
assert L2 != L, 'MINERS line not found - launch not written'
L3 = L2.replace('ROCKFALL = (0.0, -4.0)', 'ROCKFALL = (0.0, -3.75)')
assert 'ROCKFALL = (0.0, -3.75)' in L3, 'ROCKFALL line not found'
L4 = L3.replace("'helios_tunnel.sdf'", "'helios_maze3.sdf'")
assert L4 != L3, 'world name not found in launch file'
open(H + '/swarm_maze3.launch.py', 'w').write(L4)
def set_light(path, name, snippet, on):
    s = open(path).read()
    s2 = re.sub(r'<light type="\w+" name="%s">.*?</light>\s*' % name, '', s, flags=re.S)
    if on:
        i = s2.find('</link>')
        assert i != -1, path + ': no link found'
        s2 = s2[:i] + snippet + '\n' + s2[i:]
    if s2 != s: open(path, 'w').write(s2)
head = '<light type="spot" name="headlight">\n<pose>0.28 0 0.12 0 0 0</pose>\n<diffuse>1 0.95 0.8 1</diffuse>\n<specular>0.2 0.2 0.2 1</specular>\n<attenuation><range>6</range><constant>0.4</constant><linear>0.1</linear><quadratic>0.02</quadratic></attenuation>\n<direction>1 0 -0.15</direction>\n<spot><inner_angle>0.25</inner_angle><outer_angle>0.7</outer_angle><falloff>1.0</falloff></spot>\n<cast_shadows>false</cast_shadows>\n</light>'
for rn in ['helios_robot', 'helios_robot2', 'helios_robot3', 'helios_robot4']:
    set_light(H + f'/models/{rn}/model.sdf', 'headlight', head, HEADLIGHTS)
lamp = '<light type="point" name="helmet_lamp">\n<pose>0 0 1.3 0 0 0</pose>\n<diffuse>1 0.9 0.5 1</diffuse>\n<specular>0.1 0.1 0.1 1</specular>\n<attenuation><range>2.5</range><constant>0.5</constant><linear>0.3</linear><quadratic>0.1</quadratic></attenuation>\n<cast_shadows>false</cast_shadows>\n</light>'
set_light(H + '/models/miner/model.sdf', 'helmet_lamp', lamp, MINER_LAMPS)
print('WORLD_AND_LAUNCH_WRITTEN')
