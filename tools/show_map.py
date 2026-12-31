import os, re
from collections import deque

H = os.path.expanduser('~/HELIOS')
CELL, N, ORG = 1.5, 15, 10.5     # 15x15 cells of 1.5 m; cell (0,0) centre = (-10.5, +10.5)

# keep these equal to the launch file
ROBOTS = {'1': (0.0, -9.0), '2': (-1.8, -9.0), '3': (1.8, -9.0)}
ROCK = (0.0, -3.5)
MINERS = {'W': (-3.2, 3.5), 'E': (9.4, 1.5)}

def cell(x, y):
    return round((ORG - y) / CELL), round((x + ORG) / CELL)

def load_grid():
    t = open(f'{H}/worlds/helios_tunnel.sdf').read()
    g = [['.'] * N for _ in range(N)]
    for name, body in re.findall(r'<model name="([^"]+)">(.*?)</model>', t, re.S):
        if name.startswith('wall_'):
            x, y = [float(v) for v in re.search(r'<pose>([^<]+)</pose>', body).group(1).split()[:2]]
            r, c = cell(x, y)
            g[r][c] = '#'
    return g

def bfs(g, start, goal, blocked=()):
    q, prev = deque([start]), {start: None}
    while q:
        cur = q.popleft()
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = prev[cur]
            return path[::-1]
        r, c = cur
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            n = (r + dr, c + dc)
            if (0 <= n[0] < N and 0 <= n[1] < N and g[n[0]][n[1]] != '#'
                    and n not in blocked and n not in prev):
                prev[n] = cur
                q.append(n)
    return None

g = load_grid()
view = [row[:] for row in g]
for k, p in {**ROBOTS, 'X': ROCK, **MINERS}.items():
    r, c = cell(*p)
    if g[r][c] == '#':
        print(f'PROBLEM: {k} at {p} is inside a wall (row {r}, col {c})')
    view[r][c] = k
print(' ' * 13 + ''.join(f'{c % 10} ' for c in range(N)))
for r in range(N):
    print(f'row{r:2d} y={ORG - CELL * r:6.1f} ' + ' '.join(view[r]))
print('col 0 is x=-10.5, step 1.5.   1,2,3 robots   X rockfall   W/E miners')

start, rock = cell(*ROBOTS['1']), cell(*ROCK)
for k, p in MINERS.items():
    goal = cell(*p)
    free, cut = bfs(g, start, goal), bfs(g, start, goal, blocked={rock})
    print(f'miner {k}: path without rockfall = {len(free) - 1 if free else None} cells | '
          f'with rockfall blocking = {len(cut) - 1 if cut else "UNREACHABLE"} cells')
