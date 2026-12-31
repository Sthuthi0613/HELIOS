import re, subprocess, os
LOG = os.path.expanduser('~/HELIOS/alerts.log')
OFFSET = 'x: -3, y: 0, z: 4'
def gz(srv, rt, req):
    subprocess.run(['gz', 'service', '-s', srv, '--reqtype', rt, '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '2000', '--req', req], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
cur = [None]
def follow(name, why):
    if cur[0] == name: return
    cur[0] = name
    gz('/gui/follow', 'gz.msgs.StringMsg', 'data: "%s"' % name)
    gz('/gui/follow/offset', 'gz.msgs.Vector3d', OFFSET)
    print('CAMERA >> following %s (%s)' % (name, why), flush=True)
W = re.compile(r'(miner_\d+) is TRAPPED at .*?(helios_robot\d*) is on the way')
R = re.compile(r'RESCUE: (helios_robot\d*) reached (miner_\d+)')
S = re.compile(r'SAFE: (miner_\d+)')
t = subprocess.Popen(['tail', '-n', '0', '-F', LOG], stdout=subprocess.PIPE, text=True)
print('auto camera ready - waiting for the first rescue', flush=True)
for line in t.stdout:
    m = W.search(line)
    if m: follow(m.group(2), 'going to %s' % m.group(1)); continue
    m = R.search(line)
    if m: follow(m.group(1), 'rescuing %s' % m.group(2)); continue
    if 'HUMAN TEAM: entering' in line: follow('rescuer_1', 'human rescue team'); continue
    m = S.search(line)
    if m: print('SAFE  >> %s is out' % m.group(1), flush=True)
