"""Linux-side helpers for the tests: the test keys, and bringing an unmodified wireguard-go
interface up and down with ip(8) and wg(8)."""
import base64
import os
import subprocess
import tempfile
import time

KEYS = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'keys')


def key(name):
    """A TEST-ONLY private key from wg/keys (raw 32 bytes)."""
    return base64.b64decode(open(os.path.join(KEYS, f'TEST-ONLY-{name}.key')).read())


def b64(b):
    return base64.b64encode(b).decode()


def sh(*cmd, check=True):
    return subprocess.run(cmd, check=check, capture_output=True, text=True)


def wggo_up(ifname, listen, peer_pub, endpoint, addr, allowed, priv_name='peer', keepalive=0):
    """Start wireguard-go on ifname (a TUN device) and configure it with wg(8)."""
    wggo_down(ifname)
    env = dict(os.environ, WG_I_PREFER_BUGGY_USERSPACE_TO_POLISHED_KMOD='1', LOG_LEVEL='error')
    subprocess.run(['wireguard-go', ifname], env=env, check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)   # it forks: no pipes
    for _ in range(50):
        if os.path.exists(f'/var/run/wireguard/{ifname}.sock'):
            break
        time.sleep(0.05)
    with tempfile.NamedTemporaryFile('w', delete=False) as f:
        f.write(b64(key(priv_name)) + '\n')
    try:
        args = ['wg', 'set', ifname, 'private-key', f.name, 'listen-port', str(listen),
                'peer', b64(peer_pub), 'allowed-ips', allowed]
        if endpoint:
            args += ['endpoint', endpoint]
        if keepalive:
            args += ['persistent-keepalive', str(keepalive)]
        sh(*args)
    finally:
        os.unlink(f.name)
    sh('ip', 'addr', 'add', addr + '/24', 'dev', ifname)
    sh('ip', 'link', 'set', ifname, 'up')


def wggo_down(ifname):
    sh('ip', 'link', 'del', ifname, check=False)
    sock = f'/var/run/wireguard/{ifname}.sock'
    for _ in range(50):
        if not os.path.exists(sock):
            break
        time.sleep(0.05)


def wg_show(ifname):
    """`wg show IF dump` peer lines as dicts."""
    out = sh('wg', 'show', ifname, 'dump').stdout.strip().splitlines()[1:]
    keys = ('pub', 'psk', 'endpoint', 'allowed', 'handshake', 'rx', 'tx', 'keepalive')
    return [dict(zip(keys, line.split('\t'))) for line in out]
