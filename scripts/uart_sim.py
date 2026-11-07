#!/usr/bin/env python3
"""Run the SoC model with its UART on a pty, and drive it with host/cnn_host.py.
   uart_sim.py <Vsoc_top> <n_images>"""
import os
import subprocess
import sys

sim, n = sys.argv[1], sys.argv[2]
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
p = subprocess.Popen([sim, '+pty', '+sw=0', '+uart_div=16', '+cycles=4000000000'],
                     stdout=subprocess.PIPE, text=True)
line = p.stdout.readline()
assert line.startswith('UART pty:'), line
port = line.split(':', 1)[1].strip()
print('SoC model UART on', port, flush=True)
host_py = os.path.join(root, 'host', 'cnn_host.py')
st = subprocess.run([sys.executable, host_py, '--port', port, '--timeout', '60', 'selftest'])
if st.returncode == 0:
    st = subprocess.run([sys.executable, os.path.join(root, 'host', 'test_draw_digit.py'), '--port', port,
                         '--timeout', '60'])
if st.returncode:
    p.kill()
    sys.exit(1)
host = subprocess.run([sys.executable, os.path.join(root, 'host', 'cnn_host.py'), '--port', port,
                       '--timeout', '60', '--end-sim', 'mnist', '-n', n, '--start', '9900'])
if host.returncode:
    p.kill()                     # the host gave up, so nothing will end the simulation
out, _ = p.communicate(timeout=600)
print(out, end='')
sys.exit(host.returncode or p.returncode)
