#!/usr/bin/env python3
"""The DDR2 boot loader's UART path, end to end (guide 37): start a SoC model whose DDR2 starts
empty (make sim DDR_LOAD=uart), send it a program image with host/load_ddr.py over TCP, and wait
for the program to pass.   ddr_uart_sim.py <Vsoc_top> <image> <tcp port>"""
import os
import subprocess
import sys

sim, image, port = sys.argv[1], sys.argv[2], sys.argv[3]
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
p = subprocess.Popen([sim, f'+tcp={port}', '+uart_div=16', '+cycles=200000000'],
                     stdout=subprocess.PIPE, text=True)
line = p.stdout.readline()
assert line.startswith('UART tcp:'), line
host = subprocess.run([sys.executable, os.path.join(root, 'host', 'load_ddr.py'), image,
                       '--port', f'socket://127.0.0.1:{port}', '--timeout', '120'])
if host.returncode:
    p.kill()                     # nothing will end the simulation
out, _ = p.communicate(timeout=1800)
print(out, end='')
ok = host.returncode == 0 and p.returncode == 0 and 'no image in DDR2' in out
print('DDR UART LOAD', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
