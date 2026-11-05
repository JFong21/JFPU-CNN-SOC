#!/usr/bin/env python3
"""Tiny VCD dumper for debugging: print chosen signals on cycles where a trigger is 1.
   vcdpeek.py file.vcd trigger sig1 sig2 ...   (names are suffixes of the full path)"""
import sys
path, trig, sigs = sys.argv[1], sys.argv[2], sys.argv[3:]
txt = open(path).read()
hdr, body = txt.split('$enddefinitions', 1)
scope, idmap = [], {}
for line in hdr.split('\n'):
    t = line.split()
    if not t: continue
    if t[0] == '$scope': scope.append(t[2])
    elif t[0] == '$upscope': scope.pop()
    elif t[0] == '$var':
        name = '.'.join(scope + [t[4]])
        for s in [trig] + sigs:
            if name.endswith('.' + s) and s not in idmap.values():
                idmap.setdefault(t[3], s)
cur, t = {}, 0
def show():
    if cur.get(trig) == 1:
        print(t, ' '.join(f'{s}={cur.get(s, "?"):x}' if isinstance(cur.get(s), int) else f'{s}=?' for s in sigs))
for line in body.split('\n'):
    if not line: continue
    if line[0] == '#':
        show(); t = int(line[1:]); continue
    if line[0] == 'b':
        v, i = line[1:].split()
    else:
        v, i = line[0], line[1:]
    if i in idmap:
        try: cur[idmap[i]] = int(v, 2)
        except ValueError: cur[idmap[i]] = -1
