"""A picture of the placed and routed fabric (SVG), like Vivado's device view.

Tiles are grey squares with their four BLE slots inside (filled when used: blue = LUT only,
orange = LUT + flip-flop). Every used wire is a short line from its tile toward the neighbour it
feeds, coloured per net. Pads in use are marked around the edge with their port names.
"""
import colorsys

from device import DX, DY


def svg(r, path):
    dev, rr, pl = r.dev, r.rr, r.place
    S = 90                   # tile pitch
    M = 130                  # margin
    T = 54                   # tile size
    Wd = M * 2 + S * dev.NX
    Ht = M * 2 + S * dev.NY

    def tx(x):
        return M + x * S + (S - T) / 2

    def ty(y):                # y = 0 at the bottom, as in device.py
        return M + (dev.NY - 1 - y) * S + (S - T) / 2

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{Wd}" height="{Ht}" viewBox="0 0 {Wd} {Ht}" '
           'font-family="sans-serif">', f'<rect width="{Wd}" height="{Ht}" fill="white"/>',
           f'<text x="{M}" y="30" font-size="18">{r.netlist.top}: {len(r.packed.bles)} BLEs, '
           f'{sum(1 for t in r.trees.values() for n in t if rr.kind(n) == "wire")} wires, '
           f'fabric clock {dev.host_mhz / r.div:.1f} MHz</text>']
    for y in range(dev.NY):
        for x in range(dev.NX):
            out.append(f'<rect x="{tx(x)}" y="{ty(y)}" width="{T}" height="{T}" fill="#eee" stroke="#999"/>')
    used = {}
    for i, (x, y, k) in enumerate(pl.loc):
        used[(x, y, k)] = r.packed.bles[i]
    for (x, y, k), b in used.items():
        cx = tx(x) + 4 + (k % 2) * 25
        cy = ty(y) + 4 + (k // 2) * 25
        out.append(f'<rect x="{cx}" y="{cy}" width="21" height="21" fill="{"#f0a030" if b.ff else "#4a90d9"}">'
                   f'<title>{b.name}</title></rect>')
    # wires: from tile centre edge toward the neighbour, offset by track
    nets = list(r.trees)
    for ni, n in enumerate(nets):
        h = (ni * 0.618) % 1.0
        rgb = colorsys.hsv_to_rgb(h, 0.8, 0.75)
        col = '#%02x%02x%02x' % tuple(int(c * 255) for c in rgb)
        name = r.packed.net_names.get(n, str(n))
        for node in r.trees[n]:
            if rr.kind(node) != 'wire':
                continue
            x, y, d, t = rr.wire_loc(node)
            cx, cy = tx(x) + T / 2, ty(y) + T / 2
            off = (t - (dev.W - 1) / 2) * 2.5 + (8 if d in (0, 1) else -8)   # N/E and S/W apart
            if d in (0, 2):
                x0 = x1 = cx + off
                y0 = cy - DY[d] * T / 2
                y1 = cy - DY[d] * (S - T / 2)
            else:
                y0 = y1 = cy + off
                x0 = cx + DX[d] * T / 2
                x1 = cx + DX[d] * (S - T / 2)
            out.append(f'<line x1="{x0}" y1="{y0}" x2="{x1}" y2="{y1}" stroke="{col}" stroke-width="2">'
                       f'<title>{name}</title></line>')
    for port, p in pl.pad.items():
        s, x, y, t = dev.pad_loc(p)
        cx, cy = tx(x) + T / 2, ty(y) + T / 2
        off = (t - (dev.W - 1) / 2) * 2.5 + (8 if s in (0, 1) else -8)
        if s in (0, 2):
            px, py = cx + off, cy - DY[s] * (S - T / 2 + 6 + (t % 2) * 40)   # stagger neighbouring labels
            rot = -90
        else:
            px, py = cx + DX[s] * (S - T / 2 + 6), cy + off
            rot = 0
        anchor = 'end' if s in (3, 2) else 'start'
        if s == 2:
            anchor = 'start'
        out.append(f'<circle cx="{px}" cy="{py}" r="3" fill="black"/>')
        out.append(f'<text x="{px}" y="{py + 3}" font-size="9" text-anchor="{anchor}" '
                   f'transform="rotate({90 if s == 2 else rot if s == 0 else 0} {px} {py})">&#160;{port}&#160;</text>')
    out.append('</svg>')
    with open(path, 'w') as f:
        f.write('\n'.join(out))
