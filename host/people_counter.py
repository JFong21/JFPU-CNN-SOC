"""People counting on top of the detector's boxes: the reference model of fw/counter.h.

Same integer arithmetic, same tie-breaking, same slot order, so the firmware and this model
agree track for track and crossing for crossing (fw/test_counter.py checks it). The host tools
use it to count on the PC, from the board's grids, when there's no board firmware to ask.

    c = Counter()
    c.set_line(80, 0, 80, 119)          # top to bottom: left to right across it is "in"
    for boxes in frames:                # [(score, x0, y0, x1, y1), ...] in frame pixels, x1/y1 exclusive
        for track_id, direction in c.update(boxes):
            print(track_id, direction)  # 'in' or 'out'
"""
import math

FRAME_W, FRAME_H = 160, 120
TRACKS = 8              # CNT_TRACKS
GATE = 24               # CNT_GATE, pixels a centre may move between frames
MISS = 4                # CNT_MISS, frames a track survives without a box
BAND = 3                # CNT_BAND, dead band either side of the line, pixels
BOX_MAX = 8             # fw/det_boxes.h BOX_MAX


def _clamp(v, hi):
    return 0 if v < 0 else hi if v > hi else v


class Track:
    __slots__ = ('id', 'cx', 'cy', 'side', 'miss')

    def __init__(self):
        self.id, self.cx, self.cy, self.side, self.miss = 0, 0, 0, 0, 0

    def as_tuple(self):
        return (self.id, self.cx, self.cy, self.side, self.miss)


class Counter:
    def __init__(self):
        self.t = [Track() for _ in range(TRACKS)]
        self.next_id = 1
        self.n_in = self.n_out = 0
        self.set_line(0, 0, 0, 0)

    @property
    def line(self):
        return (self.ax, self.ay, self.bx, self.by)

    def line_on(self):
        return (self.ax, self.ay) != (self.bx, self.by)

    def set_line(self, ax, ay, bx, by):
        self.ax, self.ay = _clamp(ax, FRAME_W - 1), _clamp(ay, FRAME_H - 1)
        self.bx, self.by = _clamp(bx, FRAME_W - 1), _clamp(by, FRAME_H - 1)
        dx, dy = self.bx - self.ax, self.by - self.ay
        self.thr = 2 * BAND * math.isqrt(dx * dx + dy * dy)
        for t in self.t:
            t.side = 0

    def side(self, cx, cy):
        """cx, cy in half pixels"""
        if not self.line_on():
            return 0
        s = (self.bx - self.ax) * (cy - 2 * self.ay) - (self.by - self.ay) * (cx - 2 * self.ax)
        return 1 if s > self.thr else -1 if s < -self.thr else 0

    def tracks(self):
        return sum(1 for t in self.t if t.id)

    def occupancy(self):
        return max(self.n_in - self.n_out, 0)

    def reset_counts(self):
        self.n_in = self.n_out = 0

    def update(self, boxes):
        """one frame's boxes -> [(track id, 'in' | 'out'), ...]"""
        boxes = list(boxes)[:BOX_MAX]
        cen = [(b[1] + b[3], b[2] + b[4]) for b in boxes]
        det_used = [False] * len(boxes)
        trk_used = [False] * TRACKS
        gate2 = (2 * GATE) ** 2
        events = []
        while True:
            best, bt, bd = gate2 + 1, -1, -1
            for i, t in enumerate(self.t):
                if not t.id or trk_used[i]:
                    continue
                for d, (x, y) in enumerate(cen):
                    if det_used[d]:
                        continue
                    d2 = (x - t.cx) ** 2 + (y - t.cy) ** 2
                    if d2 < best:
                        best, bt, bd = d2, i, d
            if bt < 0:
                break
            trk_used[bt] = det_used[bd] = True
            t = self.t[bt]
            t.cx, t.cy = cen[bd]
            t.miss = 0
            s = self.side(t.cx, t.cy)
            if s:
                if t.side and s != t.side and len(events) < TRACKS:
                    d = 'in' if t.side > 0 else 'out'
                    if d == 'in':
                        self.n_in += 1
                    else:
                        self.n_out += 1
                    events.append((t.id, d))
                t.side = s
        for i, t in enumerate(self.t):
            if t.id and not trk_used[i]:
                t.miss += 1
                if t.miss > MISS:
                    t.id = 0
        for d, (x, y) in enumerate(cen):
            if det_used[d]:
                continue
            for t in self.t:
                if t.id:
                    continue
                t.id = self.next_id
                self.next_id = 1 if self.next_id == 0xFFFF else self.next_id + 1
                t.cx, t.cy, t.miss = x, y, 0
                t.side = self.side(x, y)
                break
        return events

    def state(self):
        """every slot, for step-by-step comparison with the firmware"""
        return [t.as_tuple() for t in self.t]
