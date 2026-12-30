"""Hardware wind tunnel: the bit-exact specification of the RTL lattice Boltzmann solver.

The air is a D2Q9 lattice Boltzmann fluid on a W x H grid of cells (256 x 64 on the board).
Each cell holds 9 numbers f_i: how much of the fluid in it is moving with velocity c_i, one of
rest, the 4 neighbours and the 4 diagonals. One time step is two moves:

  stream   every f_i hops to the neighbouring cell it points at
  collide  in every cell the 9 numbers relax towards the equilibrium of the cell's own density
           and velocity, by a fraction omega = 1 / tau (tau sets the viscosity: nu = (tau - 1/2)/3)

Numbers are integers, as in the RTL:
  D_i = round(2^F (f_i - w_i)), 16-bit signed, F = 17: the deviation from fluid at rest, so the
  bits are spent where the flow is (rest weights w = 4/9, 1/9 x 4, 1/36 x 4 are not stored).
  rho' = sum D_i (density - 1), jx, jy = momentum, all in units of 2^-F.
Equilibrium is the incompressible one (He & Luo 1997): velocity = momentum / rho0, rho0 = 1, so
no division is needed:
  feq_i - w_i = w_i (rho' + 3 c.j + (9 (c.j)^2 - 3 |j|^2) / 2)
Collision conserves mass and momentum exactly (in integers): directions 3..8 are relaxed, then
D1 and D2 are set so the momentum is unchanged and D0 so the mass is unchanged.

Boundaries:
  top and bottom rows   no-slip walls half a cell outside the grid (bounce-back)
  solid cells (mask)    bounce-back: a population that would come from a solid cell is the
                        cell's own opposite population, reflected; solid cells store zeros
  x = 0 (inlet)         set to the equilibrium of its own density and the inflow velocity of its
                        row (plug, or a parabola peaking at the inflow speed)
  x = W-1 (outlet)      set to the equilibrium of density 1 and its own velocity (fixes the
                        pressure there)
  At both edges, populations that would come from beyond the edge are the edge cell's own (zero
  gradient), so the cell's own density and velocity can be measured.

Screen coordinates: y grows downwards; direction 2 is up (cy = -1).
"""
import math

import numpy as np

F = 17                                  # D_i units: 2^-F
DBITS = 16                              # stored bits of each D_i
JBITS = 18                              # momentum is saturated to this many bits before squaring
OBITS = 14                              # omega binary point
WB = 16                                 # weight binary point
W_AX = round((1 << WB) / 9)             # 7282
W_DG = round((1 << WB) / 36)            # 1820
PB = 15                                 # inflow profile binary point

CX = [0, 1, 0, -1, 0, 1, -1, -1, 1]
CY = [0, 0, -1, 0, 1, -1, -1, 1, 1]
OPP = [0, 3, 4, 1, 2, 7, 8, 5, 6]
WTS = [4 / 9] + [1 / 9] * 4 + [1 / 36] * 4

# keyboard settings: inflow speed u (lattice units: cells per step) and relaxation time tau
U_TAB = [i * 0.005 for i in range(41)]                       # 0.000 .. 0.200
TAU_TAB = [0.505, 0.51, 0.515, 0.52, 0.53, 0.54, 0.55, 0.56, 0.58, 0.60, 0.65, 0.70, 0.80, 1.00, 1.50, 2.00]
U_DEF, TAU_DEF = 20, 5                                       # u = 0.100, tau = 0.54
GAIN_DEF = 4


def u_j(idx):
    """inflow speed table entry -> momentum units"""
    return round(U_TAB[idx] * (1 << F))


def omega_q(idx):
    return round((1 << OBITS) / TAU_TAB[idx])


def bcd(v, digits=4):
    r = 0
    for k in range(digits):
        r |= (v % 10) << (4 * k)
        v //= 10
    return r


def profile(h):
    """parabolic inflow profile, Q.15, walls half a cell outside rows 0 and h-1:
    4 (y + 1/2)(h - 1/2 - y) / h^2 = (2y + 1)(2h - 1 - 2y) / h^2, exact for h a power of 2
    (the RTL's grids); other heights (benchmarks only) are rounded"""
    lh = h.bit_length() - 1
    if h != 1 << lh:
        return [round((1 << PB) * (2 * y + 1) * (2 * h - 1 - 2 * y) / (h * h)) for y in range(h)]
    assert 2 * lh <= PB
    return [((2 * y + 1) * (2 * h - 1 - 2 * y)) << (PB - 2 * lh) for y in range(h)]


def vsh_of(gain):
    """speed picture: index = isqrt(|j|^2 >> vsh)"""
    return 20 - 2 * gain


def wsh_of(gain):
    """vorticity picture: index = curl >> wsh"""
    return 9 - gain


def sat(v, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(v, lo, hi)


def rshr(v, s):
    """round half up, then shift right (arithmetic)"""
    return (v + (1 << (s - 1))) >> s


class Params:
    """one step's settings: table indices (as the keyboard sets them); ju / om override the
    tables with any inflow momentum / omega (for the physics benchmarks)"""
    def __init__(self, uidx=U_DEF, tidx=TAU_DEF, parab=False, reinit=False, gain=GAIN_DEF, ju=None, om=None):
        self.uidx, self.tidx, self.parab, self.reinit, self.gain = uidx, tidx, parab, reinit, gain
        self.ju, self.om = ju, om

    def copy(self, **kw):
        p = Params(self.uidx, self.tidx, self.parab, self.reinit, self.gain, self.ju, self.om)
        for k, v in kw.items():
            setattr(p, k, v)
        return p

    def j_u(self):
        return u_j(self.uidx) if self.ju is None else self.ju

    def omega(self):
        return omega_q(self.tidx) if self.om is None else self.om


def inflow_j(p, h):
    ju = p.j_u()
    if p.parab:
        return np.array([(ju * q + (1 << (PB - 1))) >> PB for q in profile(h)], dtype=np.int64)
    return np.full(h, ju, dtype=np.int64)


def gather(D, mask):
    """streaming with the boundary rules: incoming populations of every cell"""
    _, h, w = D.shape
    fin = np.empty_like(D)
    ys = np.arange(h)[:, None]
    xs = np.arange(w)[None, :]
    for i in range(9):
        sy = ys - CY[i] + 0 * xs
        sx = np.clip(xs - CX[i], 0, w - 1) + 0 * ys
        wall = (sy < 0) | (sy >= h)
        syc = np.clip(sy, 0, h - 1)
        bounce = wall | mask[syc, sx]
        fin[i] = np.where(bounce, D[OPP[i]], D[i][syc, sx])
    return fin


def collide(fin, rho, jx, jy, om):
    """BGK collision towards the incompressible equilibrium, conserving mass and momentum"""
    jx = sat(jx, JBITS)
    jy = sat(jy, JBITS)
    ux2, uy2, uxy = jx * jx, jy * jy, jx * jy
    usq = ux2 + uy2
    qA = rshr(6 * ux2 - 3 * uy2, F + 1)
    qB = rshr(6 * uy2 - 3 * ux2, F + 1)
    qP = rshr(6 * usq + 18 * uxy, F + 1)
    qM = rshr(6 * usq - 18 * uxy, F + 1)
    T = {3: rho - 3 * jx + qA, 4: rho + 3 * jy + qB,
         5: rho + 3 * (jx - jy) + qM, 6: rho + 3 * (-jx - jy) + qP,
         7: rho + 3 * (-jx + jy) + qM, 8: rho + 3 * (jx + jy) + qP}
    Dn = [None] * 9
    for i in range(3, 9):
        deq = rshr(T[i] * (W_AX if i < 5 else W_DG), WB)
        Dn[i] = sat(fin[i] + rshr(om * (deq - fin[i]), OBITS), DBITS)
    Dn[1] = sat(jx + Dn[3] - Dn[5] + Dn[6] + Dn[7] - Dn[8], DBITS)
    Dn[2] = sat(-jy + Dn[4] - Dn[5] - Dn[6] + Dn[7] + Dn[8], DBITS)
    Dn[0] = sat(rho - (Dn[1] + Dn[2] + Dn[3] + Dn[4] + Dn[5] + Dn[6] + Dn[7] + Dn[8]), DBITS)
    return np.stack(Dn), jx, jy, usq


def isqrt_arr(a):
    return np.array([math.isqrt(int(v)) for v in a.ravel()], dtype=np.int64).reshape(a.shape)


def display(jx, jy, usq, mask, gain):
    """display word per cell: {solid, speed index 8, vorticity 8 (two's complement)}"""
    h, w = mask.shape
    sidx = isqrt_arr(np.minimum(usq >> vsh_of(gain), 65535))
    jx4, jy4 = jx >> 2, jy >> 2
    vort = np.zeros((h, w), dtype=np.int64)
    vort[1:-1, 1:-1] = (jy4[1:-1, 2:] - jy4[1:-1, :-2]) - (jx4[2:, 1:-1] - jx4[:-2, 1:-1])
    vidx = np.clip(vort >> wsh_of(gain), -128, 127) & 255
    return (mask.astype(np.int64) << 16) | (sidx << 8) | vidx


def step(D, mask, p, want_display=True):
    """one time step: D (9, H, W) post-collision state, mask (H, W) solid. Returns new D, display."""
    _, h, w = D.shape
    fin = gather(D, mask)
    rho = fin.sum(axis=0)
    jx = fin[1] - fin[3] + fin[5] - fin[6] - fin[7] + fin[8]
    jy = -fin[2] + fin[4] - fin[5] - fin[6] + fin[7] + fin[8]
    om = np.full((h, w), p.omega(), dtype=np.int64)
    jin = inflow_j(p, h)[:, None] + np.zeros((1, w), dtype=np.int64)
    inl = np.zeros((h, w), dtype=bool)
    inl[:, 0] = True
    outl = np.zeros((h, w), dtype=bool)
    outl[:, w - 1] = True
    if p.reinit:
        inl[:, :] = True
        outl[:, :] = True
    rho = np.where(outl, 0, rho)
    jx = np.where(inl, jin, jx)
    jy = np.where(inl, 0, jy)
    om = np.where(inl | outl, 1 << OBITS, om)
    Dn, jxs, jys, usq = collide(fin, rho, jx, jy, om)
    solid = mask.astype(bool)
    Dn = np.where(solid[None], 0, Dn)
    if not want_display:
        return Dn, None
    z = np.zeros_like(jxs)
    jxs, jys, usq = np.where(solid, z, jxs), np.where(solid, z, jys), np.where(solid, z, usq)
    return Dn, display(jxs, jys, usq, solid, p.gain)


def run(D, mask, p, n, want_display=False):
    disp = None
    for k in range(n):
        D, disp = step(D, mask, p, want_display and k == n - 1)
        if k == 0 and p.reinit:
            p = p.copy(reinit=False)
    return D, disp


def zero_state(w, h):
    return np.zeros((9, h, w), dtype=np.int64)


# ---------------------------------------------------------------- independent float reference
def step_float(f, mask, u_in, tau, parab=False):
    """the same lattice Boltzmann scheme in floating point: f (9, H, W) post-collision f_i"""
    _, h, w = f.shape
    fin = gather(f, mask)
    rho = fin.sum(axis=0)
    jx = sum(CX[i] * fin[i] for i in range(9))
    jy = sum(CY[i] * fin[i] for i in range(9))
    if parab:
        prof = np.array([4 * (y + 0.5) * (h - 0.5 - y) / (h * h) for y in range(h)]) * u_in
    else:
        prof = np.full(h, u_in)
    om = np.full((h, w), 1.0 / tau)
    jx[:, 0] = prof
    jy[:, 0] = 0.0
    om[:, 0] = 1.0
    rho[:, w - 1] = 1.0
    om[:, w - 1] = 1.0
    usq = jx * jx + jy * jy
    out = np.empty_like(f)
    for i in range(9):
        cu = CX[i] * jx + CY[i] * jy
        feq = WTS[i] * (rho + 3 * cu + 4.5 * cu * cu - 1.5 * usq)
        out[i] = fin[i] + om * (feq - fin[i])
    out = np.where(mask[None], np.array(WTS)[:, None, None] * np.ones((1, h, w)), out)
    return out


def rest_float(w, h):
    return np.array(WTS)[:, None, None] * np.ones((9, h, w))


def velocity_int(D, mask):
    """velocity (cells/step) of each cell from a stored integer state"""
    fin = gather(D, mask)
    jx = fin[1] - fin[3] + fin[5] - fin[6] - fin[7] + fin[8]
    jy = -fin[2] + fin[4] - fin[5] - fin[6] + fin[7] + fin[8]
    return jx / (1 << F), jy / (1 << F)


def velocity_float(f, mask):
    fin = gather(f, mask)
    return sum(CX[i] * fin[i] for i in range(9)), sum(CY[i] * fin[i] for i in range(9))


# ---------------------------------------------------------------- obstacles
def circle(mask, cx, cy, r, val=True):
    """filled disc as the RTL brush draws it: dx^2 + dy^2 <= r^2 + r"""
    h, w = mask.shape
    for y in range(max(0, cy - r), min(h, cy + r + 1)):
        for x in range(max(0, cx - r), min(w, cx + r + 1)):
            if (x - cx) ** 2 + (y - cy) ** 2 <= r * r + r:
                mask[y, x] = val
    return mask


if __name__ == "__main__":
    W, H = 256, 64
    mask = circle(np.zeros((H, W), dtype=bool), 48, 32, 6)
    D = zero_state(W, H)
    p = Params()
    D, disp = run(D, mask, p.copy(reinit=True), 1)
    import time
    t = time.time()
    for k in range(40):
        D, disp = run(D, mask, p, 250, want_display=True)
        ux, uy = velocity_int(D, mask)
        print(k * 250 + 250, "probe uy %.4f" % uy[32, 80], "max |u| %.3f" % np.hypot(ux, uy).max(), "%.1fs" % (time.time() - t))
