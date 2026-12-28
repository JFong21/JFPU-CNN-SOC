"""Classical single-mic noise reduction, the baseline the network is compared with.

Same STFT as the network (512-point, sqrt-Hann, hop 256, so the same delay), same band limit
(bins above 8 kHz get gain 0). Per bin:
  noise power  : minimum statistics (Martin 2001, simplified): the smoothed power's minimum
                 over the last ~1.5 s (8 sub-windows of 36 frames), times a bias factor B
  a priori SNR : decision directed (Ephraim & Malah 1984), alpha = 0.98
  gain         : Wiener xi / (1 + xi), floored at G_MIN (keeps "musical noise" down)
B and G_MIN were chosen on the validation set (dn_eval.py --tune-classic).
"""
import numpy as np

NB = 85
B_BIAS = 3.0
G_MIN_DB = -15.0


def wiener_gains(X, b_bias=B_BIAS, g_min_db=G_MIN_DB, alpha_s=0.85, alpha_dd=0.98, sub=36, nsub=8):
    """X: complex [T, >=NB] STFT -> gains [T, NB]."""
    P = np.abs(X[:, :NB]) ** 2
    T = P.shape[0]
    g_min = 10 ** (g_min_db / 20)
    ps = P[0].copy()
    cur_min = ps.copy()
    mins = [ps.copy()]
    prev = np.zeros(NB)
    G = np.zeros((T, NB))
    for t in range(T):
        ps = alpha_s * ps + (1 - alpha_s) * P[t]
        cur_min = np.minimum(cur_min, ps)
        if t % sub == sub - 1:
            mins.append(cur_min.copy())
            mins = mins[-nsub:]
            cur_min = ps.copy()
        nz = b_bias * np.minimum(np.min(mins, axis=0), cur_min) + 1e-3
        gam = P[t] / nz
        xi = alpha_dd * prev / nz + (1 - alpha_dd) * np.maximum(gam - 1, 0)
        g = np.maximum(xi / (1 + xi), g_min)
        G[t] = g
        prev = (g ** 2) * P[t]
    return G
