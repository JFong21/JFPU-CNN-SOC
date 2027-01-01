"""The model's VGA screens (qs_model.screen, the same pixels as the board's VGA port): a still of
each example and a movie of Grover's search on 10 qubits, gate by gate.

    python3 qs_pictures.py <outdir>          (make -C qsim pictures)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import numpy as np          # noqa: E402
from PIL import Image       # noqa: E402

import qs_model as M        # noqa: E402
import qs_qasm as Q         # noqa: E402

EX = os.path.join(HERE, "..", "examples")


def rgb(img):
    a = np.stack([(img >> 8) & 15, (img >> 4) & 15, img & 15], -1).astype(np.uint8) * 17
    return Image.fromarray(a, "RGB")


def run(c, nq, n=None, seed=1):
    sim = M.QSim()
    sim.rng = M.seed_state(seed)
    sim.load(0, c.ins)
    sim.set_nq(nq)
    sim.run(0, len(c.ins) if n is None else n)
    return sim


def main(out):
    os.makedirs(out, exist_ok=True)
    for f in ("bell", "ghz", "qft", "teleport", "grover8"):
        c = Q.parse(open(os.path.join(EX, f + ".qasm")).read())
        nq = max(1, c.nq)
        keep = [i for i in c.ins if not (f in ("bell", "grover8") and i.op == M.OP_MEAS)]
        c.ins = keep
        rgb(M.screen(run(c, nq, seed=3))).save(os.path.join(out, f + ".png"))
    # 16 qubits: H everywhere then a phase ramp (Rz on each qubit): every cell lit, colours by phase
    c = Q.Circuit()
    for q in range(16):
        c.g(Q.H, q).g(Q.p1(np.pi * 2 ** (q - 15) * 3), q)
    rgb(M.screen(run(c, 16))).save(os.path.join(out, "phase16.png"))
    # Grover, 10 qubits, a frame after every instruction of the first rounds, then every round
    g = Q.grover(10, 0b1011001110)
    sim = M.QSim()
    sim.set_nq(10)
    frames = [rgb(M.screen(sim)).resize((320, 240), Image.NEAREST)]
    per = 1 + 10 + 1 + 10 + 10            # instructions a round after the first layer of H
    for k, ins in enumerate(g.ins):
        sim.execute(ins)
        if k < 10 + 2 * per or (k - 10) % per == per - 1:
            frames.append(rgb(M.screen(sim)).resize((320, 240), Image.NEAREST))
    frames += [frames[-1]] * 20
    frames[0].save(os.path.join(out, "grover10.gif"), save_all=True, append_images=frames[1:], duration=80, loop=0)
    rgb(M.screen(sim)).save(os.path.join(out, "grover10_end.png"))
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "build")
