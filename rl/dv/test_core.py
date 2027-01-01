"""rl_core (the learner) against rl_model.Agent(fixed=True), bit for bit: every decision's action,
reward and done, every learning-curve point, every network parameter at the end, the Q values of
demo forward passes squeezed in between decisions, a restart onto a new seed, and the speed.

  RL_LONG=1  also the long run: 200,000 decisions of seed 1 (~20 min)
"""
import os

import numpy as np
import pytest

import rldv as D

M = D.M


def exe():
    return D.build("rl_core_tb", D.core_srcs() + [os.path.join(D.TB, "rl_core_tb.sv")])


def run_core(name, seed, decisions, demo=0, restart_at=0):
    d = D.run(exe(), name, ["+seed=%d" % seed, "+decisions=%d" % decisions, "+demo=%d" % demo,
                            "+restart_at=%d" % restart_at], timeout=7200)
    return D.core_log(os.path.join(d, "core.log"))


def check_segment(D_lines, ag):
    for i, (t, a, r, d) in enumerate(D_lines):
        ma, mr, md = ag.decide()
        assert (a, r, d) == (ma, mr, int(md)), "decision %d: rtl %s model %s" % (i, (a, r, d), (ma, mr, md))
        assert t == ag.t


def check_params(L, ag):
    W, B = D.model_params(ag)
    bad = [(k, W[k], L["W"][k]) for k in W if W[k] != L["W"][k]]
    assert not bad, "%d parameters differ, first %s" % (len(bad), bad[:3])
    assert B == L["B"]


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_learning_matches_model(seed):
    L = run_core("seed%d" % seed, seed, 6200)
    assert L["R"] == [seed]
    ag = M.Agent(M.Cfg(), seed, True)
    check_segment(L["D"], ag)
    assert L["P"] == ag.points and len(L["P"]) == 3
    check_params(L, ag)


def test_demo_forward_passes():
    """Forward passes for the game on the screen, between decisions: right Q values, and the
    learning itself is untouched by them."""
    L = run_core("demo", 4, 3000, demo=700)
    assert len(L["Q"]) > 100
    ag = M.Agent(M.Cfg(), 4, True)
    qs = sorted(L["Q"])                       # by t: the weights after t decisions
    qi = 0
    for i, (t, a, r, d) in enumerate(L["D"] + [(len(L["D"]) + 1, 0, 0, 0)]):
        while qi < len(qs) and qs[qi][0] == ag.t:
            _, st, qa, q0, q1, q2 = qs[qi]
            q = ag.fwd(ag.quant(), M.feats([st]))[1][0]
            assert [q0, q1, q2] == [int(v) for v in q], (t, st)
            assert qa == int(np.argmax(q))
            qi += 1
        if i < len(L["D"]):
            ma, mr, md = ag.decide()
            assert (a, r, d) == (ma, mr, int(md)), i
    assert qi == len(qs)
    check_params(L, ag)


def test_restart_new_seed():
    """Learning again from another seed mid-run: a fresh network, replay memory and games."""
    L = run_core("restart", 5, 2600, restart_at=1800)
    assert L["R"] == [5, 6]
    first, second = L["SEG"]
    assert len(first) >= 1800
    check_segment(first, M.Agent(M.Cfg(), 5, True))
    ag = M.Agent(M.Cfg(), 6, True)
    check_segment(second, ag)
    check_params(L, ag)


def test_speed():
    """Clocks a decision once training runs: the README's figure (~960)."""
    L = run_core("seed1", 1, 6200) if not os.path.exists(os.path.join(D.BUILD, "seed1", "core.log")) \
        else D.core_log(os.path.join(D.BUILD, "seed1", "core.log"))
    cycles, n = L["C"]
    # 1024 warmup decisions (~30 clocks) and 3 exams (~37k) aside
    per = (cycles - 1024 * 30 - 3 * 37_000) / (n - 1024)
    print("clocks a training decision: %.0f" % per)
    assert 900 < per < 1000


@pytest.mark.skipif(not os.environ.get("RL_LONG"), reason="RL_LONG=1 for the 200k-decision run")
def test_long_run():
    L = run_core("long", 1, 200_000)
    ag = M.Agent(M.Cfg(), 1, True)
    check_segment(L["D"], ag)
    assert L["P"] == ag.points
    check_params(L, ag)
    print("curve", L["P"])
