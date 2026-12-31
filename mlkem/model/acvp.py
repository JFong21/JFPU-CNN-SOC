"""NIST's ACVP test vectors for ML-KEM (FIPS 203), and a check of a KEM against them.

vectors/acvp_mlkem.json.gz holds the fields the tests need from NIST's ACVP server repository
(github.com/usnistgov/ACVP-Server, gen-val/json-files/ML-KEM-keyGen-FIPS203 and
ML-KEM-encapDecap-FIPS203, internalProjection.json, fetched 2026-12-31; sha256 of the two files
1708c2d5...d713 and 42d4cf08...f055). 75 key generations (d, z -> ek, dk), 75 encapsulations
(ek, m -> c, K), 30 decapsulations (dk, c -> K; some ciphertexts modified so the implicit rejection
key comes out), 30 encapsulation key checks and 30 decapsulation key checks (some fail).

    python3 acvp.py          check mlkem_ref.py against all 240
"""
import gzip
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def load():
    with gzip.open(os.path.join(HERE, "vectors", "acvp_mlkem.json.gz")) as f:
        v = json.load(f)
    for t in v["keyGen"] + v["encapDecap"]:
        for k in ("d", "z", "ek", "dk", "c", "k", "m"):
            if k in t:
                t[k] = bytes.fromhex(t[k])
    return v


def check(kem, verbose=False):
    """kem: an object with keygen(ps, d, z) -> (ek, dk), encaps(ps, ek, m) -> (K, c),
    decaps(ps, dk, c) -> K, ek_check(ps, ek) -> bool, dk_check(ps, dk) -> bool.
    Returns the number of vectors checked; raises AssertionError on the first mismatch."""
    v = load()
    n = 0
    for t in v["keyGen"]:
        ek, dk = kem.keygen(t["ps"], t["d"], t["z"])
        assert ek == t["ek"] and dk == t["dk"], ("keyGen", t["ps"], t["tc"])
        n += 1
    for t in v["encapDecap"]:
        fn = t["fn"]
        if fn == "encapsulation":
            K, c = kem.encaps(t["ps"], t["ek"], t["m"])
            assert c == t["c"] and K == t["k"], (fn, t["ps"], t["tc"])
        elif fn == "decapsulation":
            K = kem.decaps(t["ps"], t["dk"], t["c"])
            assert K == t["k"], (fn, t["ps"], t["tc"], t["reason"])
        elif fn == "encapsulationKeyCheck":
            assert kem.ek_check(t["ps"], t["ek"]) == t["testPassed"], (fn, t["ps"], t["tc"])
        elif fn == "decapsulationKeyCheck":
            assert kem.dk_check(t["ps"], t["dk"]) == t["testPassed"], (fn, t["ps"], t["tc"])
        else:
            raise ValueError(fn)
        n += 1
        if verbose:
            print(fn, t["ps"], t["tc"], "ok")
    return n


class RefKem:
    def __init__(self):
        import mlkem_ref as R
        self.R = R

    def keygen(self, ps, d, z):
        return self.R.keygen_internal(ps, d, z)

    def encaps(self, ps, ek, m):
        return self.R.encaps_internal(ps, ek, m)

    def decaps(self, ps, dk, c):
        return self.R.decaps_internal(ps, dk, c)

    def ek_check(self, ps, ek):
        return self.R.ek_check(ps, ek)

    def dk_check(self, ps, dk):
        return self.R.dk_check(ps, dk)


if __name__ == "__main__":
    print("mlkem_ref.py: %d ACVP vectors match" % check(RefKem()))
