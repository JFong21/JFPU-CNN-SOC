# Secure boot (guide 49): the hash engine + boot lock (rtl/), the signing tool and LMS/HSS
# reference (host/), and the boot ROM's verifier compiled for the PC (dv/hss_host.c).
#
#   make test       all block-level tests (~30 s): LMS/HSS against RFC 8554 and NIST ACVP vectors,
#                   the engine against FIPS 180-4 and ACVP SHA-256 vectors, chain mode, the lock,
#                   the ROM's C verifier against the Python one on 800+ altered signatures
#   make lint       Verilator -Wall lint of the RTL
# The whole SoC (SECURE=1): `make sb-test` in the repository root. The proofs: `make -C formal sbu`.
PY ?= python3

.PHONY: test lint
test:
	$(PY) -m pytest -q host/test_vectors.py dv/test_sbu.py dv/test_hss_c.py

lint:
	verilator --lint-only -Wall rtl/sha256_core.sv rtl/sbu.sv --top-module sbu
