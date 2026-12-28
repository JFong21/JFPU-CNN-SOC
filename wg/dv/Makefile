# Tests of the WireGuard build's blocks, cocotb on Verilator.
#
#   make -C wg/dv                     every block test
#   make -C wg/dv chacha poly aead    the crypto cores against RFC 8439 vectors (test_crypto.py)
#   make -C wg/dv x25519              X25519 against RFC 7748 (test_x25519.py)
#   make -C wg/dv replay              the replay window: k-induction proof + 6 mutants (wg/formal, needs sby)
#   make -C wg/dv engine              the data plane against the Python WireGuard model (test_engine.py)
#   make -C wg/dv WAVES=1 engine      also dump an FST (sim_build/<name>/dump.fst)
#   SEED=5 make -C wg/dv engine
WG    := $(abspath ..)
NET   := $(abspath ../../netstack)
SEED  ?= 1
comma := ,
export SEED
export PYTHONPATH := $(abspath .):$(WG)/model:$(PYTHONPATH)

CRYPTO := $(WG)/rtl/chacha20_core.sv $(WG)/rtl/poly1305_core.sv $(WG)/rtl/wg_aead.sv

.PHONY: all chacha poly aead x25519 replay engine clean
all: chacha poly aead x25519 replay engine

# $(call run,name,toplevel,module,sources,parameters,tests) (tests: the module's tests for this
# toplevel; TESTCASE=... on the command line picks one)
define run
	@mkdir -p results
	$(MAKE) --no-print-directory -f $(abspath cocotb.mk) NAME=$(1) TOPLEVEL=$(2) MODULE=$(3) \
		SRCS="$(4)" PARAMS="$(5)" VCOV=$(VCOV) FAST=$(FAST) TESTCASE=$(or $(TESTCASE),$(6))
	@! grep -q "<failure" results/$(1).xml
endef

chacha:
	$(call run,chacha,chacha20_core,test_crypto,$(WG)/rtl/chacha20_core.sv,,test_chacha_rfc)
poly:
	$(call run,poly,poly1305_core,test_crypto,$(WG)/rtl/poly1305_core.sv,,test_poly_rfc)
aead:
	$(call run,aead,wg_aead_tb,test_crypto,$(CRYPTO) $(abspath tb/wg_aead_tb.sv),,test_aead_vectors$(comma)test_aead_wireguard)

clean:
	rm -rf sim_build results __pycache__ *.xml
x25519: FAST = 1
x25519:
	$(call run,x25519,x25519_core,test_x25519,$(WG)/rtl/x25519_core.sv)
replay:
	cd $(WG)/formal && sby -f replay.sby && python3 mutate.py
ENGINE := $(CRYPTO) $(WG)/rtl/wg_replay.sv $(WG)/rtl/wg_engine.sv
engine: FAST = 1
engine:
	$(call run,engine,wg_engine,test_engine,$(ENGINE))
