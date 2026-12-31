# ML-KEM (FIPS 203) in RTL, no CPU: a PC asks the board over Ethernet for key generation,
# encapsulation and decapsulation (ML-KEM-512/768/1024); the decapsulation key stays on the board;
# a status and speed screen on VGA (Nexys A7). Guide: docs/learn/86-ml-kem.md.
#
#   make model        the FIPS 203 reference and the microprogram model vs NIST's 240 ACVP vectors,
#                     the hardware arithmetic over every input, TRNG cutoffs (~5 s)
#   make gen          rewrite rtl/mk_prog.svh and rtl/mk_tables.svh (make gen-check: compare only)
#   make test         blocks: Keccak vs hashlib, the polynomial unit vs the reference, the engine
#                     vs ACVP and the model, constant-time decapsulation (~10 s + builds)
#   make board        the whole board top with a PC on its Ethernet pins: ACVP, OpenSSL both
#                     ways, bench, TRNG failure, the VGA frame (~30 s + build)
#   make formal       the network side (formal/mk_udp) and its mutants
#   make acvp         all 240 ACVP vectors through the host client and the model (BOARD=ip: the board)
#   make demo         board keygen -> OpenSSL encaps -> board decaps (BOARD=ip; without: the model)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv
CORE = $(addprefix rtl/,$(shell cat rtl/mk.f))

.PHONY: model gen gen-check test board formal acvp demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_blocks.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal mk_udp
	cd ../formal && $(PY) mutate.py 5 mk_udp_stale_grant mk_udp_t_len_live mk_udp_no_wait mk_udp_queue_deep mk_udp_release_early mk_udp_w_past_in

acvp:
	$(PY) host/mk_host.py acvp $(if $(BOARD),--board $(BOARD),--model)

demo:
	$(PY) host/mk_host.py demo $(if $(BOARD),--board $(BOARD),--model)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-UNUSEDSIGNAL -Wno-GENUNNAMED -Irtl -I../chesshw/rtl \
	    $(NET) $(CORE) board/nexys_a7_mk_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_mk_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash mlkem/scripts/est.sh
