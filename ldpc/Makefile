# LDPC decoder: the PC sends soft bits of 802.11n LDPC codewords (n = 1944, rates 1/2 to 5/6) that
# went through a simulated noisy channel; the board decodes them (layered offset min-sum, 4-bit
# inputs) and shows the damaged and the repaired picture side by side on VGA with live error
# counts, all in RTL with no CPU (Nexys A7). Guide: docs/learn/82-ldpc-decoder.md.
#
#   make model        the code tables, encoder, C decoder == Python model, gen tables, rotated
#                     schedule == decode, PRBS, datagrams, the screen (~30 s)
#   make gen          rewrite rtl/ld_tables.svh from model/ld_codes.py (make gen-check: compare only)
#   make units        the decoder alone vs the model, every rate and the iteration limit (~1 min)
#   make test         the core (loader, decoder, output, VGA) vs the model bit for bit: mixed rates,
#                     input paces, whole pictures and the VGA pins (~3 min)
#   make board        the whole board top with a PC on its Ethernet pins (~2 min)
#   make formal       k-induction of the bank/slot turns (formal/ld_ctl) + the rotator (formal/ld_rot)
#   make eval         error rate vs Eb/N0: the hardware decoder next to floating-point BP (~25 min)
#   make tune         the quantizer step / offset grid
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check units test board formal eval tune lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

units:
	cd dv && $(PY) -m pytest -q test_dec.py

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal ld_ctl ld_rot

eval:
	cd model && $(PY) ber.py

tune:
	cd model && $(PY) ber.py --tune

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl -I../chesshw/rtl $$(sed 's#^#rtl/#' rtl/ldpc.f) rtl/ld_udp.sv \
	    board/nexys_a7_ld_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_ld_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash ldpc/scripts/est.sh
