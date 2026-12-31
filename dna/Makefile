# DNA search engine: the PC loads a reference sequence (up to 2^20 bases) over Ethernet and sends
# short reads; a 128-PE Smith-Waterman systolic array with affine gaps finds each read's best
# local match on both strands, traces the alignment back and answers with score, position and
# the alignment as runs, while VGA shows the alignment and a coverage map. All RTL, no CPU
# (Nexys A7). Guide: docs/learn/83-dna-search.md.
#
#   make model        the model vs a textbook DP, the C scan, parasail and Biopython (~20 s)
#   make gen          rewrite rtl/dn_font.svh + rtl/dn_screen.svh (make gen-check: compare only)
#   make test         the core (parser, engine, traceback, replies, VGA) vs the model bit for bit,
#                     including a full 2^20-base reference (~1 min)
#   make board        the whole board top with a PC on its Ethernet pins (~2 min)
#   make formal       k-induction: a chain of PEs == signed affine-gap recurrences (formal/dn_pe)
#   make eval         agreement with parasail/Biopython, mapping accuracy, speed -> model/results.md (~15 min)
#   make demo         the host program against the model: load a random genome, map 100 reads
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check test board formal eval demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd gfx && $(PY) dn_font.py && $(PY) dn_screen.py

gen-check:
	cd gfx && $(PY) dn_font.py --check && $(PY) dn_screen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal dn_pe

eval:
	cd model && $(PY) evaluate.py

demo:
	cd host && $(PY) dn_host.py --model demo --bases 200000 --reads 100

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) ../rtl/ddr/async_fifo.sv -Irtl $$(sed 's#^#rtl/#' rtl/dna.f) \
	    rtl/dn_udp.sv board/nexys_a7_dn_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_dn_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash dna/scripts/est.sh
