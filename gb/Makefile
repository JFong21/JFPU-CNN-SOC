# Handheld game console, compatible with the original monochrome Game Boy (DMG), for the
# Nexys A7: CPU, picture unit, sound, timer in RTL; USB keyboard as the buttons, VGA picture,
# audio jack, cartridges loaded over the USB-UART.
#
#   make fetch      the free test suites (MIT) into dv/ext/ (scripts/fetch_tests.sh)
#   make demo       the demo cartridges in demo/ (RGBDS: rgbasm, rgblink, rgbfix)
#   make test       CPU, mooneye, dmg-acid2, demo and board tests (Verilator, ~10 min)
#   make lint       Verilator lint of the board top
#   make est        open-source size/timing estimate (study/timing tools) -> ../build/timing/gb
#   make bit        Vivado bitstream (needs Vivado 2023.2 on PATH)
PY ?= python3
SRCS = $(addprefix rtl/,$(shell cat rtl/gb.f))
BSRCS = $(addprefix rtl/,$(shell cat rtl/gb_board.f))

.PHONY: fetch demo test lint est bit
fetch:
	bash scripts/fetch_tests.sh

demo:
	$(MAKE) -C demo

test:
	$(PY) -m pytest -q dv/test_gb.py

lint:
	verilator --lint-only -Wall -Wno-PINCONNECTEMPTY -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
	    -Wno-UNOPTFLAT -I../synth/rtl $(SRCS) $(BSRCS) board/nexys_a7_gb_top.sv \
	    --top-module nexys_a7_gb_top

est:
	bash scripts/est.sh

bit:
	vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl
