# The many-core chip: a grid of RV32IM tiles on a network-on-chip (docs/learn/66).
#
#   make fw         the firmware (fw/build/demo.hex)
#   make run        the demo on the whole chip in Verilator (W x H tiles, default 4 x 4)
#   make W=2 H=2 run   the same on a smaller grid
#   make test       the network tests: routers and meshes under random traffic against a model
#   make demo-test  the whole chip running fw/nitest.c (several grids) and fw/demo.c, against the Python model
#   make PROG=nitest run   another program (fw/build/<PROG>.hex)
#   make formal     the network proofs (formal/, SymbiYosys)
#   make lint       Verilator -Wall lint of the board top
#   make est        open-source synthesis estimate (study/timing/manycore, guide 31): ESTIMATES
PY      ?= python3
W       ?= 4
H       ?= 4
UART_DIV ?= 8
CORE    := ../ip/riscv-core
CORE_F  := $(addprefix $(CORE)/,$(shell cat $(CORE)/rv32i_core.f))
MC_F    := $(addprefix rtl/,$(shell cat rtl/manycore.f))
PROG    ?= demo
OBJ     := build/obj_$(W)x$(H)_$(PROG)
HEX     := $(abspath fw/build/$(PROG).hex)

.PHONY: fw run sim test demo-test formal lint est
fw:
	$(MAKE) -C fw

$(OBJ)/Vmc_soc: $(MC_F) $(CORE_F) ../rtl/uart.sv dv/tb/tb_mc.cpp
	@mkdir -p build
	verilator --cc --exe --build -O3 -j 4 -Wno-fatal -Wno-WIDTH -Wno-UNOPTFLAT --x-assign fast --x-initial fast \
	    -Mdir $(OBJ) --top-module mc_soc $(VFLAGS) \
	    -GW=$(W) -GH=$(H) -GUART_DIV=$(UART_DIV) -GHEX='"$(HEX)"' -CFLAGS -DUART_DIV=$(UART_DIV) \
	    $(CORE_F) ../rtl/uart.sv $(MC_F) $(abspath dv/tb/tb_mc.cpp) > $(OBJ).log 2>&1 || (tail -30 $(OBJ).log; false)

sim: $(OBJ)/Vmc_soc

run: fw sim
	$(OBJ)/Vmc_soc $(PLUSARGS)

demo-test:
	$(PY) -m pytest -q dv/test_demo.py

test:
	$(PY) -m pytest -q dv/test_noc.py

formal:
	$(MAKE) -C formal

lint:
	verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY \
	    $(CORE_F) ../rtl/uart.sv $(MC_F) board/nexys_a7_mc_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_mc_top 2>&1 \
	    | grep -v 'ip/riscv-core\|rtl/uart.sv\|xilinx_stubs' | grep '%' || true

est:
	bash ../study/timing/manycore/run_manycore.sh
