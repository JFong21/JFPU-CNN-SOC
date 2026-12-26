# cocotb tests of the CPU-driven Ethernet controller (nic/rtl/nic.sv, guide 45), on Verilator.
#
#   make -C nic/dv                    every test, bus clock 10.3 ns against the 20 ns RMII clock
#   make -C nic/dv CLK_PS=7700        the same with a faster bus clock (any period works:
#                                     the two clocks are unrelated as far as nic.sv knows)
#   make -C nic/dv TESTCASE=test_rx_ring SEED=5
#   make -C nic/dv WAVES=1            dump an FST (sim_build/nic/dump.fst)
#   make -C nic/dv VCOV=1             also Verilator line/toggle coverage -> build/cov/nic.dat
NIC   := $(abspath ..)
NET   := $(abspath ../../netstack)
SRCS  := $(NET)/rtl/net_pkg.sv $(NET)/rtl/rmii_rx.sv $(NET)/rtl/rmii_tx.sv \
         $(NIC)/rtl/nic_pkg.sv $(NIC)/rtl/nic_ram.sv $(NIC)/rtl/nic.sv
SEED   ?= 1
CLK_PS ?= 10300
export SEED CLK_PS
export PYTHONPATH := $(abspath .):$(NET)/dv:$(PYTHONPATH)

.PHONY: all clean
all:
	@mkdir -p results build/cov
	$(MAKE) --no-print-directory -f $(NET)/dv/cocotb.mk NAME=nic TOPLEVEL=nic MODULE=test_nic \
		SRCS="$(SRCS)" PARAMS="" VCOV=$(VCOV)
	@if [ "$(VCOV)" = 1 ]; then mv -f coverage.dat build/cov/nic.dat; fi
	@! grep -q "<failure" results/nic.xml

clean:
	rm -rf sim_build results build __pycache__
