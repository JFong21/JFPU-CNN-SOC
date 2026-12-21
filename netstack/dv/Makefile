# cocotb tests of the hardware UDP/IP stack, on Verilator.
#
#   make -C netstack/dv                 both suites
#   make -C netstack/dv net             test_net.py: net_echo through its RMII pins
#   make -C netstack/dv stack           test_stack.py: net_stack with the app streams driven directly
#   make -C netstack/dv board           test_board.py: the Nexys A7 top, Xilinx primitives stubbed
#   make -C netstack/dv net TESTCASE=test_ping_sizes SEED=5
#   make -C netstack/dv WAVES=1 net     dump an FST (sim_build/<suite>/dump.fst)
#   make -C netstack/dv VCOV=1 all      also Verilator line/toggle coverage -> build/cov/*.dat
#   make -C netstack/dv cov             all three with coverage, then both reports (COVERAGE.md)
#
# Every run also writes its functional coverage (fcov.py, sampled from the RTL) to
# build/fcov/<suite>.json.
NET   := $(abspath ..)
SRCS  := $(addprefix $(NET)/,$(shell cat $(NET)/rtl/net.f))
ARP_TIMEOUT ?= 3000
SEED  ?= 1
export ARP_TIMEOUT SEED
export PYTHONPATH := $(abspath .):$(PYTHONPATH)
export FCOV_DIR := $(abspath build/fcov)

.PHONY: all net stack board clean cov cov-report
all: net stack board

# $(call run,name,toplevel,module[,extra sources[,extra parameters]])
define run
	@mkdir -p results build/cov
	FCOV_RUN=$(1) $(MAKE) --no-print-directory -f $(abspath cocotb.mk) NAME=$(1) TOPLEVEL=$(2) MODULE=$(3) \
		SRCS="$(SRCS) $(4)" PARAMS="-GARP_TIMEOUT=$(ARP_TIMEOUT) $(5)" VCOV=$(VCOV)
	@if [ "$(VCOV)" = 1 ]; then mv -f coverage.dat build/cov/$(1).dat; fi
	@! grep -q "<failure" results/$(1).xml
endef

net:
	$(call run,net,net_echo,test_net)
stack:
	$(call run,stack,net_stack,test_stack)
board:
	$(call run,board,nexys_a7_net_top,test_board,$(abspath xilinx_stubs.sv) $(NET)/board/nexys_a7_net_top.sv,\
		-GPHY_RST_CYCLES=20 -GFLASH_CYCLES=5000 -GSCAN_LOG2=2)

cov:
	rm -rf build/cov build/fcov
	$(MAKE) --no-print-directory all VCOV=1
	$(MAKE) --no-print-directory cov-report

cov-report:
	python3 $(NET)/../dv/scripts/cov_report.py --waivers coverage_waivers.txt \
		--json build/cov/code_coverage.json --holes build/cov/*.dat
	python3 $(NET)/../dv/scripts/func_report.py --model fcov.py --json build/cov/func_coverage.json \
		--holes build/fcov/*.json

clean:
	rm -rf sim_build results build __pycache__ coverage.dat
