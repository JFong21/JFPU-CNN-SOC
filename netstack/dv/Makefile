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

.PHONY: all net stack board ptp http web tap clean cov cov-report rom-check
all: rom-check net stack board http web ptp

# $(call run,name,toplevel,module[,extra sources[,extra parameters[,1 = no ARP_TIMEOUT]]])
define run
	@mkdir -p results build/cov
	FCOV_RUN=$(1) $(MAKE) --no-print-directory -f $(abspath cocotb.mk) NAME=$(1) TOPLEVEL=$(2) MODULE=$(3) \
		SRCS="$(SRCS) $(4)" PARAMS="$(if $(6),,-GARP_TIMEOUT=$(ARP_TIMEOUT)) $(5)" VCOV=$(VCOV) FAST=$(FAST)
	@if [ "$(VCOV)" = 1 ]; then mv -f coverage.dat build/cov/$(1).dat; fi
	@! grep -q "<failure" results/$(1).xml
endef

net:
	$(call run,net,net_echo,test_net)
stack:
	$(call run,stack,net_stack,test_stack,,-GTCP_EN=1)
# the web server: http_status alone, then the whole board design (web_tb.sv) against a
# scapy TCP client; tap: against Linux's own TCP (curl, a browser's requests) through a TAP
# device (needs root or CAP_NET_ADMIN; not in "all")
rom-check:
	python3 $(NET)/http/gen_rom.py --check
http:
	$(call run,http,http_status,test_http,,,1)
web: FAST = 1
web:
	$(call run,web,web_tb,test_web,$(abspath web_tb.sv),-GEPOCH_LOG2=18 -GUPTIME_DIV=50000 --timing)
tap: FAST = 1
tap:
	$(call run,tap,web_tb,test_tap,$(abspath web_tb.sv),-GUPTIME_DIV=500000 --timing)
board:
	$(call run,board,nexys_a7_net_top,test_board,$(abspath xilinx_stubs.sv) $(NET)/board/nexys_a7_net_top.sv,\
		-GPHY_RST_CYCLES=20 -GFLASH_CYCLES=5000 -GSCAN_LOG2=2)

# PTP: a Sync every 1/32 s, so a few simulated seconds cover locking (a simulated second is
# ~1 minute here), with the gains linuxptp would use for that interval (ptp/ptp_model.py
# gains) and the frequency measured over 16 Syncs (FEST); 0.3 s master and 0.1 s Delay_Req
# timeouts. The board's build uses 1 Sync/s and linuxptp's FEST = 1.
PTP_INTERVAL ?= 0.03125
PTP_FEST ?= 16
PTP_MASTER_TIMEOUT ?= 15000000
PTP_DREQ_TIMEOUT ?= 5000000
export PTP_INTERVAL PTP_FEST PTP_MASTER_TIMEOUT PTP_DREQ_TIMEOUT
PTP_GAINS = $(shell cd $(NET)/ptp && python3 -c "from ptp_model import gains; \
	print(' '.join(f'-G{k}={v}' for k, v in gains($(PTP_INTERVAL), $(PTP_FEST)).items()))")
ptp: FAST = 1
ptp:
	$(call run,ptp,ptp_tb,test_ptp,$(abspath ptp_tb.sv),$(PTP_GAINS) \
		-GMASTER_TIMEOUT=$(PTP_MASTER_TIMEOUT) -GDREQ_TIMEOUT=$(PTP_DREQ_TIMEOUT) --timing)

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
