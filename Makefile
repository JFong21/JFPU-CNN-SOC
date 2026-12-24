# CNN accelerator SoC on jfpu_riscv.
#
#   make fw                     build firmware (fw/build/*.hex)
#   make sim                    build the Verilator SoC model
#   make run PROG=infer         run one firmware program in the SoC model
#   make test                   count + memtest + infer in the SoC model, UART path, then the cocotb unit tests
#   make uart-sim UART_N=20     host/cnn_host.py sends MNIST test images to the SoC model over a pty
#   make uart-proto             every UART command and error reply of detect.c and infer.c (TCP)
#   make dv                     cocotb unit tests only (dv/)
#   make ml                     retrain, quantize and export (needs torch, torchvision)
#   make export                 just re-export mem/, fw/model_params.h, golden/ from ml/build
#   make TRACE=1 run PROG=...   also dump soc.fst
#   make run PROG=... SIM_DIR=sim/obj_bp XVFLAGS=+define+BP_TRACE
#                               also write bp_trace.txt, every retired branch (guide 35)
#   make run PROG=detect        the person detector's golden frame through every layer, weights in
#                               DDR2 (the model preloaded); WMEM=0: the block RAM build
#   make run PROG=systest       the SoC system test (fw/systest.c), UART looped back
#   make run PROG=rtos          FreeRTOS: tasks sharing the CPU by the timer tick (fw/rtos.c, guide 33)
#   make run PROG=kws           the keyword spotter (KWS build, docs/learn/29): the 64 ROM test
#                               windows through the CNN, scores against the integer model
#   make kws-sim                the keyword spotter hearing a real test clip through the mic pin
#                               (kws/dv/test_kws_soc.py)
#   make soc-cov                systest, count, memtest and infer with Verilator coverage, into
#                               dv/build/cov and dv/build/fcov (dv/Makefile cov-regress calls it)
ROOT    := $(abspath .)
CORE    := ip/riscv-core
PROG    ?= infer
UART_DIV ?= 16
SIM_DIR := sim/obj
ifeq ($(VCOV),1)
SIM_DIR := sim/obj_cov
endif
ifneq ($(UART_DIV),16)
SIM_DIR := $(SIM_DIR)_div$(UART_DIV)
endif
VFLAGS  := --cc --exe --build -j 0 --top-module soc_top --assert -Wno-fatal -Wno-lint -Wno-style \
           -Wno-MULTIDRIVEN -O3 -CFLAGS -O1 -I$(ROOT)/beamformer/rtl -I$(ROOT)/spectro/rtl -I$(ROOT)/kws/rtl \
           -CFLAGS -I$(ROOT)/$(CORE)/tb
VFLAGS  += $(XVFLAGS)
ifeq ($(TRACE),1)
VFLAGS  += --trace
endif
ifeq ($(VCOV),1)
VFLAGS  += --coverage-line --coverage-toggle --coverage-underscore
endif
RUN_ARGS_systest := +uart_loop
RUN_ARGS_irqdemo := +uart_loop
RUN_ARGS_rtos    := +uart_loop +cycles=100000000
# the detector (fw/detect.c) has its own memory images and the BIG configuration
MEMDIR = $(if $(filter detect,$(PROG)),mem/det,$(if $(filter kws,$(PROG)),mem/kws,mem))
# the detector's weights live in DDR2 (WMEM=1, guide 22) unless WMEM=0 asks for the block RAM build
WMEM ?= 1
DET_WMEM = $(if $(filter detect,$(PROG)),$(WMEM),0)
# $(call mdir,dir,prog): where that program's model is built (the DDR2 detector gets its own)
mdir = $(1)/$(2)$(if $(and $(filter detect,$(2)),$(filter 1,$(WMEM))),_ddr)
MODEL = $(call mdir,$(SIM_DIR),$(PROG))
SIM_PARAMS = -GWEIGHT_INIT='"$(ROOT)/$(MEMDIR)/weights.hex"' -GBIAS_INIT='"$(ROOT)/$(MEMDIR)/bias.hex"' \
             -GIMAGE_INIT='"$(ROOT)/$(MEMDIR)/images.hex"' -GFW_HEX='"$(ROOT)/fw/hex/$(PROG).hex"' \
             $(if $(filter detect,$(PROG)),-GBIG=1 -GCOLS=16 $(SND_PARAMS)) \
             $(if $(filter 1,$(DET_WMEM)),-GWMEM=1 -CFLAGS -DDDR_CLK) \
             $(if $(filter detect rtos,$(PROG)),-GMEM_WORDS=8192) \
             $(if $(filter kws,$(PROG)),$(KWS_PARAMS)) \
             -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 -GUART_DIV=$(UART_DIV)

# the keyword spotter (PROG=kws): kws_io in slot 8 with the 2-channel mic front end
KWS_PARAMS = -GKWS=1 +define+BF_NMIC_OVERRIDE=2 -GSND_COEF='"$(ROOT)/beamformer/mem/fir_coef.hex"' \
             -GKWS_HANN='"$(ROOT)/spectro/mem/sp_hann.hex"' -GKWS_TW='"$(ROOT)/spectro/mem/sp_twiddle.hex"' \
             -GKWS_MEL='"$(ROOT)/kws/mem/kws_mel.hex"'

# the sound tracker's filter and delay tables (detector build only)
SND_PARAMS = -GSND_COEF='"$(ROOT)/beamformer/mem/fir_coef.hex"' -GSND_DELAY='"$(ROOT)/beamformer/mem/delay_tab.hex"'

RTL := $(shell cat rtl/soc.f)

fw:
	$(MAKE) -C fw

# one model per program, since the firmware is baked in through a parameter
$(MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp fw/hex/$(PROG).hex $(MEMDIR)/weights.hex
	@mkdir -p $(MODEL)
	verilator $(VFLAGS) $(SIM_PARAMS) -Mdir $(MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(MODEL).log 2>&1 || (tail -40 $(MODEL).log; false)

fw/hex/%.hex: fw
	@true

sim: fw $(MODEL)/Vsoc_top

run: sim
	$(MODEL)/Vsoc_top $(if $(filter 1,$(TRACE)),+trace) $(RUN_ARGS_$(PROG)) $(RUN_ARGS)

# JTAG debug (guide 36): stock OpenOCD + GDB debug fw/gdbdemo.c in the SoC model over
# remote_bitbang (sim/tb_soc.cpp +jtag=PORT). The model boots count; the GDB script loads
# gdbdemo.elf over JTAG itself. Needs openocd and gdb-multiarch (apt)
gdb-test: fw
	$(MAKE) sim PROG=count
	$(CORE)/tests/debug/run_gdb_test.sh fw/build/gdbdemo.elf $(call mdir,$(SIM_DIR),count)/Vsoc_top

test: fw
	$(MAKE) run PROG=count
	$(MAKE) run PROG=memtest
	$(MAKE) run PROG=systest
	$(MAKE) run PROG=irqdemo
	$(MAKE) run PROG=rtos
	$(MAKE) run PROG=infer
	$(MAKE) run PROG=detect
	$(MAKE) run PROG=kws
	$(MAKE) uart-sim
	$(MAKE) dv

# the real host script against the Verilator model over a pseudo-terminal
UART_N ?= 20
uart-sim:
	$(MAKE) sim PROG=infer
	python3 scripts/uart_sim.py $(SIM_DIR)/infer/Vsoc_top $(UART_N)

dv:
	$(MAKE) -C dv

# every command and error reply of the firmware's UART protocol, PC side, over TCP
# (scripts/uart_proto_sim.py). The overrun suites need a UART faster than the firmware's
# receive loop, so they use a model built with UART_DIV=$(FAST_DIV). With VCOV=1 only the
# short overrun suites run on a coverage model: the main suites move ~100M cycles of UART
# traffic, hours under coverage, and add functional bins rather than code coverage.
FAST_DIV ?= 3
uart-proto: uart-proto-detect uart-proto-infer
uart-proto-%: fw
	@mkdir -p dv/build/cov dv/build/fcov
	$(MAKE) --no-print-directory sim PROG=$* VCOV=
	python3 scripts/uart_proto_sim.py $(call mdir,sim/obj,$*)/Vsoc_top --prog $* --suite main
	$(MAKE) --no-print-directory sim PROG=$* UART_DIV=$(FAST_DIV)
	python3 scripts/uart_proto_sim.py $(call mdir,$(SIM_DIR)_div$(FAST_DIV),$*)/Vsoc_top --prog $* --suite overrun \
		--div $(FAST_DIV) $(if $(filter 1,$(VCOV)),--cov dv/build/cov/proto_$*_overrun.dat)

# firmware runs with coverage; each run's "@cov <bin>" console lines become functional
# coverage (dv/scripts/fw_cov.py)
SOC_COV_PROGS := systest count memtest infer
soc-cov: $(SOC_COV_PROGS:%=soc-cov-%)

soc-cov-%: fw
	@mkdir -p dv/build/cov dv/build/fcov
	$(MAKE) --no-print-directory sim VCOV=1 PROG=$*
	sim/obj_cov/$*/Vsoc_top $(RUN_ARGS_$*) +cov=dv/build/cov/soc_$*.dat > sim/obj_cov/$*.out \
		|| (tail -20 sim/obj_cov/$*.out; false)
	@tail -1 sim/obj_cov/$*.out
	python3 dv/scripts/fw_cov.py soc_$* sim/obj_cov/$*.out dv/build/fcov/soc_$*.json

kws-sim: fw
	$(MAKE) sim PROG=kws
	python3 -m pytest -q kws/dv/test_kws_soc.py

ml:
	cd ml && python3 train.py && python3 quantize.py && python3 intmodel.py && python3 export.py

export:
	cd ml && python3 export.py

clean:
	rm -rf sim/obj sim/obj_* sim/obj.*.log fw/build
	$(MAKE) -C dv clean

.PHONY: fw sim run test gdb-test kws-sim uart-sim uart-proto dv soc-cov ml export clean
