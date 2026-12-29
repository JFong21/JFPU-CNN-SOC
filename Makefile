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
#   make run PROG=ddrmnist      a program too big for on-chip memory, run from DDR2 through the CPU's
#                               caches (guide 37): fw/ddrboot.c in the on-chip memory starts
#                               fw/ddrmnist.c from the DDR2 model. ICACHE_SETS=256 DCACHE_SETS=256
#                               DC_WB=1 pick the caches (16-byte lines; DC_WB=0 write-through)
#   make nn-test                the MNIST CNN in software on the core's neural-network instructions
#                               (fw/swnn.c, guide 38), and again with them emulated in C (swnn_soft)
#   make llm-test               the tiny language model (guide 46): the SoC writes Shakespeare-like text
#                               on the UART, its matrix engine doing the products out of DDR2; the
#                               text must equal the PC reference's (llm/model/llm_ref.c) character for
#                               character; then software only, and tokens per second for both
#   make llm-chat-test          the board chat program (fw/llmchat.c, guide 47) with DDR2 empty: the
#                               PC program's protocol code loads the model over the UART, then a story
#                               longer than the context must equal llm_ref's (~15 min)
#   make llm-board-test         the same program on board/nexys_a7_llm_top.sv (Xilinx parts stubbed)
#   make learn-test             the learning build (guide 50): the self-test (engine scores == the
#                               accelerator's, engine training == reference == the CPU's), then over
#                               the UART one QMNIST writer's digits taught and learned; accuracy on
#                               that writer and on MNIST before and after, weights == reference
#   make learn-board-test       the same program on board/nexys_a7_learn_top.sv (board pins only, real UART
#                               speed and button debounce): learn, reset forgets, upload restores (guide 51)
#   make gps-test               the GPS receiver's blocks (guide 56): model vs IS-GPS-200, RTL bit exact
#                               with gps/model/gpshw.py (acquisition, tracking, a weak-signal fade, UDP)
#   make gps-soc-test           the GPS build end to end: a 25 s recording -> position fixes from the
#                               RISC-V firmware, vs the truth and vs the Python receiver (GPS_FILE source)
#   make gps-eth-test           the same chip fed over simulated Ethernet (UDP, a lost datagram filled)
#   make fp-test                the F extension (guide 43): fw/fpbench.c soft-float vs the core's FPU
#                               (identical results, cycle counts), and FreeRTOS saving FP registers
#   make gfx-test               the 3D graphics demo (fw/gfx.c, guide 39): 3 frames of a spinning torus
#                               drawn by the graphics unit into DDR2, every VGA frame off the pins
#                               compared pixel for pixel with gfx/model (gfx/dv/gfx_soc_test.py)
#   make xv6-test               xv6 (os/xv6, guide 41), a small Unix, booted from DDR2 on the core's MMU
#                               build (MMU=1 A_EXT=1): waits for the shell, runs commands over the UART
#   make xv6-run                the same model on a pseudo-terminal, to type at the shell yourself
#   make sd-test                the microSD controller against the card model (sd/, guide 44)
#   make xv6-sd-test            xv6 with its disk on a microSD card (SD=1): write files, reset (a second
#                               simulation on the same card image), read them back; host fsck
#                               (SD_SDHC=0: the same on a standard-capacity card)
#   make xv6-sd-cut-test        power cuts in the middle of a file write; xv6's log recovers (CUTS=all: every one)
#   make xv6-sd-run             xv6 on the microSD build on a pseudo-terminal, card image os/xv6/build/sd.img
#   make xv6-net-test           xv6 on the Ethernet build (NIC=1, guide 45) with a Linux TAP device on the
#                               RMII pins: Linux pings xv6, UDP both ways, hostile frames (needs root)
#   make xv6-net-run            the same model on a pseudo-terminal, TAP device xv6tap0 at 192.168.7.1
#   make xv6-net-smp-test       the network test's quick steps on two harts with the NIC (HARTS=2 NIC=1)
#   make xv6-board-image        os/xv6/build/sd_board.img: the bootable microSD card for the board (guide 67)
#   make xv6-board-test         xv6 on the board top (board/nexys_a7_xv6_top.sv): boots from the card
#                               model through fw/sdboot.c, shell, ping/UDP over a TAP device, reset (root)
#   make xv6-board-run          the same model on a pseudo-terminal, TAP device xv6tap0 at 192.168.7.1
#   make nic-test               the Ethernet controller's block tests (nic/dv, cocotb)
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
# ISSUE=2: the dual-issue CPU (guide 48). It has no debug module, so the model is built DEBUG=0
ISSUE ?= 1
ifeq ($(ISSUE),2)
SIM_DIR := $(SIM_DIR)_dual
endif
# OOO=1: the out-of-order CPU (guide 57). Like the dual-issue one it has no debug module
OOO ?= 0
ifeq ($(OOO),1)
SIM_DIR := $(SIM_DIR)_ooo
endif
# VEC=1: any program on a CPU with the vector unit (V_EXT=1, guide 54); its own model directory
VEC ?= 0
ifeq ($(VEC),1)
SIM_DIR := $(SIM_DIR)_vec
endif
VFLAGS  := --cc --exe --build -j 0 --top-module soc_top --assert -Wno-fatal -Wno-lint -Wno-style \
           -Wno-MULTIDRIVEN -O3 -CFLAGS -O1 -I$(ROOT)/beamformer/rtl -I$(ROOT)/spectro/rtl -I$(ROOT)/kws/rtl \
           -CFLAGS -I$(ROOT)/$(CORE)/tb $(ROOT)/sd/model/sd_img.c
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
# the learning build (PROG=learn) has 30 more images in its ROM: mem/learn/images.hex
IMGDIR = $(if $(filter learn,$(PROG)),mem/learn,$(MEMDIR))
# the detector's weights live in DDR2 (WMEM=1, guide 22) unless WMEM=0 asks for the block RAM build
WMEM ?= 1
DET_WMEM = $(if $(filter detect,$(PROG)),$(WMEM),0)
# programs that run from DDR2 through the CPU's caches (guide 37): the model's on-chip memory boots
# fw/ddrboot.c, and the DDR2 model starts out holding the program (fw/hex/<prog>.ddr.hex)
DDR_PROGS   := ddrmnist ddrcoremark
ICACHE_SETS ?= 256
DCACHE_SETS ?= 256
DC_WB       ?= 1
IS_DDR       = $(filter $(DDR_PROGS),$(PROG))
# DDR_LOAD=uart: the DDR2 model starts empty and the boot loader waits for the image on the UART
# (host/load_ddr.py; make ddr-uart-test)
DDR_LOAD    ?=
CACHE_TAG    = _c$(ICACHE_SETS)x$(DCACHE_SETS)$(if $(filter 0,$(DC_WB)),wt,wb)$(if $(DDR_LOAD),_$(DDR_LOAD))
RUN_ARGS_ddrmnist := +sw=0x8000
# the software CNN on the core's neural-network instructions (guide 38): 2 images, then SIM PASS
RUN_ARGS_swnn        := +sw=0x8000
RUN_ARGS_swnn_soft   := +sw=0x8000
RUN_ARGS_swnn_rqsoft := +sw=0x8000
RUN_ARGS_swvec       := +sw=0x8000
# the graphics demo: 3 frames (SW7..0); +vga=DIR also grabs the VGA frames
RUN_ARGS_gfx         := +sw=3
# $(call mdir,dir,prog): where that program's model is built (the DDR2 detector gets its own, and
# a DDR2 program one per cache configuration)
mdir = $(1)/$(2)$(if $(and $(filter detect,$(2)),$(filter 1,$(WMEM))),_ddr)$(if $(and $(filter gps,$(2)),$(filter 1,$(GPS_ETH))),_eth)$(if $(filter $(DDR_PROGS),$(2)),$(CACHE_TAG))
MODEL = $(call mdir,$(SIM_DIR),$(PROG))
SIM_PARAMS = -GWEIGHT_INIT='"$(ROOT)/$(MEMDIR)/weights.hex"' -GBIAS_INIT='"$(ROOT)/$(MEMDIR)/bias.hex"' \
             -GIMAGE_INIT='"$(ROOT)/$(IMGDIR)/images.hex"' \
             $(if $(IS_DDR),-GFW_HEX='"$(ROOT)/fw/hex/ddrboot.hex"' -GDDR_IMAGE='"$(if $(DDR_LOAD),,$(ROOT)/fw/hex/$(PROG).ddr.hex)"' \
                 -GICACHE_SETS=$(ICACHE_SETS) -GDCACHE_SETS=$(DCACHE_SETS) -GDC_WB=$(DC_WB) -CFLAGS -DDDR_CLK, \
                 -GFW_HEX='"$(ROOT)/fw/hex/$(PROG).hex"') \
             $(if $(filter detect,$(PROG)),-GBIG=1 -GCOLS=16 $(SND_PARAMS)) \
             $(if $(filter 1,$(DET_WMEM)),-GWMEM=1 -CFLAGS -DDDR_CLK) \
             $(if $(filter detect rtos coremark swnn_soft swnn_rqsoft gfx fpbench fpbench_fma fpbench_soft,$(PROG)),-GMEM_WORDS=8192) \
             $(if $(filter rtos_f,$(PROG)),-GMEM_WORDS=16384) \
             $(if $(filter $(FP_PROGS),$(PROG)),-GF_EXT=1) \
             $(if $(or $(filter $(VEC_PROGS),$(PROG)),$(filter 1,$(VEC))),-GV_EXT=1 -GVLANES=$(VLANES)) \
             $(if $(filter gfx,$(PROG)),-GGFX=1 -CFLAGS -DDDR_CLK) \
             $(if $(filter kws,$(PROG)),$(KWS_PARAMS)) \
             $(if $(filter llm llmchat,$(PROG)),$(LLM_PARAMS)) \
             $(if $(filter learn,$(PROG)),$(LEARN_PARAMS)) \
             $(if $(filter gps,$(PROG)),$(GPS_PARAMS)) \
             $(if $(filter wg wg_sim,$(PROG)),$(WG_PARAMS)) \
             $(if $(filter wg50 wg50_sim,$(PROG)),$(WG_PARAMS) -GCLK_HZ=50000000) \
             $(if $(filter 2,$(ISSUE)),-GISSUE=2 -GDEBUG=0) \
             $(if $(filter 1,$(OOO)),-GOOO=1 -GDEBUG=0) \
             -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 -GUART_DIV=$(UART_DIV)

# programs built for the F extension (guide 43) get a core with the FPU (F_EXT=1)
FP_PROGS := fpbench fpbench_fma rtos_f
RUN_ARGS_rtos_f  := +uart_loop +cycles=100000000
# programs built for the vector extension (guide 54, RVV 1.0 Zve32x) get a core with the vector
# unit (V_EXT=1); VLANES = 32-bit lanes (4 = 128 bits a cycle, the default)
VEC_PROGS := swvec
VLANES    ?= 4

# the keyword spotter (PROG=kws): kws_io in slot 8 with the 2-channel mic front end
KWS_PARAMS = -GKWS=1 +define+BF_NMIC_OVERRIDE=2 -GSND_COEF='"$(ROOT)/beamformer/mem/fir_coef.hex"' \
             -GKWS_HANN='"$(ROOT)/spectro/mem/sp_hann.hex"' -GKWS_TW='"$(ROOT)/spectro/mem/sp_twiddle.hex"' \
             -GKWS_MEL='"$(ROOT)/kws/mem/kws_mel.hex"'

# the language model (PROG=llm, guide 46): the matrix engine in slot 8, the caches (the core reads
# the embeddings out of DDR2 through them; the software-only run, its weights too), the model image
# preloaded in DDR2
LLM_PARAMS = -GLLM=1 -GLLM_INIT='"$(if $(filter llmchat,$(PROG)),,$(ROOT)/mem/llm/model.hex)"' -GICACHE_SETS=256 -GDCACHE_SETS=256 -GMEM_WORDS=16384 -CFLAGS -DDDR_CLK
RUN_ARGS_llm := +cycles=400000000
# the board chat program (PROG=llmchat, guide 47): DDR2 starts empty, as on a board after
# programming, and the PC loads the model over the UART (host/llm_chat.py; make llm-chat-test)
RUN_ARGS_llmchat := +tcp=5556 +cycles=4000000000

# the learning build (PROG=learn, guide 50): the on-device learning engine in slot 8, 32 KiB of
# memory (the CPU's copy of the layer), 130 images in the ROM. SW15: the self-test first
LEARN_PARAMS = -GLEARN=1 -GMEM_WORDS=8192 -GIMAGE_WORDS=25480
RUN_ARGS_learn := +sw=0x8000 +cycles=200000000

# the GPS receiver (PROG=gps, guide 56): gps_unit in slot 8, 64 KiB of memory (soft-float doubles),
# the samples straight from a file (GPS_FILE=...) through DPI instead of the Ethernet; GPS_ETH=1
# builds it with the samples over RMII instead (model sim/obj/gps_eth, +udp=PORT, gps-eth-test)
GPS_ETH   ?= 0
GPS_PARAMS = -GGPS=1 -GMEM_WORDS=16384 $(if $(filter 1,$(GPS_ETH)),,+define+GPS_FILE_SRC)
GPS_SRC    = $(if $(and $(filter gps,$(PROG)),$(filter-out 1,$(GPS_ETH))),$(ROOT)/gps/dv/gps_src.cpp)
RUN_ARGS_gps := +sw=5 +cycles=2000000000

# the WireGuard endpoint (PROG=wg_sim, guide 62): wg_unit in slot 8 on the RMII pins, 32 KiB of
# memory. wg_sim's timers run 100x fast (fw/Makefile WG_TDIV); +tap=NAME puts it on a Linux TAP
WG_PARAMS = -GWG=1 -GMEM_WORDS=8192
RUN_ARGS_wg_sim := +cycles=200000000
# wg50_sim: the 50 MHz board build (-clk_mhz 50): CLK_HZ 50 MHz in the SoC and the firmware, and
# the model run with +eth1x (eth_clk = clk); make wg-soc-test-50
RUN_ARGS_wg50_sim := +cycles=200000000 +eth1x

# the sound tracker's filter and delay tables (detector build only)
SND_PARAMS = -GSND_COEF='"$(ROOT)/beamformer/mem/fir_coef.hex"' -GSND_DELAY='"$(ROOT)/beamformer/mem/delay_tab.hex"'

RTL := $(shell cat rtl/soc.f)

fw:
	$(MAKE) -C fw

# one model per program, since the firmware is baked in through a parameter
FW_DEPS = $(if $(IS_DDR),fw/hex/ddrboot.hex fw/hex/$(PROG).ddr.hex,fw/hex/$(PROG).hex)
$(MODEL)/Vsoc_top: $(RTL) $(wildcard $(CORE)/rtl/*.sv) sim/tb_soc.cpp sim/tb_models.hpp $(FW_DEPS) $(MEMDIR)/weights.hex $(IMGDIR)/images.hex $(if $(filter llm llmchat,$(PROG)),mem/llm/model.hex)
	@mkdir -p $(MODEL)
	verilator $(VFLAGS) $(SIM_PARAMS) -Mdir $(MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp $(GPS_SRC) -o Vsoc_top > $(MODEL).log 2>&1 || (tail -40 $(MODEL).log; false)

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
	$(MAKE) ddr-test
	$(MAKE) nn-test
	$(MAKE) dv

# the MNIST CNN in software on the core's neural-network instructions (guide 38), and the same
# code with the instructions emulated in C: both must give the accelerator's exact scores
nn-test: fw
	$(MAKE) run PROG=swnn
	$(MAKE) run PROG=swnn_soft

# the learning build (guide 50): the self-test, then one QMNIST writer taught over the UART by
# host/learn_digits.py's own code (learn/dv/learn_soc_test.py, ~4 min)
learn-test: fw
	$(MAKE) sim PROG=learn
	python3 learn/dv/learn_soc_test.py $(call mdir,$(SIM_DIR),learn)/Vsoc_top

# the learning build's board top (guide 51, ~2 min)
learn-board-test: fw
	python3 -m pytest -q -s learn/dv/test_learn_board.py

# the GPS receiver (guide 56): gps-test is the block level (model vs IS-GPS-200, RTL vs the
# bit-exact model, ~2 min); gps-soc-test the whole chip from a 25 s recording through the file
# source to position fixes, checked against the truth and against the Python receiver replaying
# the firmware's channel starts (~30 min); gps-eth-test the same chip fed over simulated RMII
# with UDP datagrams (one lost, one to another port) for 10 s (~15 min)
gps-test:
	python3 -m pytest -q gps/dv/test_gps.py

gps-soc-test: fw
	$(MAKE) sim PROG=gps
	python3 gps/dv/gps_soc_test.py $(call mdir,$(SIM_DIR),gps)/Vsoc_top

# the WireGuard endpoint (guide 62): wg-test is the model and the blocks (RFC test vectors, the
# model against an unmodified wireguard-go, the RTL against the model, ~10 min); wg-soc-test the
# whole chip on a TAP device against wireguard-go (root, ~15 min)
wg-test:
	python3 -m pytest -q wg/model/test_vectors.py wg/dv/test_fw_crypto.py
	sudo -n true 2>/dev/null && python3 -m pytest -q wg/model/test_peer_wggo.py || echo "wg-test: skipped the wireguard-go test (needs root)"
	$(MAKE) -C wg/dv
wg-soc-test: fw
	$(MAKE) sim PROG=wg_sim
	python3 wg/dv/wg_soc_test.py $(SIM_DIR)/wg_sim/Vsoc_top
# the same test on the 50 MHz board build: system clock = Ethernet clock, firmware for 50 MHz
wg-soc-test-50: fw
	$(MAKE) sim PROG=wg50_sim
	python3 wg/dv/wg_soc_test.py $(SIM_DIR)/wg50_sim/Vsoc_top +eth1x

gps-eth-test: fw
	$(MAKE) sim PROG=gps GPS_ETH=1
	python3 gps/dv/gps_eth_test.py $(SIM_DIR)/gps_eth/Vsoc_top

# the tiny language model (guide 46): the SoC generates text over its UART on the matrix engine,
# character for character the PC reference's and the Python integer model's; then the same start
# with every product on the core (software only), and the tokens per second of both
llm-test: fw
	$(MAKE) sim PROG=llm
	python3 llm/dv/llm_soc_test.py $(call mdir,$(SIM_DIR),llm)/Vsoc_top mem/llm/model.hex

# the board chat program (guide 47) on the SoC model with DDR2 empty, driven by host/llm_chat.py's
# own protocol code over TCP: no model -> load the 897 KiB image over the UART -> a story longer
# than the context (it slides), character for character llm_ref's "story"; stopping one; the
# software-only path (~15 min)
llm-chat-test: fw
	$(MAKE) sim PROG=llmchat
	python3 llm/dv/llm_chat_test.py $(call mdir,$(SIM_DIR),llmchat)/Vsoc_top mem/llm/model.hex

# the same program on the board top (board/nexys_a7_llm_top.sv: MMCM, reset, the MIG's user
# interface, the UART pins at 1 Mbaud), Xilinx primitives and the MIG stubbed, DDR2 preloaded
llm-board-test: fw
	python3 -m pytest -q llm/dv/test_llm_board.py

# the F extension (guide 43): one float workload soft-float and on the FPU. The FPU build without
# fused multiply-adds must print the soft build's checksums bit for bit (IEEE 754 leaves one right
# answer); then the fused build, and FreeRTOS saving the FP registers across task switches
# dual-issue CPU (guide 48): each program prints the same on both cores; only the cycle counts
# (and CoreMark's timing lines) may differ
DUAL_PROGS ?= count systest irqdemo memtest swnn coremark
DUAL_NORM = sed -E '/[Cc]ycles|[Tt]icks|[Tt]ime|[Ss]ec|total/s/[0-9]+(\.[0-9]+)?/N/g'
dual-test: fw
	@mkdir -p sim/dual-test
	@for p in $(DUAL_PROGS); do \
		for i in 1 2; do \
			$(MAKE) -s run PROG=$$p ISSUE=$$i > sim/dual-test/$$p.$$i.out 2>&1 \
				|| { tail -20 sim/dual-test/$$p.$$i.out; echo "dual-test: $$p failed (ISSUE=$$i)"; exit 1; }; \
			$(DUAL_NORM) sim/dual-test/$$p.$$i.out > sim/dual-test/$$p.$$i.n; \
		done; \
		diff sim/dual-test/$$p.1.n sim/dual-test/$$p.2.n \
			|| { echo "dual-test: $$p output differs"; exit 1; }; \
		echo "dual-test: $$p same output, cycles $$(grep -o 'after [0-9]*' sim/dual-test/$$p.1.out | cut -c7-) -> $$(grep -o 'after [0-9]*' sim/dual-test/$$p.2.out | cut -c7-)"; \
	done

# guide 57: the out-of-order CPU runs the same programs and prints the same as the single-issue one
OOO_PROGS ?= $(DUAL_PROGS)
ooo-test: fw
	@mkdir -p sim/ooo-test
	@for p in $(OOO_PROGS); do \
		for o in 0 1; do \
			$(MAKE) -s run PROG=$$p OOO=$$o > sim/ooo-test/$$p.$$o.out 2>&1 \
				|| { tail -20 sim/ooo-test/$$p.$$o.out; echo "ooo-test: $$p failed (OOO=$$o)"; exit 1; }; \
			$(DUAL_NORM) sim/ooo-test/$$p.$$o.out > sim/ooo-test/$$p.$$o.n; \
		done; \
		diff sim/ooo-test/$$p.0.n sim/ooo-test/$$p.1.n \
			|| { echo "ooo-test: $$p output differs"; exit 1; }; \
		echo "ooo-test: $$p same output, cycles $$(grep -o 'after [0-9]*' sim/ooo-test/$$p.0.out | cut -c7-) -> $$(grep -o 'after [0-9]*' sim/ooo-test/$$p.1.out | cut -c7-)"; \
	done

# guide 54: the vector unit. swvec (the MNIST network with RVV intrinsics) on 100 images, every
# score equal to the integer model's; then programs that don't use vectors, on the CPU with the
# unit (VEC=1), each printing what it prints on the CPU without it apart from cycle counts
VEC_SAME ?= count systest irqdemo memtest swnn
vec-test: fw
	@mkdir -p sim/vec-test
	$(MAKE) -s run PROG=swvec RUN_ARGS=+sw=0xE400 > sim/vec-test/swvec.out 2>&1 || { tail -20 sim/vec-test/swvec.out; false; }
	@test "$$(grep -c '^vec img .* match' sim/vec-test/swvec.out)" = 100 || { grep MISMATCH sim/vec-test/swvec.out; echo "vec-test: swvec scores differ"; false; }
	@echo "vec-test: swvec 100/100 images match, $$(grep -o 'total [0-9]*' sim/vec-test/swvec.out | tail -1) cycles for the last"
	@for p in $(VEC_SAME); do \
		for v in 0 1; do \
			$(MAKE) -s run PROG=$$p VEC=$$v > sim/vec-test/$$p.$$v.out 2>&1 \
				|| { tail -20 sim/vec-test/$$p.$$v.out; echo "vec-test: $$p failed (VEC=$$v)"; exit 1; }; \
			$(DUAL_NORM) sim/vec-test/$$p.$$v.out > sim/vec-test/$$p.$$v.n; \
		done; \
		diff sim/vec-test/$$p.0.n sim/vec-test/$$p.1.n || { echo "vec-test: $$p output differs"; exit 1; }; \
		echo "vec-test: $$p same output, cycles $$(grep -o 'after [0-9]*' sim/vec-test/$$p.0.out | cut -c7-) -> $$(grep -o 'after [0-9]*' sim/vec-test/$$p.1.out | cut -c7-)"; \
	done

fp-test: fw
	@mkdir -p $(SIM_DIR)
	$(MAKE) run PROG=fpbench_soft > $(SIM_DIR)/fpbench_soft.out || { cat $(SIM_DIR)/fpbench_soft.out; false; }
	@grep "^fp\|SIM" $(SIM_DIR)/fpbench_soft.out
	$(MAKE) run PROG=fpbench > $(SIM_DIR)/fpbench.out || { cat $(SIM_DIR)/fpbench.out; false; }
	@grep "^fp\|SIM" $(SIM_DIR)/fpbench.out
	$(MAKE) run PROG=fpbench_fma
	@grep "checksum" $(SIM_DIR)/fpbench_soft.out | sed 's/ cycles [0-9]*//' > $(SIM_DIR)/fpbench_soft.ck
	@grep "checksum" $(SIM_DIR)/fpbench.out | sed 's/ cycles [0-9]*//' > $(SIM_DIR)/fpbench.ck
	@test -s $(SIM_DIR)/fpbench.ck && diff $(SIM_DIR)/fpbench_soft.ck $(SIM_DIR)/fpbench.ck \
		&& echo "fp-test: FPU results identical to soft-float, bit for bit" \
		|| { echo "fp-test: FPU and soft-float results differ"; false; }
	gcc -O2 -ffp-contract=off -fno-math-errno -DFP_HOST fw/fpbench.c -o $(SIM_DIR)/fpbench_host -lm
	@$(SIM_DIR)/fpbench_host | grep "checksum" | sed 's/ cycles [0-9]*//' > $(SIM_DIR)/fpbench_host.ck
	@diff $(SIM_DIR)/fpbench_host.ck $(SIM_DIR)/fpbench.ck && echo "fp-test: and identical to the PC's own floats" \
		|| { echo "fp-test: FPU and the PC build differ"; false; }
	$(MAKE) run PROG=rtos_f

# the 3D graphics demo against the model (guide 39): the host build of the firmware's geometry
# (gfx/model/geom_host.c) -> gfxmodel.py -> the frames the VGA pins must show
gfx-test: fw
	$(MAKE) sim PROG=gfx
	python3 gfx/dv/gfx_soc_test.py $(call mdir,$(SIM_DIR),gfx)/Vsoc_top

# programs from DDR2 through the CPU caches (guide 37): both programs preloaded in the DDR2
# model, then CoreMark sent over the UART to the boot loader by host/load_ddr.py
ddr-test: fw
	$(MAKE) run PROG=ddrmnist
	$(MAKE) run PROG=ddrcoremark
	$(MAKE) ddr-uart-test

DDR_PORT ?= 5571
ddr-uart-test: DDR_LOAD = uart
ddr-uart-test: fw
	$(MAKE) sim PROG=ddrcoremark DDR_LOAD=uart
	python3 scripts/ddr_uart_sim.py $(call mdir,$(SIM_DIR),ddrcoremark)/Vsoc_top fw/build/ddrcoremark.img $(DDR_PORT)

# the real host script against the Verilator model over a pseudo-terminal
UART_N ?= 20
uart-sim:
	$(MAKE) sim PROG=infer
	python3 scripts/uart_sim.py $(SIM_DIR)/infer/Vsoc_top $(UART_N)

# secure boot (guide 49): the SECURE build, whose on-chip memory holds the secure boot ROM
# (fw/sboot.c) and whose secure boot unit trusts the TEST key in sboot/keys/ (never a real board's
# key: its private half is in this repository). One model per ROM, the DDR2 image chosen when it
# starts (+ddr_image=): sboot uses the SHA-256 engine, sboot_sw the same ROM in software.
# SB_MIN_SVN: the lowest security version the models accept (the rollback test signs one below).
# The sboot model is a development board (SB_DBG_OK=1: a debug-signed image opens JTAG); the
# sboot_sw model a production one (SB_DBG_OK=0: it never does), which the JTAG test checks too.
#   make sb-test     signs images, then boots good, altered, wrong-key, cut-off and old ones, over
#                    the UART too, checks the lock and the JTAG gate, and prints boot times
SB_KEY      := sboot/keys/TEST-ONLY-key.json
SB_KEYHASH   = $(shell python3 -c "import json; print(json.load(open('$(SB_KEY)'))['keyhash'])")
SB_MIN_SVN  ?= 1
SB_PARAMS    = -GSECURE=1 -GSB_KEYHASH="256'h$(SB_KEYHASH)" -GSB_MIN_SVN=$(SB_MIN_SVN) \
               -GICACHE_SETS=256 -GDCACHE_SETS=256 -GDC_WB=1 -CFLAGS -DDDR_CLK \
               -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 -GUART_DIV=$(UART_DIV)
SB_MODEL     = $(SIM_DIR)/sboot
SB_MODEL_SW  = $(SIM_DIR)/sboot_sw

# $(call sb_model,rom,dbg_ok): one SECURE model with that ROM
define sb_model
	@mkdir -p $(@D)
	verilator $(VFLAGS) $(SB_PARAMS) -GSB_DBG_OK=$(2) -GFW_HEX='"$(ROOT)/fw/hex/$(1).hex"' -Mdir $(@D) -F $(CORE)/rv32i_core.f \
		$(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(@D).log 2>&1 || (tail -40 $(@D).log; false)
endef
$(SB_MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/sboot.hex $(SB_KEY)
	$(call sb_model,sboot,1)
$(SB_MODEL_SW)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/sboot_sw.hex $(SB_KEY)
	$(call sb_model,sboot_sw,0)

sb-sim: fw $(SB_MODEL)/Vsoc_top $(SB_MODEL_SW)/Vsoc_top

sb-test: sb-sim
	python3 scripts/sboot_sim.py --hw $(SB_MODEL)/Vsoc_top --sw $(SB_MODEL_SW)/Vsoc_top --min-svn $(SB_MIN_SVN)

# xv6 (guide 41): the kernel image boots from the DDR2 model through fw/ddrboot.c, on a core with
# S/U modes, the Sv32 MMU and the A extension. The model reads the image when it starts, so a kernel
# change needs no Verilator rebuild. 8 MB of DDR2 model (DDR_SIM_AW=19) for xv6's PHYS_MB.
XV6_MODEL  = $(SIM_DIR)/xv6
XV6_IMAGE  = $(ROOT)/os/xv6/build/xv6.ddr.hex
XV6_PORT  ?= 5591
XV6_PARAMS = -GFW_HEX='"$(ROOT)/fw/hex/ddrboot.hex"' -GDDR_IMAGE='"$(XV6_IMAGE)"' \
             -GICACHE_SETS=256 -GDCACHE_SETS=256 -GDC_WB=1 -GMMU=1 -GA_EXT=1 -GDDR_SIM_AW=19 \
             -CFLAGS -DDDR_CLK -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 -GUART_DIV=$(UART_DIV)

xv6:
	$(MAKE) -C os/xv6

$(XV6_MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/ddrboot.hex
	@mkdir -p $(XV6_MODEL)
	verilator $(VFLAGS) $(XV6_PARAMS) -Mdir $(XV6_MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(XV6_MODEL).log 2>&1 || (tail -40 $(XV6_MODEL).log; false)

xv6-sim: fw xv6 $(XV6_MODEL)/Vsoc_top

xv6-test: xv6-sim
	python3 scripts/xv6_sim.py $(XV6_MODEL)/Vsoc_top $(XV6_PORT)

xv6-run: xv6-sim
	$(XV6_MODEL)/Vsoc_top +pty +cycles=0xffffffffffff

# xv6 with its disk on a microSD card (guide 44): the same kernel finds the controller (SD=1) and
# the card model in soc_top, which holds a raw card image (os/xv6/mksdimg.py: MBR + fs.img)
# SD_SDHC=0: the card model is a standard-capacity card (byte addresses, CMD16, CSD 1.0)
SD_SDHC    ?= 1
XV6SD_MODEL = $(SIM_DIR)/xv6sd$(if $(filter 0,$(SD_SDHC)),_sc)
XV6SD_IMAGE = $(ROOT)/os/xv6/build/sd.img

$(XV6SD_MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/ddrboot.hex sd/model/sd_img.c
	@mkdir -p $(XV6SD_MODEL)
	verilator $(VFLAGS) $(XV6_PARAMS) -GSD=1 -GSD_SDHC=$(SD_SDHC) -Mdir $(XV6SD_MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(XV6SD_MODEL).log 2>&1 || (tail -40 $(XV6SD_MODEL).log; false)

sd-test:
	$(MAKE) -C sd test

xv6-sd-sim: fw xv6 $(XV6SD_MODEL)/Vsoc_top

xv6-sd-test: xv6-sd-sim
	python3 scripts/xv6_sd_sim.py $(XV6SD_MODEL)/Vsoc_top --port $(XV6_PORT) persist

CUTS ?= phases
xv6-sd-cut-test: xv6-sd-sim
	python3 scripts/xv6_sd_sim.py $(XV6SD_MODEL)/Vsoc_top --port $(XV6_PORT) cut --cuts $(CUTS)

xv6-sd-run: xv6-sd-sim
	@test -f $(XV6SD_IMAGE) || python3 os/xv6/mksdimg.py os/xv6/build/fs.img $(XV6SD_IMAGE)
	$(XV6SD_MODEL)/Vsoc_top +ddr_image=$(XV6_IMAGE) +sd_image=$(XV6SD_IMAGE) +pty +cycles=0xffffffffffff

# xv6 on the network (guide 45): the CPU's Ethernet controller in slot 8 (NIC=1) and a Linux TAP
# device on its RMII pins (sim/tb_soc.cpp +tap=). The same kernel image as xv6-test: it finds the
# controller by its ID register. Root (or CAP_NET_ADMIN) makes the TAP device: scripts/xv6_net_sim.py.
XV6NET_MODEL = $(SIM_DIR)/xv6net
NET_TAP     ?= xv6tap0

$(XV6NET_MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/ddrboot.hex
	@mkdir -p $(XV6NET_MODEL)
	verilator $(VFLAGS) $(XV6_PARAMS) -GNIC=1 -Mdir $(XV6NET_MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(XV6NET_MODEL).log 2>&1 || (tail -40 $(XV6NET_MODEL).log; false)

xv6-net-sim: fw xv6 $(XV6NET_MODEL)/Vsoc_top

xv6-net-test: xv6-net-sim
	python3 scripts/xv6_net_sim.py $(XV6NET_MODEL)/Vsoc_top --port $(XV6_PORT) --tap $(NET_TAP)

xv6-net-run: xv6-net-sim
	python3 scripts/xv6_net_sim.py $(XV6NET_MODEL)/Vsoc_top --port $(XV6_PORT) --tap $(NET_TAP) --setup-only
	$(XV6NET_MODEL)/Vsoc_top +ddr_image=$(XV6_IMAGE) +tap=$(NET_TAP) +pty +cycles=0xffffffffffff

# the same kernel on two harts with the NIC (guide 42 + 45): the two-hart model's parameters
# (SMP_PARAMS, below) plus NIC=1, and the network test without its flood and fuzz steps (those
# take ~1000x real time and only ask for survival, which the one-hart test covers). The first
# send's atomic on a page not yet in the TLB froze this build until the core's lock fix
XV6NETSMP_MODEL = $(SIM_DIR)/xv6net_smp

$(XV6NETSMP_MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/ddrboot.hex
	@mkdir -p $(XV6NETSMP_MODEL)
	verilator $(VFLAGS) $(SMP_PARAMS) -GNIC=1 -Mdir $(XV6NETSMP_MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(XV6NETSMP_MODEL).log 2>&1 || (tail -40 $(XV6NETSMP_MODEL).log; false)

xv6-net-smp-sim: fw xv6 $(XV6NETSMP_MODEL)/Vsoc_top

xv6-net-smp-test: xv6-net-smp-sim
	python3 scripts/xv6_net_sim.py $(XV6NETSMP_MODEL)/Vsoc_top --port $(XV6_PORT) --tap $(NET_TAP) --quick

nic-test:
	$(MAKE) -C nic/dv

# xv6 on the board top (guide 67): board/nexys_a7_xv6_top.sv through its pins only, the Xilinx
# parts stubbed (dv/tb/xilinx_stubs.sv: the MIG's DDR2 model starts empty), the microSD card model
# on the slot holding a bootable card image (os/xv6/mksdimg.py --kernel), a Linux TAP device behind
# the PHY's RMII pins, clocked by the FPGA's own ETH_REFCLK (sim/tb_xv6_board.cpp). fw/sdboot.c
# reads the kernel off the card into DDR2; then the shell, a file, ping and UDP both ways, the CPU
# reset button (the card boot again, the file still there) and an empty slot
# (scripts/xv6_board_sim.py, root for the TAP device, ~25 min). The model's UART runs at
# 3.125 Mbaud (the board: 115200) so the console isn't the slow part.
XV6BOARD_MODEL = $(SIM_DIR)/xv6board
XV6BOARD_BAUD  = 3125000
XV6BOARD_IMAGE = $(ROOT)/os/xv6/build/sd_board.img

$(XV6BOARD_MODEL)/Vxv6_board_tb: $(RTL) board/nexys_a7_xv6_top.sv sim/xv6_board_tb.sv sim/tb_xv6_board.cpp sim/tb_models.hpp dv/tb/xilinx_stubs.sv $(CORE)/rv32i_core.f fw/hex/sdboot.hex sd/model/sd_img.c
	@mkdir -p $(XV6BOARD_MODEL)
	verilator --cc --exe --build -j 0 --top-module xv6_board_tb --assert -Wno-fatal -Wno-lint -Wno-style \
		-Wno-MULTIDRIVEN -Wno-TIMESCALEMOD -O3 -CFLAGS -O1 -I$(ROOT)/beamformer/rtl -I$(ROOT)/spectro/rtl -I$(ROOT)/kws/rtl \
		-CFLAGS -I$(ROOT)/$(CORE)/tb -CFLAGS -I$(ROOT)/sim '+define+FW_HEX="$(ROOT)/fw/hex/sdboot.hex"' +define+MIG_AW=19 \
		-GUART_BAUD=$(XV6BOARD_BAUD) -Mdir $(XV6BOARD_MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) \
		$(ROOT)/dv/tb/xilinx_stubs.sv $(ROOT)/board/nexys_a7_xv6_top.sv $(ROOT)/sim/xv6_board_tb.sv \
		$(ROOT)/sim/tb_xv6_board.cpp $(ROOT)/sd/model/sd_img.c -o Vxv6_board_tb > $(XV6BOARD_MODEL).log 2>&1 \
		|| (tail -40 $(XV6BOARD_MODEL).log; false)

# the card image to write to a real microSD card (guide 67): MBR, the kernel partition, the file system
xv6-board-image: xv6
	python3 os/xv6/mksdimg.py os/xv6/build/fs.img $(XV6BOARD_IMAGE) --kernel os/xv6/build/xv6.img

xv6-board-sim: fw xv6-board-image $(XV6BOARD_MODEL)/Vxv6_board_tb

xv6-board-test: xv6-board-sim
	python3 scripts/xv6_board_sim.py $(XV6BOARD_MODEL)/Vxv6_board_tb --port $(XV6_PORT) --tap $(NET_TAP) \
		--uart-div $$((100000000 / $(XV6BOARD_BAUD)))

xv6-board-run: xv6-board-sim
	python3 scripts/xv6_net_sim.py $(XV6NET_MODEL)/Vsoc_top --port $(XV6_PORT) --tap $(NET_TAP) --setup-only
	cp $(XV6BOARD_IMAGE) $(XV6BOARD_MODEL)/run.img
	$(XV6BOARD_MODEL)/Vxv6_board_tb +sd_image=$(XV6BOARD_MODEL)/run.img +tap=$(NET_TAP) +pty \
		+uart_div=$$((100000000 / $(XV6BOARD_BAUD)))

# two harts (guide 42): HARTS=2, coherent write-through caches (rv32i_coh), the shared CLINT, the
# bus lock for atomics. One model; the DDR2 image is chosen when it starts (+ddr_image=):
#   make smp-test       fw/smptest.c: coherence, atomics, IPIs, per-hart timers, code, speedup
#   make xv6-smp-test   xv6 on both harts (the same shell test as xv6-test)
#   make xv6-smp-run    the same model on a pseudo-terminal
SMP_MODEL  = $(SIM_DIR)/smp
SMP_PARAMS = -GFW_HEX='"$(ROOT)/fw/hex/ddrboot.hex"' -GHARTS=2 \
             -GICACHE_SETS=256 -GDCACHE_SETS=256 -GDC_WB=0 -GMMU=1 -GA_EXT=1 -GDDR_SIM_AW=19 \
             -CFLAGS -DDDR_CLK -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 -GUART_DIV=$(UART_DIV)

$(SMP_MODEL)/Vsoc_top: $(RTL) sim/tb_soc.cpp sim/tb_models.hpp $(CORE)/rv32i_core.f fw/hex/ddrboot.hex
	@mkdir -p $(SMP_MODEL)
	verilator $(VFLAGS) $(SMP_PARAMS) -Mdir $(SMP_MODEL) -F $(CORE)/rv32i_core.f $(addprefix $(ROOT)/,$(RTL)) $(ROOT)/sim/tb_soc.cpp -o Vsoc_top > $(SMP_MODEL).log 2>&1 || (tail -40 $(SMP_MODEL).log; false)

smp-sim: fw $(SMP_MODEL)/Vsoc_top

smp-test: smp-sim
	$(SMP_MODEL)/Vsoc_top +ddr_image=$(ROOT)/fw/hex/smptest.ddr.hex +cycles=20000000

xv6-smp-test: smp-sim xv6
	python3 scripts/xv6_sim.py $(SMP_MODEL)/Vsoc_top $(XV6_PORT) --harts 2 +ddr_image=$(XV6_IMAGE)

xv6-smp-run: smp-sim xv6
	$(SMP_MODEL)/Vsoc_top +ddr_image=$(XV6_IMAGE) +pty +cycles=0xffffffffffff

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

.PHONY: fw sim run test wg-test wg-soc-test wg-soc-test-50 sb-sim sb-test gdb-test learn-test learn-board-test gps-test gps-soc-test gps-eth-test llm-test llm-chat-test llm-board-test kws-sim uart-sim uart-proto dv soc-cov ml export clean xv6 xv6-sim xv6-test xv6-run smp-sim smp-test xv6-smp-test xv6-smp-run xv6-net-smp-sim xv6-net-smp-test xv6-board-image xv6-board-sim xv6-board-test xv6-board-run \
        sd-test xv6-sd-sim xv6-sd-test xv6-sd-cut-test xv6-sd-run xv6-net-sim xv6-net-test xv6-net-run nic-test
