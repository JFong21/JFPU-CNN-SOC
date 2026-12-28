# cocotb tests for the CNN SoC, simulated with Verilator (spec 9).
# Block level: every block on its own against a Python model. Integration level:
# soc_fabric (interconnect + every slave, no CPU) under a pyuvm environment, and the
# whole SoC running fw/systest.c on the real core (top-level Makefile, soc-cov).
#
#   make -C dv                 every block below, then the fabric
#   make -C dv pe | array | act_buf | requant | uart | gpio | rom | bus | accel | fabric
#   make -C dv accel_big | video_eth | bus_big | fabric_big     the detector (BIG) build
#   make -C dv accel_big_pipe   the BIG build without zero skipping (ZSKIP=0, guide 30)
#   make -C dv bus_kws         the keyword-spotting build's map (kws_io in slot 8)
#   make -C dv accel_ddr | wcache   the detector's weights in DDR2 (guide 22)
#   make -C dv snd             the sound tracker (mic array direction + pan servo + stepper)
#   make -C dv snd_ring        the same with the circular mic array (72 beams, 360 degrees)
#   make -C dv stepper         the stepper pan drive on its own
#   make -C dv sar             the search-and-rescue payload slot (Lepton, MAVLink UART, drop, beacon)
#   make -C dv thermal_stats   its tile statistics on their own, a pixel every clock (the stage's alignment)
#   make -C dv vga | cam | video_sys   the smart camera's VGA output, camera input, and both on
#                              the frame RAM with Ethernet
#   make -C dv board            the Nexys A7 tops' clocking / reset / pins (board_base,
#                               board_mmcm, board_det, board_pins), Xilinx primitives stubbed
#   make -C dv accel TESTCASE=test_layers N_IMAGES=10 SEED=3
#   make -C dv VCOV=1 <blocks> also collect Verilator line/branch/toggle coverage (not with
#                              -j: every Verilator run writes ./coverage.dat)
#   make -C dv det_soc         the detector SoC on fw/detect.c: RMII, UART frames (~15 min)
#   make -C dv track_soc       the detector SoC with mics and servo: a sound turns the servo
#   make -C dv sar_soc         the detector SoC running fw/sar.c: thermal finds, MAVLink, release
#   make -C dv sar_link        fw/sar.c (interrupts) and fw/hex/sar_poll.hex under a saturated MAVLink line
#   make -C dv cam_soc         the detector SoC on fw/detect.c with a model camera: smart camera,
#                              people counter over UDP, zone alarm, CPU reset mid-frame
#   make -C dv camtrack_soc    the sound tracker and the camera together (SW1 + SW3): a sound turns
#                              the camera, then it keeps the person centred (drawn magenta)
#   make -C dv cov-regress     every block + fabric + board + the firmware SoC runs and the
#                              UART protocol suites (make uart-proto) with coverage,
#                              then both reports (build/cov/*.json, COVERAGE.md has the numbers)
#   make -C dv cov-report      just the reports, from what build/ already has
#
# Every run writes its functional coverage to build/fcov/<block>.json. SEED replays a
# failing random run; WAVES=1 dumps an FST.
ROOT  := $(abspath ..)
, := ,
BLOCKS := pe array act_buf requant uart gpio rom bus accel fabric accel_big accel_big_pipe accel_big_load accel_ddr wcache video_eth video_eth_50 vga cam video_sys snd snd_ring stepper sar thermal_stats \
          bus_big bus_kws fabric_big board_base board_mmcm board_det board_pins
export PYTHONPATH := $(abspath tests):$(abspath tb):$(ROOT)/ml:$(PYTHONPATH)
export SEED N_IMAGES N_SHAPES N_ITEMS N_ERRORS
export FCOV_DIR := $(abspath build/fcov)

all: $(BLOCKS)

# $(call run,block,toplevel,module,srcs[,params[,environment]])
define run
	@mkdir -p build/cov build/fcov
	$(6) FCOV_RUN=$(1) $(MAKE) --no-print-directory -f $(abspath cocotb.mk) ROOT=$(ROOT) VCOV=$(VCOV) \
		TOPLEVEL=$(2) MODULE=$(3) SRCS="$(4)" PARAMS="$(5)" RESULTS=results/$(1).xml
	@if [ "$(VCOV)" = 1 ]; then mv -f coverage.dat build/cov/$(1).dat; fi
	@! grep -q "<failure" results/$(1).xml
endef

# the sound tracker (detector build only) and the beamformer front end it reuses
SND_SRCS := beamformer/rtl/bf_pkg.sv beamformer/rtl/pdm_rx.sv beamformer/rtl/cic_decim.sv beamformer/rtl/fir_dc.sv \
            beamformer/rtl/beamformer.sv rtl/servo_pwm.sv rtl/stepper_ctl.sv rtl/snd_track.sv \
            spectro/rtl/sp_pkg.sv spectro/rtl/sp_fft.sv kws/rtl/kws_pkg.sv kws/rtl/kws_engine.sv kws/rtl/kws_io.sv
# (the keyword spotter's kws_io sits in the same slot in the KWS build: soc_fabric names it)
SND_INC  := -I$(ROOT)/beamformer/rtl -I$(ROOT)/spectro/rtl -I$(ROOT)/kws/rtl
SND_MEMS := -GSND_COEF='\"$(ROOT)/beamformer/mem/fir_coef.hex\"' -GSND_DELAY='\"$(ROOT)/beamformer/mem/delay_tab.hex\"'
SND_MEMS_RING := -GSND_COEF='\"$(ROOT)/beamformer/mem/fir_coef.hex\"' -GSND_DELAY='\"$(ROOT)/beamformer/mem/delay_tab_ring.hex\"'
# the SAR payload slot's own files (uart.sv and servo_pwm.sv are already in the lists above)
SAR_FABRIC_SRCS := voice/rtl/vd_pkg.sv voice/rtl/vd_core.sv rtl/lepton_vospi.sv rtl/thermal_stats.sv rtl/drop_guard.sv rtl/beacon.sv rtl/sar_io.sv
VIDEO_SRCS := rtl/video_eth.sv rtl/cam_dvp.sv rtl/vga_overlay.sv rtl/video_sys.sv
ACCEL_SRCS := rtl/tdp_ram.sv rtl/accel/pe.sv rtl/accel/pe_array.sv rtl/accel/pe_array_pipe.sv rtl/accel/requant.sv \
              rtl/accel/act_buf.sv rtl/accel/accel_engine.sv rtl/accel/wcache.sv rtl/accel/accel_top.sv
DDR_SRCS   := rtl/ddr/async_fifo.sv rtl/ddr/ddr_bridge.sv rtl/ddr/ddr_arb.sv rtl/ddr/mig_ui_model.sv

pe:
	$(call run,pe,pe,test_pe,rtl/accel/pe.sv)
array:
	$(call run,array,pe_array_tb,test_array,rtl/accel/pe.sv rtl/accel/pe_array.sv dv/tb/pe_array_tb.sv)
act_buf:
	$(call run,act_buf,act_buf,test_act_buf,rtl/tdp_ram.sv rtl/accel/act_buf.sv)
requant:
	$(call run,requant,requant,test_requant,rtl/accel/requant.sv)
uart:
	$(call run,uart,uart,test_uart,rtl/uart.sv,-GDIV=32)
gpio:
	$(call run,gpio,gpio,test_gpio,rtl/gpio.sv,-GDEBOUNCE_CYCLES=16 -GREFRESH_CYCLES=8)
# a synthetic ROM image where every word is different and nonzero, so an off-by-one
# at either end shows (the real images are mostly zero at the edges)
rom:
	@mkdir -p build
	python3 tests/test_rom.py --hex build/rom_test.hex
	$(call run,rom,image_rom,test_rom,rtl/image_rom.sv,-GINIT='\"$(abspath build/rom_test.hex)\"')
bus:
	$(call run,bus,bus_tb,test_bus,rtl/soc_pkg.sv rtl/soc_bus.sv rtl/wb_checker.sv dv/tb/bus_tb.sv)
# the keyword-spotting build's map: kws_io's 4 KB window in slot 8 (docs/learn/29)
bus_kws:
	$(call run,bus_kws,bus_tb,test_bus,rtl/soc_pkg.sv rtl/soc_bus.sv rtl/wb_checker.sv dv/tb/bus_tb.sv,-GKWS=1)
accel:
	$(call run,accel,accel_top,test_accel,$(ACCEL_SRCS))
fabric:
	$(call run,fabric,soc_fabric,test_fabric,rtl/soc_pkg.sv rtl/soc_bus.sv rtl/wb_checker.sv \
		rtl/gpio.sv rtl/image_rom.sv $(VIDEO_SRCS) rtl/uart.sv $(ACCEL_SRCS) $(SND_SRCS) $(SAR_FABRIC_SRCS) rtl/soc_fabric.sv,\
		$(SND_INC) -GIMAGE_INIT='\"$(ROOT)/mem/images.hex\"' -GDEBOUNCE_CYCLES=16 -GREFRESH_CYCLES=8 -GUART_DIV=16)

# the detector's array width; ml/det_netdef.py COLS and board/nexys_a7_det_top.sv must agree
COLS ?= 16
export COLS
# the detector build's map and its one-access-late memories, at the bus level
fabric_big:
	$(call run,fabric_big,soc_fabric,test_fabric_big,rtl/soc_pkg.sv rtl/soc_bus.sv rtl/wb_checker.sv \
		rtl/gpio.sv rtl/image_rom.sv $(VIDEO_SRCS) rtl/uart.sv $(ACCEL_SRCS) $(SND_SRCS) $(SAR_FABRIC_SRCS) rtl/soc_fabric.sv,\
		$(SND_INC) $(SND_MEMS) -GBIG=1 -GCOLS=$(COLS) -GDEBOUNCE_CYCLES=16 -GREFRESH_CYCLES=8 -GUART_DIV=16)
# the board tops with stand-ins for the Xilinx primitives, running fw/boardtest.c:
# board_base (direct 100 MHz), board_mmcm (the CLK_MHZ=50 MMCM fallback), board_det
BOARD_SRCS = rtl/soc_pkg.sv rtl/soc_bus.sv rtl/wb_checker.sv rtl/gpio.sv rtl/image_rom.sv \
	$(VIDEO_SRCS) rtl/uart.sv $(ACCEL_SRCS) $(SND_SRCS) $(SAR_FABRIC_SRCS) rtl/soc_fabric.sv $(DDR_SRCS) rtl/soc_top.sv dv/tb/xilinx_stubs.sv
BOARD_FW = $(SND_INC) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GFW_HEX='\"$(ROOT)/fw/hex/boardtest.hex\"'
board: board_base board_mmcm board_det board_pins
board_base:
	$(call run,board_base,board_tb,test_board,$(BOARD_SRCS) board/nexys_a7_top.sv \
		board/nexys_a7_det_top.sv dv/tb/board_tb.sv,$(BOARD_FW) -GCLK_MHZ=100 +define+MMCM_UNLOCK=board_tb.mmcm_unlock,BOARD_DET=0 BOARD_CLK_MHZ=100)
board_mmcm:
	$(call run,board_mmcm,board_tb,test_board,$(BOARD_SRCS) board/nexys_a7_top.sv \
		board/nexys_a7_det_top.sv dv/tb/board_tb.sv,$(BOARD_FW) -GCLK_MHZ=50 +define+MMCM_UNLOCK=board_tb.mmcm_unlock,BOARD_DET=0 BOARD_CLK_MHZ=50)
board_det:
	$(call run,board_det,board_det_tb,test_board,$(BOARD_SRCS) board/nexys_a7_top.sv \
		board/nexys_a7_det_top.sv dv/tb/board_tb.sv,$(BOARD_FW) $(SND_MEMS) -GCLK_MHZ=100 +define+MMCM_UNLOCK=board_det_tb.mmcm_unlock,BOARD_DET=1 BOARD_CLK_MHZ=100)
# the detector top's other pins (camera, VGA, mics, servo, stepper, SAR payload, alarm) with
# models on them, driven through fw/pintest.c's UART bus monitor (dv/tests/test_board_pins.py)
board_pins:
	@mkdir -p build/board_pins
	python3 tests/test_board_pins.py --gen $(abspath build/board_pins)
	$(call run,board_pins,board_pins_tb,test_board_pins,$(BOARD_SRCS) board/nexys_a7_top.sv \
		board/nexys_a7_det_top.sv dv/tb/ov7670_model.sv dv/tb/lepton_model.sv dv/tb/board_tb.sv,\
		--timing $(SND_INC) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GFW_HEX='\"$(ROOT)/fw/hex/pintest.hex\"' $(SND_MEMS) \
		-GCLK_MHZ=100 +define+MMCM_UNLOCK=board_pins_tb.mmcm_unlock,\
		PINS_DIR=$(abspath build/board_pins) PLUSARGS="+WORLD=$(abspath build/board_pins/world.hex) +LEP=$(abspath build/board_pins/lep.hex) +LEP_SYNC=$(abspath build/board_pins/lep_sync.txt) +VGA_OUT=$(abspath build/board_pins/vga.hex)")

# VGA output on its own, against a model of every pixel clock (frames via files in build/vga)
vga:
	@mkdir -p build/vga
	$(call run,vga,vga_overlay_tb,test_vga_overlay,rtl/vga_overlay.sv dv/tb/vga_overlay_tb.sv,--timing,\
		VGA_DIR=$(abspath build/vga) PLUSARGS="+FRAME=$(abspath build/vga/frame.hex) +DUMP=$(abspath build/vga/dump.hex)")
# camera input on its own, against a DVP sensor model (images and RAM dumps via build/cam)
cam:
	@mkdir -p build/cam
	$(call run,cam,cam_dvp_tb,test_cam_dvp,rtl/cam_dvp.sv dv/tb/cam_dvp_tb.sv,--timing,\
		CAM_DIR=$(abspath build/cam) PLUSARGS="+IMAGE=$(abspath build/cam/image.hex) +MEM=$(abspath build/cam/mem.hex)")
# the three on one frame RAM: video_eth's PHY model, the sensor model and the VGA dump together
video_sys:
	@mkdir -p build/vsys
	$(call run,video_sys,video_sys_tb,test_video_sys,$(VIDEO_SRCS) dv/tb/video_sys_tb.sv,--timing,\
		VSYS_DIR=$(abspath build/vsys) PLUSARGS="+IMAGE=$(abspath build/vsys/image.hex) +DUMP=$(abspath build/vsys/dump.hex)")

# the sound tracker on its own: registers, directions against beamformer/model, servo pulses
snd:
	@mkdir -p build/snd
	python3 tests/test_snd_track.py --pdm $(abspath build/snd/pdm.hex)
	$(call run,snd,snd_track_tb,test_snd_track,$(SND_SRCS) dv/tb/snd_track_tb.sv,--timing $(SND_INC) \
		-GCOEF_INIT='\"$(ROOT)/beamformer/mem/fir_coef.hex\"' -GDELAY_INIT='\"$(ROOT)/beamformer/mem/delay_tab.hex\"',\
		SND_PDM=$(abspath build/snd/pdm.hex) PLUSARGS="+PDM=$(abspath build/snd/pdm.hex) +BLOCKS=$(abspath build/snd/blocks.txt)")

# the 360-degree pan drive (stepper motor STEP/DIR, speed ramp, limits, homing)
stepper:
	$(call run,stepper,stepper_tb,test_stepper,rtl/stepper_ctl.sv dv/tb/stepper_tb.sv,--timing)

# the same with the circular array (72 beams, all the way round) against the model's ring
snd_ring:
	@mkdir -p build/snd_ring
	python3 tests/test_snd_track.py --ring --pdm $(abspath build/snd_ring/pdm.hex)
	$(call run,snd_ring,snd_track_tb,test_snd_track,$(SND_SRCS) dv/tb/snd_track_tb.sv,--timing $(SND_INC) -GRING=1 \
		-GCOEF_INIT='\"$(ROOT)/beamformer/mem/fir_coef.hex\"' -GDELAY_INIT='\"$(ROOT)/beamformer/mem/delay_tab_ring.hex\"',\
		SND_RING=1 SND_PDM=$(abspath build/snd_ring/pdm.hex) PLUSARGS="+PDM=$(abspath build/snd_ring/pdm.hex) +BLOCKS=$(abspath build/snd_ring/blocks.txt)")

# the search-and-rescue payload slot: a model Lepton streams sar/lepton.py frames; the
# test_thermal_errors run gets its own stream (a CRC error and a missing packet)
SAR_SRCS := voice/rtl/vd_pkg.sv voice/rtl/vd_core.sv rtl/uart.sv rtl/servo_pwm.sv rtl/lepton_vospi.sv rtl/thermal_stats.sv rtl/drop_guard.sv rtl/beacon.sv \
            rtl/sar_io.sv dv/tb/lepton_model.sv dv/tb/sar_io_tb.sv
sar:
	python3 tests/test_sar_io.py --gen $(abspath build/sar)
	$(call run,sar,sar_io_tb,test_sar_io,$(SAR_SRCS),--timing,\
		TESTCASE=test_regs$(,)test_thermal_frames$(,)test_mavlink_uart$(,)test_drop$(,)test_beacon \
		PLUSARGS="+LEP=$(abspath build/sar/clean.hex) +LEP_SYNC=$(abspath build/sar/clean_sync.txt)")
	$(call run,sar_err,sar_io_tb,test_sar_io,$(SAR_SRCS),--timing,\
		TESTCASE=test_thermal_errors \
		PLUSARGS="+LEP=$(abspath build/sar/errors.hex) +LEP_SYNC=$(abspath build/sar/errors_sync.txt)")

# thermal_stats alone: pixels every clock, seg_end with the last pixel (sar can't show a
# misaligned pixel stage, lepton_vospi spaces pixels 16 SPI clocks apart)
thermal_stats:
	$(call run,thermal_stats,thermal_stats,test_thermal_stats,rtl/thermal_stats.sv,--timing)

bus_big:
	$(call run,bus_big,bus_tb,test_bus,rtl/soc_pkg.sv rtl/soc_bus.sv rtl/wb_checker.sv dv/tb/bus_tb.sv,-GBIG=1)

accel_big:
	$(call run,accel_big,accel_top,test_accel_big,$(ACCEL_SRCS),-GBIG=1 -GCOLS=$(COLS) -GZSKIP=1,ACCEL_PIPE=1 ACCEL_ZSKIP=1)
# the BIG build with the original LOAD/WAIT/DRAIN schedule (pe_array, PIPE=0), kept working
# the pipelined schedule without zero skipping (ZSKIP=0): its own FEED/PAD loop, kept working
accel_big_pipe:
	$(call run,accel_big_pipe,accel_top,test_accel_big,$(ACCEL_SRCS),-GBIG=1 -GCOLS=$(COLS),ACCEL_PIPE=1)
accel_big_load:
	$(call run,accel_big_load,accel_top,test_accel_big,$(ACCEL_SRCS),-GBIG=1 -GCOLS=$(COLS) -GPIPE=0,ACCEL_PIPE=0)
# the detector's accelerator with its weights in DDR2 (WMEM=1): the same tests through the
# weight ring, the bridge and the MIG model (random app_rdy / app_wdf_rdy stalls)
accel_ddr:
	$(call run,accel_ddr,accel_ddr_tb,test_accel_big,$(ACCEL_SRCS) $(DDR_SRCS) dv/tb/accel_ddr_tb.sv,-GCOLS=$(COLS),ACCEL_PIPE=1 ACCEL_DDR=1 ACCEL_ZSKIP=1)
# the weight ring on its own against a Python engine, with the bridge and the MIG model
wcache:
	$(call run,wcache,wcache_tb,test_wcache,rtl/tdp_ram.sv rtl/accel/wcache.sv $(DDR_SRCS) dv/tb/wcache_tb.sv)
video_eth:
	$(call run,video_eth,video_eth_tb,test_video_eth,rtl/video_eth.sv dv/tb/video_eth_tb.sv,--timing)
# the 50 MHz bus build: clk = eth_clk in frequency, eth_clk's edges 3 ns after clk's. It also
# loads the frame RAM from a file (all zero, so the tests see the same RAM), as the SoC does
video_eth_50:
	@mkdir -p build
	python3 -c "print('00000000\\n' * 14400, end='')" > build/eth_init.hex
	$(call run,video_eth_50,video_eth_tb,test_video_eth,rtl/video_eth.sv dv/tb/video_eth_tb.sv,\
		--timing -GCLK_NS=20 -GETH_PHASE_NS=3 -GINIT='\"$(abspath build/eth_init.hex)\"')
det_soc:
	$(call run,det_soc,soc_top,test_det_soc,$(shell cat ../rtl/soc.f),\
		$(SND_INC) $(SND_MEMS) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GBIG=1 -GCOLS=$(COLS) -GUART_DIV=16 -GDEBOUNCE_CYCLES=4 -GREFRESH_CYCLES=4 \
		-GMEM_WORDS=8192 -GFW_HEX='\"$(ROOT)/fw/hex/detect.hex\"' -GWEIGHT_INIT='\"$(ROOT)/mem/det/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det/images.hex\"')

# the detector SoC on fw/detect.c with the mics and the servo: a sound swings the servo
track_soc:
	@mkdir -p build/track
	python3 tests/test_track_soc.py --pdm $(abspath build/track/pdm.hex)
	$(call run,track_soc,track_soc_tb,test_track_soc,$(shell cat ../rtl/soc.f) dv/tb/track_soc_tb.sv,\
		--timing $(SND_INC) $(SND_MEMS) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GCOLS=$(COLS) \
		-GMEM_WORDS=8192 -GFW_HEX='\"$(ROOT)/fw/hex/detect.hex\"' -GWEIGHT_INIT='\"$(ROOT)/mem/det/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det/images.hex\"',\
		TRACK_PDM=$(abspath build/track/pdm.hex) PLUSARGS="+PDM=$(abspath build/track/pdm.hex)")
# the same with the circular array and the stepper (homing, then a sound from behind)
track_soc_ring:
	@mkdir -p build/track_ring
	python3 tests/test_track_soc.py --ring --pdm $(abspath build/track_ring/pdm.hex)
	$(call run,track_soc_ring,track_soc_tb,test_track_soc,$(shell cat ../rtl/soc.f) dv/tb/track_soc_tb.sv,\
		--timing $(SND_INC) $(SND_MEMS_RING) -GSND_RING=1 -GSTEP_CLK_HZ=2500000 -F $(ROOT)/ip/riscv-core/rv32i_core.f -GCOLS=$(COLS) \
		-GMEM_WORDS=8192 -GFW_HEX='\"$(ROOT)/fw/hex/detect.hex\"' -GWEIGHT_INIT='\"$(ROOT)/mem/det/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det/images.hex\"',\
		SND_RING=1 TRACK_PDM=$(abspath build/track_ring/pdm.hex) PLUSARGS="+PDM=$(abspath build/track_ring/pdm.hex)")

# the search-and-rescue firmware on the SoC: a model thermal camera and flight controller
sar_soc:
	@mkdir -p build/sar_soc
	python3 tests/test_sar_soc.py --gen $(abspath build/sar_soc)
	$(call run,sar_soc,sar_soc_tb,test_sar_soc,$(shell cat ../rtl/soc.f) dv/tb/lepton_model.sv dv/tb/ov7670_model.sv dv/tb/sar_soc_tb.sv,\
		--timing $(SND_INC) $(SND_MEMS) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GCOLS=$(COLS) \
		-GFW_HEX='\"$(ROOT)/fw/hex/sar.hex\"' -GMEM_WORDS=8192 -GWEIGHT_INIT='\"$(ROOT)/mem/det_aerial/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det_aerial/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det_aerial/images.hex\"',\
		TESTCASE=test_sar_payload$(,)test_bench_detect$(,)test_voice$(,)test_zoom_camera \
		VOICE_JSON=$(abspath build/sar_soc/voice.json) PLUSARGS="+LEP=$(abspath build/sar_soc/lep.hex) +LEP_SYNC=$(abspath build/sar_soc/lep_sync.txt) +WORLD=$(abspath build/sar_soc/world.hex) +MIC=$(abspath build/sar_soc/mic.hex)")

# MAVLink at full rate while the detector runs (test_link_flood): the interrupt-driven fw/sar.c
# must lose nothing; fw/hex/sar_poll.hex (the old polled driver) is measured the same way.
# The numbers: build/sar_link/link_{irq,poll}.json (docs/learn/25-interrupt-driven-uart.md)
SAR_SOC_SRCS = $(shell cat ../rtl/soc.f) dv/tb/lepton_model.sv dv/tb/ov7670_model.sv dv/tb/sar_soc_tb.sv
SAR_SOC_PARAMS = --timing $(SND_INC) $(SND_MEMS) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GCOLS=$(COLS) \
		-GMEM_WORDS=8192 -GWEIGHT_INIT='\"$(ROOT)/mem/det_aerial/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det_aerial/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det_aerial/images.hex\"'
sar_link:
	@mkdir -p build/sar_soc build/sar_link
	python3 tests/test_sar_soc.py --gen $(abspath build/sar_soc)
	$(call run,sar_link,sar_soc_tb,test_sar_soc,$(SAR_SOC_SRCS),$(SAR_SOC_PARAMS) -GFW_HEX='\"$(ROOT)/fw/hex/sar.hex\"',\
		TESTCASE=test_link_flood LINK_JSON=$(abspath build/sar_link/link_irq.json) \
		PLUSARGS="+LEP=$(abspath build/sar_soc/lep.hex) +LEP_SYNC=$(abspath build/sar_soc/lep_sync.txt)")
	$(call run,sar_link_poll,sar_soc_tb,test_sar_soc,$(SAR_SOC_SRCS),$(SAR_SOC_PARAMS) -GFW_HEX='\"$(ROOT)/fw/hex/sar_poll.hex\"',\
		TESTCASE=test_link_flood SAR_POLL=1 LINK_JSON=$(abspath build/sar_link/link_poll.json) \
		PLUSARGS="+LEP=$(abspath build/sar_soc/lep.hex) +LEP_SYNC=$(abspath build/sar_soc/lep_sync.txt)")

# the smart camera and the people counter on fw/detect.c: a model OV7670, the PC on RMII
# (UDP commands, crossings, zone alarm, VGA rectangles), and a CPU reset mid-frame
cam_soc:
	@mkdir -p build/cam_soc
	python3 tests/test_cam_soc.py --gen $(abspath build/cam_soc)
	$(call run,cam_soc,cam_soc_tb,test_cam_soc,$(shell cat ../rtl/soc.f) dv/tb/ov7670_model.sv dv/tb/cam_soc_tb.sv,\
		--timing $(SND_INC) $(SND_MEMS) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GCOLS=$(COLS) \
		-GFW_HEX='\"$(ROOT)/fw/hex/detect.hex\"' -GWEIGHT_INIT='\"$(ROOT)/mem/det/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det/images.hex\"',\
		PLUSARGS="+WORLD=$(abspath build/cam_soc/world.hex)")

# sound tracking and the camera together: fw/detect.c with SW1 + SW3, the room's sound (track_soc's
# PDM file) and a model OV7670 the servo pans across a panorama (dv/tests/test_camtrack_soc.py)
camtrack_soc:
	@mkdir -p build/camtrack
	python3 tests/test_track_soc.py --pdm $(abspath build/camtrack/pdm.hex)
	python3 tests/test_camtrack_soc.py --gen $(abspath build/camtrack)
	$(call run,camtrack_soc,camtrack_soc_tb,test_camtrack_soc,$(shell cat ../rtl/soc.f) dv/tb/ov7670_model.sv dv/tb/camtrack_soc_tb.sv,\
		--timing $(SND_INC) $(SND_MEMS) -F $(ROOT)/ip/riscv-core/rv32i_core.f -GCOLS=$(COLS) \
		-GFW_HEX='\"$(ROOT)/fw/hex/detect.hex\"' -GWEIGHT_INIT='\"$(ROOT)/mem/det/weights.hex\"' \
		-GBIAS_INIT='\"$(ROOT)/mem/det/bias.hex\"' -GIMAGE_INIT='\"$(ROOT)/mem/det/images.hex\"',\
		TRACK_PDM=$(abspath build/camtrack/pdm.hex) PLUSARGS="+PDM=$(abspath build/camtrack/pdm.hex) +WORLD=$(abspath build/camtrack/world.hex)")

cov-regress:
	rm -rf build/cov build/fcov results
	$(MAKE) --no-print-directory $(BLOCKS) det_soc cam_soc camtrack_soc track_soc track_soc_ring sar_soc sar_link VCOV=1
	$(MAKE) --no-print-directory -C $(ROOT) soc-cov
	$(MAKE) --no-print-directory -C $(ROOT) uart-proto VCOV=1
	$(MAKE) --no-print-directory cov-report

cov-report:
	python3 scripts/cov_report.py --waivers coverage_waivers.txt \
		--waivers $(ROOT)/beamformer/dv/coverage_waivers.txt --json build/cov/code_coverage.json \
		--holes build/cov/*.dat
	python3 scripts/func_report.py --json build/cov/func_coverage.json --holes build/fcov/*.json

clean:
	rm -rf sim_build results results.xml build __pycache__ tests/__pycache__ tb/__pycache__

.PHONY: all clean cov-regress cov-report board track_soc track_soc_ring sar_soc cam_soc camtrack_soc $(BLOCKS)
