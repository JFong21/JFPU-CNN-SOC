# Song recognizer: the board listens (its PDM microphone) or takes clips over Ethernet, and finds
# the song, Shazam style, with no CPU: 512-point FFT spectrogram, spectral peaks paired into
# landmark hashes, looked up in a library loaded from the PC, an offset vote, the title on VGA
# with the spectrogram, its peaks and the votes (Nexys A7). Guide: docs/learn/90-song-recognizer.md.
#
#   make model        the model: FFT and log vs spectro's, the peak rule vs a slow version, keys,
#                     library layout, vote and decision rules, the /3 filter, recognition, the
#                     datagrams, gen tables (~5 s)
#   make gen          rewrite rtl/si_cfg.svh and rtl/si_tables.svh from model/gen.py (gen-check: compare)
#   make test         the engine, the core with its VGA pins and the microphone pin vs the model bit
#                     for bit, stress clips, a saturating library, 300 random datagrams (~4 min)
#   make board        the whole board top with a PC on its Ethernet pins (~15 s)
#   make formal       the network side (formal/si_udp): writes stay in their memories, flow, replies
#   make eval         recognition vs noise and clip length, songs not in the library, library size
#                     vs memory, the microphone chain -> model/results.md, results.png
#   make demo         random clips through the model (make demo BOARD=ip: through the board,
#                     after si_host.py library + load)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
DEMO_LIB ?= build/demo_lib.npz
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv
BF = ../beamformer/rtl/bf_pkg.sv ../beamformer/rtl/pdm_rx.sv ../beamformer/rtl/cic_decim.sv \
     ../beamformer/rtl/fir_dc.sv
SP = ../spectro/rtl/sp_pkg.sv ../spectro/rtl/sp_fft.sv

.PHONY: model gen gen-check test board formal eval demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py test_adversarial.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal si_udp

eval:
	cd model && $(PY) evaluate.py

$(DEMO_LIB):
	mkdir -p build
	$(PY) host/si_host.py library --songs 8 --out $@

demo: $(DEMO_LIB)
	$(PY) host/si_host.py demo --lib $(DEMO_LIB) --clips 10 $(if $(BOARD),--board $(BOARD),--model)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED -Wno-UNUSEDSIGNAL +define+BF_NMIC_OVERRIDE=2 $(NET) $(BF) $(SP) -Irtl \
	    -I../spectro/rtl -I../beamformer/rtl -I../chesshw/rtl $$(sed 's#^#rtl/#' rtl/songid.f) \
	    rtl/si_udp.sv board/nexys_a7_si_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_si_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash songid/scripts/est.sh
