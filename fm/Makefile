# FM broadcast receiver: the PC streams the FM band as 8-bit I/Q at 2.048 Msps (the rtl_sdr format)
# over Ethernet; the board, with no CPU, tunes a station, demodulates it, recovers stereo from the
# 19 kHz pilot, applies de-emphasis, decodes RDS (station name, radio text, PI/PTY/clock), plays the
# mono mix on the audio jack through an ASRC (the PC's and the board's clocks differ) and draws the
# spectrum, tuning, signal quality and RDS text on VGA; the USB keyboard tunes and seeks. Stereo
# audio and RDS groups go back to the PC over UDP. Receive only. Guide: docs/learn/93-fm-radio.md.
#
#   make model        the model's own checks: RDS code and burst table, encoder -> decoder, a clean
#                     stereo station end to end, the protocol, the screen's number formats (~5 s)
#   make gen          rewrite rtl/fm_tables.svh from model/gen.py (gen-check: compare)
#   make test         the RTL vs the model sample for sample: the core (tuner .. audio, RDS groups)
#                     on clean stereo, weak mono with gaps, a crowded band, a mono station; the ASRC
#                     at +300 / -700 ppm, an overrun and pauses; the spectrum, the text and the
#                     screen layout (~4 min; FM_LONG=1 adds a 2.5 s RDS run with CT)
#   make board        the whole board top with a PC on its Ethernet pins and a keyboard on its PS/2
#                     pins: audio, groups, stats, the jack, a screenshot; junk datagrams (~3 min)
#   make formal       the network side (formal/fm_udp): k-induction + covers
#   make eval         SINAD, separation, RDS errors, neighbours, multipath, ASRC against GNU Radio
#                     -> model/results.md, results.png (FM_QUICK=1: shorter) (~1 h)
#   make rds-screen   what the RDS screen would show wrong at 10..14 dB CNR (model, ~15 min)
#   make demo         the demo band through the model -> demo.wav (make demo BOARD=ip: the board)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
TUNE ?= -200
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv
RTL = $(addprefix rtl/,$(shell cat rtl/fm.f))

.PHONY: model gen gen-check test board formal eval rds-screen demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py test_asrc.py test_screen.py test_rdsdec.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal fm_udp

rds-screen:
	cd model && $(PY) rds_screen.py

eval:
	cd model && $(PY) evaluate.py

demo:
	$(PY) host/fm_host.py demo --seconds 10 --tune $(TUNE) --wav demo.wav $(if $(BOARD),--board $(BOARD),--model)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED -Wno-UNUSEDSIGNAL -Wno-SYNCASYNCNET $(NET) -Irtl -I../synth/rtl \
	    ../synth/rtl/sy_pkg.sv $(RTL) ../synth/rtl/sy_ps2.sv ../synth/rtl/sy_out.sv board/nexys_a7_fm_top.sv \
	    ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_fm_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash fm/scripts/est.sh
