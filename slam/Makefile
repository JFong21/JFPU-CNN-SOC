# Robot mapper: 2D laser SLAM in RTL with no CPU. The PC simulates a robot driving through an
# office floor (a 360-beam lidar, wheel odometry that drifts) and sends each scan over Ethernet
# (netstack); the board matches the scan against the map it has built so far (correlative scan
# matching), adds it to the map (occupancy grid, 512 x 512 cells of 5 cm), sends the pose back and
# shows the map, the robot and both paths live on VGA (Nexys A7). Guide: docs/learn/89-robot-mapper.md.
#
#   make model        the model's pieces vs floating point and their definitions, the datagrams,
#                     a short drive's accuracy (~20 s)
#   make gen          rewrite rtl/sl_tables.svh from model/gen.py (make gen-check: compare only)
#   make test         the core vs the model bit for bit: poses, the whole map, the overlay, a VGA
#                     frame; modes, resets, odd scans (~2 min)
#   make board        the whole board top with a PC on its Ethernet pins: a drive, the map read back
#                     over UDP, the screen, configuration, bad datagrams, dropped scans (~2 min)
#   make formal       the line walker's steps against the definition of a digital line (formal/sl_line)
#   make line         the line walker on every line shape in the map: 1,048,576 lines (~2 min)
#   make eval         whole tours (three drives, a harder one, odometry alone) vs the truth
#                     -> model/results.md, results.png (~3 min on 4 cores)
#   make eval-wh      the warehouse (12 m shelf aisles, 0, 3 or 5 people walking), five drives each
#                     -> model/results_warehouse.md, results_warehouse.png (~25 min on 4 cores)
#   make demo         the tour through the model (make demo BOARD=ip: the board)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
BOARD ?=
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model gen gen-check test line board formal eval eval-wh demo lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

gen:
	cd model && $(PY) gen.py

gen-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py

line:
	cd dv && $(PY) -m pytest -q test_line.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

formal:
	$(MAKE) --no-print-directory -C ../formal sl_line

eval:
	cd model && $(PY) evaluate.py

eval-wh:
	cd model && $(PY) evaluate_warehouse.py

demo:
	$(PY) host/sl_host.py demo $(if $(BOARD),--board $(BOARD),--model)

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl -I../chesshw/rtl $$(sed 's#^#rtl/#' rtl/slam.f) \
	    board/nexys_a7_sl_top.sv ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_sl_top 2>&1 \
	    | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash slam/scripts/est.sh
