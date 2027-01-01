# Self-teaching game player: the board runs a small paddle-and-ball game in logic, and a neural
# network (6 -> 64 -> 3, deep Q-learning with replay memory and a target network) learns to play
# it from its own score, trained entirely on the chip with no CPU, ~52,000 decisions a second at 50 MHz.
# VGA shows the play, the network's three Q values and the learning curve; a USB keyboard can take
# over the paddle, change the speed or start learning again (Nexys A7). Guide:
# docs/learn/92-self-teaching-player.md.
#
#   make model        the model's own checks: game rules, fixed point vs float, determinism (~1 min)
#   make tables       rewrite rtl/rl_tables.svh from model/gen.py (tables-check: compare)
#   make test         the core vs the model bit for bit (every decision, curve point and weight)
#                     on 3 seeds, the demo game, restart, speed (~6 min)
#   make long         one 200,000-decision run vs the model (RL_LONG=1, ~15 min)
#   make board        the whole board top: UART points, keyboard, the screen off the VGA pins (~4 min)
#   make demo         a picture of the screen after ~140,000 decisions (board sim, ~20 min)
#   make formal       formal/rl_game (k-induction) and formal/rl_lane (BMC vs an unpipelined lane, ~8 min)
#   make compare      the fair comparison: chip vs float vs random vs hand players, 12 seeds (~1 h)
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
CORE = $(addprefix rtl/,$(shell cat rtl/rl.f))

.PHONY: model tables tables-check test long board demo formal compare lint est
model:
	cd dv && $(PY) -m pytest -q test_model.py

tables:
	cd model && $(PY) gen.py

tables-check:
	cd model && $(PY) gen.py --check

test:
	cd dv && $(PY) -m pytest -q test_core.py

long:
	cd dv && RL_LONG=1 $(PY) -m pytest -q test_core.py -k long

board:
	cd dv && $(PY) -m pytest -q test_board.py

demo:
	cd dv && $(PY) demo_screen.py --out ../build/screen.png

formal:
	$(MAKE) --no-print-directory -C ../formal rl_game rl_lane

compare:
	cd model && $(PY) compare.py --seeds 1-12 --out results.json > ../EVAL_table.md  # table copied into EVAL.md

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED -Wno-UNUSEDSIGNAL -Irtl -I../chesshw/rtl \
	    $(addprefix rtl/,$(shell cat rtl/board.f)) board/nexys_a7_rl_top.sv \
	    --top-module nexys_a7_rl_top 2>&1 | grep '%' || true

est:
	cd .. && bash rl/scripts/est.sh
