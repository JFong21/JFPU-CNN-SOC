# chesshw: a chess computer in hardware

Play chess against the Nexys A7 on a VGA monitor with a USB keyboard, or use it as a UCI engine
from a PC. Legal move generation, evaluation and the alpha-beta search are all RTL: no CPU, no
program. Learning guide: [docs/learn/70-chess-computer.md](../docs/learn/70-chess-computer.md).

| | |
|---|---|
| `model/ch_model.py`, `ch_fast.c` | the specification and reference model (Python), the same model in C |
| `rtl/` | `ch_att` (attack matrix), `ch_gen` + `ch_iter` (ordered moves), `ch_make`, `ch_eval`, `ch_engine` (search), `ch_game`, `ch_keys`, `ch_link` (UART protocol), `ch_vga`, `ch_seg` |
| `gfx/ch_art.py` | the piece sprites and font, drawn for this project (preview `gfx/ch_art.png`) |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top and the Vivado build |
| `dv/` | model tests, engine tests and whole-board tests against the model, `measure_nps.py`, the pty board simulation, `check_pgn.py` |
| `formal/` | attack matrix vs a geometric spec, move iterator k-induction, mutants |
| `host/` | `ch_uci.py` (UCI engine front end for the board, the pty simulation or the model), `ch_match.py` (games against another UCI engine, PGN) |

Run: `make -C chesshw model | test | board | nps | pty | formal | formal-mut | cov | lint | est`
(see the Makefile header). Tests need Verilator 5, `pip install chess pytest`; games need a
UCI engine such as Stockfish.

Speed in RTL simulation: 20.2 clocks per node, about 4.96 million nodes per second at 100 MHz.
Not yet built in Vivado or run on the board.
