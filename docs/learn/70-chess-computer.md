# 70. A chess computer in hardware

`chesshw/` turns the Nexys A7 into a chess computer. You play on a VGA monitor with a USB
keyboard; the FPGA finds its own moves with an alpha-beta search. There is no CPU and no
program anywhere: legal move generation, the evaluation and the search tree walk are all
RTL. A small PC tool (`chesshw/host/ch_uci.py`) also lets any chess program that speaks UCI
use the board as an engine over the USB-UART, which is how it was played against Stockfish.

What you'll meet:

- how a chess engine works: move generation, evaluation, minimax, alpha-beta, iterative
  deepening, quiescence, move ordering
- an attack matrix: every square's attacks for the whole board in combinational logic
- generating moves in a fixed order without a move list, from a "next move after this one"
  priority encoder
- copy-make with a board stack: why recursion turns into an explicit stack in hardware
- perft, the chess programmer's test of a move generator
- a reference model that the RTL must match node for node, and what that buys you
- pipelining logic that was correct but 171 ns deep down to about 10 ns
- measuring playing strength honestly

## 70.1 How a chess engine thinks

A chess engine does four things over and over:

1. **Generate moves.** All legal moves in a position. This is the fiddly part: pins,
   checks, castling through attacked squares, en passant, promotion.
2. **Evaluate.** Give a position a number without looking further: material (pawn 100,
   knight 320, bishop 330, rook 500, queen 900 "centipawns"), plus smaller terms for piece
   placement, king safety, mobility and pawn structure.
3. **Search.** Look ahead. *Minimax*: my best move is the one whose worst reply (for me) is
   least bad. Written from the side to move's point of view every time, this is
   **negamax**: `score(p) = max over moves m of -score(p after m)`.
4. **Prune.** **Alpha-beta** keeps a window [alpha, beta]: alpha is what I'm already sure of,
   beta is what the opponent already has elsewhere. As soon as a move scores at least beta
   the opponent will never allow this position, so the rest of its moves are skipped (a
   *beta cutoff*). With good move ordering this searches roughly the square root of the
   minimax tree: depth 6 from the start position is 141,409 nodes here instead of ~120 million.

Four standard additions make it play sensibly:

- **Iterative deepening**: search depth 1, then 2, then 3 ... until time runs out. Each
  iteration's best move is tried first in the next, which makes the deeper search cheaper,
  and there is always a finished answer when the clock stops.
- **Quiescence search**: at depth 0 don't stop in the middle of a capture sequence (the
  "horizon effect"); keep searching captures only, with the option to "stand pat" on the
  evaluation.
- **Move ordering**: captures first, ordered MVV/LVA (most valuable victim, least valuable
  attacker: pawn takes queen before queen takes pawn), then two **killer moves** per ply
  (quiet moves that caused a cutoff at the same ply before), then the rest.
- **Check extension**: a side in check gets one more ply, so mates aren't missed at the horizon.

Mate scores are `±(30000 − ply)`, so the engine prefers the quickest mate and the slowest loss.

## 70.2 The pieces

```
  PS/2 (USB keyboard)  BTN/SW        USB-UART  <->  PC: ch_uci.py <-> any UCI program
        |                |                 |
     ch_keys ---------> ch_game <------- ch_link (P/G/T/S/V packets)
                          |   \
                          |    +--> ch_vga (board, pieces, text panel)   ch_seg (7-seg)
                       ch_engine  (one state machine, board stack + frame stack)
                        |      \
             ch_make (one move,  ch_gen: ch_att (attack matrix) -> move matrix -> ch_iter
             one clock)          ch_eval (5-stage evaluation pipeline)
```

| file | what it is |
|---|---|
| `model/ch_model.py` | the specification: board, moves, perft, evaluation, search. The RTL must equal it |
| `model/ch_fast.c` | the same model in C (~700k nodes/s), for tests and games |
| `rtl/ch_pkg.sv` | board (`pos_t`: 64 x 4-bit pieces, side, castling, en passant), moves, order keys |
| `rtl/ch_att.sv` | the 64 x 64 attack matrix |
| `rtl/ch_gen.sv`, `ch_iter.sv` | move matrix, victim ranks, the "next move" iterator |
| `rtl/ch_make.sv` | makes a move (castling rook, en passant capture, promotion, rights) |
| `rtl/ch_eval.sv` | the evaluation |
| `rtl/ch_engine.sv` | search: negamax + alpha-beta + quiescence + killers + iterative deepening |
| `rtl/ch_game.sv` | the game: position, turns, keyboard, legal-move list, take-back history |
| `rtl/ch_link.sv` | UART protocol with checksums |
| `rtl/ch_vga.sv`, `gfx/ch_art.py` | 640 x 480 picture; piece sprites and font drawn for this project |
| `host/ch_uci.py`, `ch_match.py` | UCI front end; match runner with PGN output |

## 70.3 The attack matrix

A software engine loops over pieces and directions. Hardware does all of them at once:
`ch_att` computes `att[f][t]`, "the piece on square f attacks square t", for all 64 x 64
pairs in combinational logic. Knights, kings and pawns are fixed patterns. Sliding pieces
walk each ray until the first occupied square:

```systemverilog
open = 1'b1;
for (step = 1..7 along the ray) begin
    if (open) att[f][y*8+x] = 1'b1;   // the first blocker is attacked too
    open = open && empty[y*8+x];      // then the ray stops
end
```

From the matrix everything else is cheap: a king is in check if any enemy piece's row has
its square; a castling path is safe if no enemy row covers it; **mobility** is a popcount.
The formal check `formal/att` proves this loop equal to a second, purely geometric
description ("t is on a line from f and every square strictly between is empty") for every
possible board, in 19 seconds; a mutant that stops a slider *before* its blocker fails it.

## 70.4 Moves without a move list

A software engine fills an array with moves and sorts it. Here the moves are a matrix too:
`mvT[t]` is the 64-bit column of squares whose piece can move to t (attacks for captures,
pushes for pawns, castling). A move's **order key** is a bit position in a 384-bit vector:

```
key = (victim rank, target, attacker rank, from, promotion)
victim rank: 0 = queen captured ... 4 = pawn captured, 5 = quiet
```

so the lowest set bit is the best capture by MVV/LVA. The iterator (`ch_iter`) answers one
question: *given the last move tried, what is the next one?* It masks off everything at or
below the last key and finds the first set bit. The search stores only the last key per
ply, never a list, so a frame on the stack is a few dozen bits. Killer moves are tested
directly (is this move legal-looking in this position?) and skipped when the iterator later
reaches them.

The iterator is the most intricate block, so it has its own formal proof (`formal/iter`,
k-induction): starting from any key, the answer is the smallest valid key above it, nothing
is skipped and nothing is returned twice. Mutants (a promotion skipped, the victim-rank
limit ignored, the "after" bound off by one) all fail the proof.

## 70.5 The search as a state machine

Recursion is natural in software and impossible in hardware, so the call stack becomes two
RAMs: the **board stack** (positions, 275 bits with the halfmove clock) and the **frame stack** (alpha, beta, best,
depth, last key, phase, flags). Each node:

```
S_SEL    ask the iterator for the next move (or the killer / PV move, by phase)
S_MAKE   push the position, make the move in the registers (one clock)
S_LEGAL  2 clocks later the new attack matrix is ready: if the mover's king is attacked,
         pop and try the next move; else count the node
S_PUSH   push the frame, open the child window (-beta, -alpha), depth - 1
S_ENTER  not the root: a draw? (halfmove clock 100, dead position, or S_REP finds a
         repetition) -> score 0; depth 0 -> quiescence: stand pat on the evaluation
         (5 clocks of pipeline)
...
S_RET    pop the frame and position, S_UPD: best / alpha / beta cutoff / killers
```

The board is always in registers, and every derived thing (attacks, moves, evaluation) is
recomputed by logic after each change. This is **copy-make**: no "unmake move" logic at all,
popping a stack entry undoes everything. It costs RAM (64 plies x 275 bits, in LUT RAM) and
saves the hardest, most bug-prone part of a software engine.

**Draws.** A search that knows only mate and stalemate walks into draws: in the first
48 games against Stockfish, five of the seven draws were repetitions the board allowed while
3 to 9 points of material up, because to the search a repeated position was just another
position worth +5. So every node but the root first asks whether it is a draw, and scores 0
if so: the **fifty-move rule** (the position carries a halfmove clock, plies since the last
capture or pawn move, kept by `ch_make`), a **dead position** (no pawns, rooks or queens and
at most one minor piece, or only bishops all on one colour: `ch_dead`), or a
**repetition**. One exception to the fifty-move rule: FIDE's rule 9.3 lets a mate made on the
hundredth halfmove stand. So a side to move that is in check at halfmove 100 is searched as
usual and scores 0 only at the end, if it had a legal move; such a node is never a
quiescence node (the check extension keeps it in the main search, and the captures
quiescence plays reset the clock). A position can only equal one 4, 6, 8 ... plies earlier, and only as far back
as the halfmove clock reaches (a capture or pawn move can't be undone), so `S_REP` compares
those candidates one at a time, 2 clocks each: first on the board stack (the line from the
root), then in the game's history memory (the moves played before the root, the same block
RAM that take-back uses; over the UART the PC sends them as 'H' packets). One repetition
counts as a draw, as in most engines: whoever repeated can repeat again. In middle games the
halfmove clock is usually small and this costs nothing; in long shuffling endgames it costs a
few clocks per node and is worth it.

`ch_dead` is a good example of logic that's obviously correct and still too slow. The first
version walked the 64 squares with a saturating "minor pieces so far" counter: correct, but
synthesis built it as written, a 61-level chain from the board register, and the Vivado
build missed 75 MHz by 16.8 ns. Now it's two stages: per-square masks, then 64-input ORs
and a tree that answers "two or more?" ({any, many} pairs: `many = many_a | many_b | (any_a
& any_b)`). The search waits for the evaluation pipeline in `S_ENTER` anyway, so the 2
clocks cost nothing.

## 70.6 Perft and a model that must match exactly

**Perft** counts the leaf nodes of the full move tree to a fixed depth. The counts for
standard test positions are published, and they are brutally sensitive: one missed en
passant or a castling right not cleared after a rook capture changes them. The engine has a
perft mode, and the tests check the published numbers (e.g. "Kiwipete" depth 3 = 97,862,
the start position depth 4 = 197,281).

The reference model goes further. It specifies *the order* moves are generated in and
*exactly* how the search proceeds, so the RTL must reproduce not only the best move but the
score, the depth reached, the node count and every iteration's report. That single rule
caught most of the bugs during development: a node count that is off by one points at the
very node where hardware and model disagree. It also has a payoff for the games below: a
search stopped by the clock is identical to a search stopped by a node limit at the same
node count, so the model can play the board's games move for move without a board.

The model itself is checked against an independent implementation: its legal moves equal
python-chess's on 3,000 random positions, its perft equals the published counts, and the C
port equals the Python one in moves, evaluation and search.

## 70.7 The evaluation, pipelined

The evaluation needs material and piece-square tables (one table lookup per square: 64
lookups summed in a tree), the king's square in a middlegame table and an endgame table
blended by the game phase (`(mg x ph + eg x (32 − ph)) / 32`, one DSP multiply), mobility
(popcounts of the attack matrix), bishop pair, doubled / isolated / passed pawns.

Written the obvious way it was correct and, in the open-source timing estimate, 171 ns deep:
the pawn terms were a serial chain of 266 logic levels. Restructured as pipeline stages
with adder trees (per-file and per-rank partial sums registered before the final tree), the
whole block fits a 10 ns clock. The search waits for the pipeline in its quiescence state,
so the extra latency costs a few clocks per leaf, not correctness.

Other paths fixed the same way: the iterator split into four stages (find the next target,
read its column, find its first attacker), the VGA text panel looks the next character up
one column early, and the mate-distance division on the screen is registered.

## 70.8 Playing it

On the board: arrows (or the buttons) move a cursor; Enter picks a piece up and puts it
down; only legal targets are accepted (the game controller runs a perft-1 after every move,
which also gives check, mate and stalemate; then threefold repetition, the fifty-move rule
and dead positions end the game as a draw, with the reason on the screen). Q/R/B/N choose a promotion, Backspace takes
back, F1 new game, F2 swap sides, F3 "move now", F4 flip the board. SW[2:0] sets the think
time (0.25 s x 2^SW), SW[15] lets the engine play itself. The 7-segment display shows the
depth reached and kilo-nodes per second.

From a PC: `python3 chesshw/host/ch_uci.py --port COM6` is a UCI engine; put that command
into a chess GUI (Arena, Cute Chess, BanksiaGUI...) and the board plays there. The tool sets
the position with a checksummed 'P' packet (after one 'H' packet per earlier position since
the last capture or pawn move, for the repetition rule), sends 'G' with depth / node / clock limits, and
turns the board's 'I' (iteration) and 'B' (best move) packets into `info` and `bestmove`.
Without a board, `make -C chesshw pty` runs the whole board top in simulation with its UART
on a Linux pseudo-terminal, and the same tool works against it.

## 70.9 How it's tested

| what | how |
|---|---|
| model | legal moves == python-chess (3,000 positions), published perft, C == Python (`make model`) |
| engine | perft of 7 standard positions; legal moves in generator order on 400 random positions; perft 3 on 40 random ones; ~220 searches (depths 3, 4, and node-limited depth 9) compared field for field with the model, every iteration's report included; 120 searches of positions with a game history and shuffling moves (repetitions in the line and before the root, fifty-move rule, dead positions); tactics; the clock limit (`make test`) |
| board | the whole top on its pins: a keyboard game against the engine (its reply checked against the model), the UART link (perft, searches, node limit, stop, a stop that comes before its search starts, bad checksums, a packet cut short), promotion, mate, stalemate and draw screens, the engine saved by a repetition from 'H' history, VGA frames grabbed off the pins (`make board`) |
| formal | attack matrix == geometric spec (all boards); iterator k-induction; 7 mutants caught (`make formal`, `make formal-mut`) |
| end to end | UCI GUI-style session and 2 games against Stockfish through `ch_uci.py` into the board simulation over a pty |

## 70.10 Numbers

**Speed.** `make nps` searches 48 middle-game positions (the 16 match openings plus a few
moves of the engine's own play) to 20,000 nodes each in the RTL simulation, checks every
answer against the model, and counts clocks: **21.2 clocks per node, about 3.54 million
nodes per second at the board's 75 MHz** (4.7 million if it ran at 100 MHz). A node is a legal move made (the same count the model and
the UCI `nodes` field use). The single-threaded C model of the same algorithm does about
0.7 million on one core of the cloud container, so the board is roughly 7x a straightforward
C implementation of itself, and far behind a modern engine (Stockfish searches tens of
millions of nodes per second per core, with much better pruning).

**Size and timing.** The first Vivado 2023.2 build (commit 245cb31, everything on the 100
MHz board clock) used 20,126 LUTs, 11,943 flip-flops, 5.5 block RAMs and 2 DSPs, and missed
100 MHz by 4.2 ns. The open-source estimate had said 9.9 ns; it missed two things. The worst
path was the evaluation's phase blend: the game-phase sum and its clamp fed straight into a
DSP's unregistered adder input, which costs far more inside a real DSP than the estimate's
generic cell. That blend now has its own pipeline stage with registered inputs (one more
clock per leaf). The rest were about 1.6 ns over and nearly all routing: the 268-bit board
register fans out to every column of the attack matrix and the move generator. Those wires
are what makes the design what it is, so instead of fighting them the board now runs on 75
MHz from an MMCM (100 x 9 / 12): the VGA pixel is every 3rd clock and the UART bit 75
clocks. `scripts/build.tcl -clk_mhz 100` tries 100 MHz again.

The draw rules then broke timing once more (16.8 ns over, from `ch_dead`'s serial counter,
see 70.5); with that pipelined and the killer-table and repetition-scan controls taken from
registers, the build of commit 9b9570f **meets 75 MHz at default effort: WNS +0.958 ns, WHS
+0.030 ns**, no failing endpoints, no critical warnings. It uses 21,908 LUTs (1,347 of them
as LUT RAM for the stacks), 13,015 flip-flops, 6 block RAMs (piece art, font, game history)
and 2 DSPs. The worst path is the board register into the in-check flag (`pos` to
`u_gen.chk_r`): 8 LUT levels, 12.2 ns, 85% of it routing, the same fanout story as above.

**Strength.** Only games actually played count. Games were run with `host/ch_match.py`
against Stockfish 16 limited by its `UCI_Elo` option, at 0.25 s per move for both (the
board's lowest think-time setting), on commit 9b9570f (draw rules in the search). The
board's side was played by the model at 778,000 nodes per move: what the board searches in
0.22 s (3.54 M/s), less than the 0.2375 s `ch_uci.py` gives it for `movetime 250`, so if
anything the table undersells the board. By 70.6 those are the board's moves.

| opponent (0.25 s per move) | games | won | drawn | lost | score | Elo difference (rough 95%) |
|---|---|---|---|---|---|---|
| Stockfish 16, `UCI_Elo 1320` | 16 | 15 | 1 | 0 | 15.5 (97%) | about +600 (+350 or more) |
| Stockfish 16, `UCI_Elo 1700` | 16 | 10 | 1 | 5 | 10.5 (66%) | +112 (−54 .. +361) |
| Stockfish 16, `UCI_Elo 2100` | 16 | 10 | 4 | 2 | 12.0 (75%) | +191 (+26 .. +562) |

Each of the 16 openings in `ch_match.py` (four moves deep) was played once with each colour;
draws by repetition and the 50-move rule were claimed for either side. The PGNs are in
`chesshw/games/` (`stockfish_elo*.pgn`; the earlier set is `*_before_draw_rules.pgn`). Scoring better against 2100 than against 1700 isn't a contradiction you
should read much into: with 16 games each, the two error bars overlap almost entirely.
(The first 48 games, before the search knew the draw rules, at 100 MHz and 1,090,000 nodes,
scored 15.5, 11.5 and 7.5; five of their seven draws were repetitions the board walked
into while ahead. The reviewer replayed every one of their moves on the model.)

Two more games were played through the actual RTL at commit 245cb31 (before the draw rules),
the whole board top simulated with its UART on a pseudo-terminal and `ch_uci.py` talking to
it, at only 5,000 nodes a move (1 ms of board time) against `UCI_Elo 1320`: both lost, as
you'd expect at that budget, and `dv/check_pgn.py` confirmed that all 51 moves the simulated
board played were exactly the model's.

Stockfish's `UCI_Elo` is calibrated at much longer time controls than 0.25 s, so read these
as results against those settings, not as a rating. 16 games give a wide error bar.

## 70.11 On the board

The bitstream is built (commit 9b9570f, 75 MHz met) but hasn't been on a board yet.
Steps: program it, plug a USB keyboard into the USB host port and a VGA monitor in, play;
then `python3 chesshw/host/ch_uci.py --port COMx` in a chess GUI (it sends the game history
as 'H' packets, so the board sees repetitions from before the position too).

## 70.12 Things to try

- A transposition table in BRAM (Zobrist hash, updated incrementally in `ch_make`): the
  biggest strength gain a software engine gets after alpha-beta itself.
- Late move reductions and null-move pruning: search less on moves that are probably bad.
- Two engines on the chip searching different root moves.
- Tune the evaluation with self-play using `ch_match.py` and the C model.
