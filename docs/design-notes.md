# Notes on register behaviour

- GPIO has two extra registers: `0x18 SCRATCH` (the simulation testbench ends the run
  when firmware writes it) and `0x1C CONSOLE` (a byte the testbench prints). Both are
  harmless on the board.
- A rejected descriptor sets ERR **together with** DONE, so a DONE poll still ends.
- START and the config registers are ignored while BUSY, and BUSY includes the cycle a
  START is in flight. STATUS always reads BUSY or DONE between a START and the end of
  its run. After SOFT_RST, read STATUS once before touching a buffer.
- For the one cycle START is in flight, STATUS already reads BUSY and not DONE, so a
  poll right behind the START write can't see the previous run's DONE.
- Extra ERR checks: input over 8 KB, bias past entry 64, zero sizes, raw mode with
  C_out > 16.
- `fw/model_params.h` also carries labels, golden predictions and checksums, and
  `fw/golden_scores.h` the integer model's scores, so the board checks scores exactly,
  not just predictions.
