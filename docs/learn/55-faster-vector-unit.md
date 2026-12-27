# 55. Making the vector unit faster, and proving how its loads stop

Guide 54 ended honestly: the vector unit worked, but its longest paths were about 27 ns, so a
core with it would have run at about a third of the SoC's 100 MHz. This guide takes it from
there. It shortens those paths step by step, says what each step cost in cycles, and stops
where the next step would cost more than it buys. Then it writes a formal check for the part
of the unit that an earlier review found two bugs in: what a vector load or store leaves
behind when it stops part way. The check found a third bug.

Files: core `rtl/rv32i_vec.sv`, `rtl/rv32i_vlane.sv`, `rtl/rv32i_csr.sv` (the VS rule),
`formal/vls.sby` and `formal/rv32i_vls_formal.sv` (new), `formal/mutate.py` (six `vls_`
mutants), `tests/vec/vcycles.sh` (new), `docs/vector.md` ("Cost in cycles", "Size and timing",
"Verification"). SoC: `study/timing/depth.py` (a LUT RAM fix), `study/timing/core/run_core.sh`
(`VEXT=1`).

## 55.1 Where the time went

The estimate flow of guide 31 (Yosys, then `depth.py` walking the netlist level by level)
prints the worst paths with every cell on them. For the first vector unit the top of the list
was:

- **the load/store sequencer**: from the decoded instruction, it worked out in one cycle which
  element comes next, where its bytes sit in the word, how many bytes of the vector are left,
  the byte enables, and from those which register-file bytes to write. Each of those is a
  shift or an add on top of the one before: about 30 logic levels.
- **the lanes' operand pick**: each lane picked its element out of a 128-bit register read
  (a 16-way mux for e8) and fed it straight into a DSP multiplier.
- **the register-file write**: a value from a lane went through the byte steering (which lane
  byte goes to which register column) and into the LUT RAM's write port in the same cycle.
- **reductions and the divider**: a four-lane adder tree on a lane result, and the divider's
  setup on raw register data.

One correction first: `depth.py` treated a LUT RAM's read data as if it could change when its
**write** address did. It can't (the write is clocked), so some paths through the register file
were counted that don't exist. With that fixed, and Yosys 0.60 instead of 0.33, the first
version comes out at ~23 ns (and the plain core at ~8.8 ns instead of ~9.4). Still far off.

## 55.2 Counters instead of arithmetic

The biggest win cost nothing in cycles. The sequencer recomputed, every cycle, "element i
starts at byte i x element size + vstart offset, and the vector ends at byte vl x size". But i
only ever goes up by one element, or by one 32-bit word. So keep the answers in registers and
step them:

| register | holds | steps by |
|---|---|---|
| `off_q` | byte offset of the current word from the base address | +4 per word |
| `fb_q` | first byte of the next element within the word | element size, wraps |
| `rem_q` | bytes left to the end of the vector, from this word | -4 per word |
| `wa_q` | the word's address (base + `off_q`) | +4 per word |

The byte enables become "byte j is from `fb_q` up, and below `rem_q`, and its element is
active", a compare per byte instead of a multiply and two adds in a row. The same idea runs
through the rest of the work: when a value goes up by a known step, a counter is shorter than
recomputing it.

One trap: the first word can start **before** the base address (the base isn't aligned, so the
word holding element `vstart` begins up to 3 bytes earlier), so `off_q` and `rem_q` start
negative. The first version zero-extended that -1..-3, and nearly every random test against
Spike failed at once. Signed arithmetic, sign-extended (`{o0[9], o0}`), fixed it.

## 55.3 Registers where the cycle costs nothing

Some paths needed a register in the middle, which means a cycle. The trick is to find places
where the cycle is already there:

- **The register-file write is registered.** A written value now reaches the LUT RAM a cycle
  later. The engine already waits for its own results before reading them (its interlock), so
  no instruction got slower. The lane-to-byte steering for that write is now worked out one
  stage earlier, from the element number, while the lanes compute.
- **The lanes take their operands from registers** loaded the cycle the read happens: the
  16-way element pick runs while the read port settles, and the multiplier starts from a flop.
- **The load/store sequencer is two stages**: a prepare stage works out the next micro-op, an
  issue slot holds it until the pipeline takes it. A load or store pays one cycle once, to fill
  the slot.

And some cost a cycle per use, paid knowingly:

- an indexed load or store reads the next index a cycle ahead and adds the base in its own
  stage (one cycle more at the start);
- reductions register the lane values before the adder tree (one per reduction);
- the divider latches its operands before its setup (one per element; it takes 35 anyway).

## 55.4 The result

| | LUTs | flops | DSPs | worst path (est) |
|---|---|---|---|---|
| first version | 22.7k | 4.8k | 38 | ~23 ns (~43 MHz) |
| now | 21.7k | 5.8k | 26 | ~13.2-13.7 ns (~74 MHz) |

Slightly smaller, with fewer DSPs (Yosys maps the lanes' multiplies differently once their
operands come from flops; not checked in Vivado), and about 1.7x the clock. Measured with `tests/vec/vcycles.sh` (each instruction 8 times between
two `rdcycle`): arithmetic, slides and `vsetvli` take the same cycles as before; a load or a
store one more; a reduction one more; a divide one more per element. On the vector MNIST
(`make vec-test`) that is 151k cycles an image instead of 146k (+3.5%), with every score still
identical, and the other programs on a CPU with the unit are cycle-for-cycle the same.

In time per image: 146k cycles at ~43 MHz was ~3.4 ms; 151k at ~74 MHz is ~2.0 ms. `nn.mac` on
the 100 MHz core is ~1.7 ms, so the custom instructions still win in wall time, now by 1.2x
instead of 2x.

## 55.5 Why it stops at 74 MHz

What is left is a flat list, all within a nanosecond of each other:

- a register-file read port's address: a mux over which engine is reading (about 6 levels),
  the column rotation adder, the LUT RAM, then the store data into the scalar pipeline;
- the sequencer's prepare stage: byte enables, then the skip/fill decisions, then its next
  state;
- a lane's second stage (the rounding and clipping of `vsmul`/`vnclip`) into the write steering;
- the scalar core waiting on the bus, telling the vector unit to replay, then the next pc.

A flat list is the sign that the easy part is over. Each of those needs a structural change:
each engine working out **next cycle's** read address and registering it (so the port address
comes from a flop), or a third lane stage (one more cycle on **every** vector instruction,
~10-25% on short ones). That is the next project, not a tweak. Until it's done, a `V_EXT = 1`
SoC would run at about 70 MHz, and `V_EXT` stays off in the board builds. Not run in Vivado.

## 55.6 Proving how a load stops

A vector load of 128 bytes is 32 micro-ops through the normal pipeline. An interrupt or a page
fault can stop it after any of them. The rules (RVV 1.0, section 3.7 and 7.7): `vstart` must
name the first element not finished, nothing at or past it may have been written, `mtval` must
be the faulting address, and if anything was written VS must become Dirty (so an OS saves the
vector registers). The AI review of guide 54 found two bugs right here: VS stayed Clean when a
load stopped part way, and a misaligned whole-register load restarted with the wrong `mtval`.
Random tests against Spike had passed both. So this time, a formal check.

`formal/rv32i_vls_formal.sv` runs the vector unit on its own. The spec is written from the
**instruction bits**, not from the unit's own decode (assuming on the design's outputs is how a
check ends up agreeing with a bug): it lists the (element, field) pairs from `vstart` on, each
with its address and register byte. Then, every cycle:

- each micro-op the unit sends must be the next active pair not done yet (or, unit-stride, an
  aligned word of active pairs and nothing else), at the right address (through the TLB if
  translated), size and register byte;
- when it finishes, every active pair was done; when it stops for an interrupt with `vstart`
  = K, every pair below K was done and none of K or above; on an exception, K names the
  faulting pair, `mtval` its address, and the cause fits (misaligned only if the address is);
- fault-only-first sets `vl` to the element that faulted;
- a load killed after any micro-op went down tells the CSRs to make VS Dirty.

The solver chooses `vstart`, the base and stride registers, the mask, the index values, when
the pipeline stalls, when interrupts come and what the TLB answers each cycle. One thing it does
not choose is the instruction itself: with every shape open at once, the model grew about four
times each step and stalled after ten. So each of the 15 tasks in `vls.sby` fixes one shape
(e8 masked, e32, two-field segments, strided, indexed, whole-register, mask, fault-only-first,
three-field segment stores...), and the unit's arithmetic and register reads are cut out, since
only what reaches the micro-ops matters. With that, each runs to depth 24 in 5-40 minutes with
ABC, and the merged-word e8 shapes, the hardest, to depth 18 in an hour or more. A quick cover
task per shape (`fin_*`) shows the instruction can run to the end with every active pair done,
so no shape's checks pass because nothing could happen.

## 55.7 The bug it found

The first run of the translated segment task failed. The trace: `vlseg2e16.v v8, (x1)` with
`x1` = 0xffe. Element 0's field 0 sits at 0xffe and loads fine: it writes v8. Field 1 is at
0x1000, on the next page, and that page faults. The fault is in element 0, so `vstart` stays
0. The CSR rule from the review's fix said "VS becomes Dirty if `vstart` changed": it hadn't,
but v8 had. An OS would skip saving the vector registers and lose that write.

The fix is one signal: the unit tells the CSRs `wrote` when any load micro-op of this run went
down, and the rule is now "Dirty if `vstart` changed **or** the unit wrote". vtrap, vrand and
the vector test suite all passed both before and after: none of them happened to fault on a
segment's second field of the very first element.

How do we know the check checks? `formal/mutate.py` now has six `vls_` mutants (the `wrote`
signal removed, `vstart` taken from the wrong stage, masks ignored, the physical address in
`mtval`, the wrong register for a segment field, a fault reported for the next element). Each
must make its task fail.

## 55.8 Try it

```
cd ip/riscv-core
tests/vec/vcycles.sh sim/sys_obj_v/sys_sim     # the cycle table (make sys-sim VARIANT=_v SYS_PARAMS=-GV_EXT=1 first)
cd formal && sby -f vls.sby ld_seg2_xl         # the shape that found the bug (~10 min)
python3 mutate.py 3 vls_no_wrote               # and the bug put back: must fail
```

Exercises:

1. In `vls.sby`, change `ld_seg2_xl` to three fields (`nf` = 2). Does it still finish at depth
   24? What is the longest the instruction can take, with a page walk per field?
2. `rem_q` is 11 bits, signed. Work out the largest and smallest value it can hold for VLEN 128
   and why 10 bits would not do.
3. Pick one path from 55.5 and sketch the "next address" register for it: what does the engine
   need to know one cycle early, and what happens on a stall?
