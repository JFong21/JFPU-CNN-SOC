# Learning guides: how the JFPU CNN SoC works

Beginner-friendly guides to everything in this repo, from "what is a convolution" to
reading the real Vivado timing report. Each guide explains the general idea first, then
shows exactly how *this* design does it, with file names and real numbers. You can check
every claim in the code.

**Start with [0. The whole system, end to end](00-the-whole-system.md).** It follows one video
frame from the webcam through the PC, the wire, the RISC-V CPU and the accelerator, and back to
boxes on the screen, and links every step to the guide that covers it.

| # | guide | covers |
|---|---|---|
| 0 | [The whole system](00-the-whole-system.md) | one frame end to end, time budget, reading path |
| 1 | [CNN basics](01-cnn-basics.md) | tensors, convolution, stride, padding, ReLU, pooling, FC, both networks |
| 2 | [int8 quantization](02-int8-quantization.md) | scales, M/S requant, a worked example on the real conv1, bit-exactness, BN folding |
| 3 | [Convolution on a MAC array](03-conv-on-a-mac-array.md) | im2col, output-stationary tiles, why 8x8 runs 3x3, folding, skew, cycles, utilization |
| 4 | [The accelerator RTL](04-accelerator-rtl.md) | pe, pe_array, requant, banked act_buf, the engine FSM and AGU, CSRs, BIG mode |
| 5 | [The RV32I core](05-rv32i-core.md) | 5 stages, forwarding, load-use, branches, memories, Wishbone, startup |
| 6 | [SoC bus and peripherals](06-soc-bus-and-peripherals.md) | address map, soc_bus, GPIO, UART, Ethernet MAC, clocks, reset |
| 7 | [Firmware](07-firmware.md) | build, how firmware gets into the bitstream, run_layer, infer.c, detect.c |
| 8 | [Host tools and protocols](08-host-tools-and-protocols.md) | cnn_host, draw_digit, detect_cam, UART/UDP formats, throughput, record and review |
| 9 | [The person detector](09-person-detector.md) | grid output, decoding, NMS, IoU, AP50, layer table, memory fit |
| 10 | [Training and data](10-training-and-data.md) | MNIST, COCO 2017, augmentation, loss, quantize, export |
| 11 | [Vivado and timing closure](11-vivado-and-timing.md) | flow, build scripts, constraints, reading timing.rpt, the real worst path, fixes |
| 12 | [Verification](12-verification.md) | golden models, cocotb, BFMs, pyuvm, coverage, mutation testing, bugs found |
| 13 | [Hands-on labs](13-labs.md) | 12 exercises, Python-only to timing fixes |
| 14 | [The smart camera](14-smart-camera.md) | OV7670 capture by oversampling, VGA timing, boxes without a frame buffer, integer box decoding |
| 15 | [Formal verification](15-formal.md) | assert/assume/cover, BMC, k-induction, SymbiYosys, proofs of the array, engine, bus, UART, an ISA check of the core, two bugs found |
| 16 | [Systolic array tradeoffs](16-systolic-tradeoffs.md) | output- vs weight-stationary, pipelined tiles, 4x4 to 32x32, cycles, utilization, Vivado LUT/DSP/BRAM and timing, DSP inference, fanout, which to pick |
| 17 | [The pipelined array in the detector](17-pipelined-array-in-detector.md) | FIRST flag and shadow registers, back-to-back tiles, a drain that runs by itself, 14% fewer accelerator cycles, the new formal properties |
| 18 | [The sound-tracking camera](18-sound-tracking-camera.md) | mic array + pan servo on the detector SoC, ignoring the motor, hear/turn/look/follow state machine, closed-loop simulation, servo formal proof, parts and wiring |
| 19 | [Turning all the way round](19-360-sound-tracking.md) | a ring of mics (72 beams, front from back), a stepper with a speed ramp and homing, phase accumulator, braking distance, wrapped angles, cable wrap and unwinding, the stepper's formal proof (2 bugs found), parts and wiring |
| 20 | [A search-and-rescue payload for a drone](20-search-and-rescue-drone.md) | the Lepton thermal camera's VoSPI stream, summarising frames in hardware tiles, pixel to latitude/longitude in integers, fusing colour and heat, MAVLink 2 to the flight controller, a drop behind a hardware interlock, search patterns and POD |
| 21 | [Teaching the detector to look down](21-aerial-person-detector.md) | a second set of weights for the drone, VisDrone, testing at a fixed ground scale, boxes vs finds, fine-tuning on a CPU from int8 weights, putting batch norm back, cross-layer equalization, results |
| 22 | [Moving the weights to DDR2](22-weights-in-ddr2.md) | why DDR2 is harder than block RAM, the MIG vs a custom controller, async FIFOs between two clocks, a stream buffer that hides the latency (+56 cycles a frame), write combining, loading weights after power-up, a DDR2 model for simulation |
| 23 | [Hearing a shout under the rotors](23-voice-detector.md) | what a drone sounds like, delay-and-sum beams aimed at the ground, decimation, notches that follow the motors' RPM from MAVLink, pitch by autocorrelation, noise floors, one multiplier for everything, how far it can hear and why mics on a boom matter |
| 24 | [Interrupts and a timer](24-interrupts.md) | traps vs interrupts, CSRs, what the hardware does on a trap and on mret, choosing the commit point in a 5-stage pipeline, keeping it off the branch path, a CLINT timer in microseconds, when a level interrupt must drop, handlers in C, the irqdemo firmware, how it was verified |
| 25 | [An interrupt-driven serial port for the drone](25-interrupt-driven-uart.md) | where polling breaks (a 1.15 ms copy loop vs a 64-byte FIFO), interrupt enables in the UART, ORing two devices into one line, ring buffers shared with a handler, a TX interrupt at half empty, a handler that saves 10 registers instead of 16, flooding the link in simulation to measure it |
| 26 | [Bus wait states and misaligned-access traps](26-wait-states-and-misaligned-traps.md) | what a Wishbone wait state is, registered BRAM reads acked on the second cycle, freezing a 5-stage pipeline (and why EX must commit nothing while frozen), holding a load's data in WB, misaligned load/store/jump traps and the not-taken-branch catch, how it was checked, the timing risk |
| 27 | [Fusing the thermal and colour cameras](27-thermal-colour-fusion.md) | why the two cameras don't line up in the picture (time, tiles, aim, zoom), matching them on the map instead, the inverse projection, evidence points, the day rule, measuring the boresight, a simulated comparison of each camera alone vs fused and what in it is a model |
| 28 | [Hardware multiply and divide](28-hardware-multiply.md) | the RISC-V M extension in the core: what the eight instructions do, a 33x33 multiply out of four DSP-sized pieces, restoring division one bit a cycle, stalling IF/ID/EX while MEM and WB drain, interrupts during a divide, how it was checked (and why formal swaps the arithmetic out), the software baseline 3.6x faster |
| 29 | [Recognizing spoken words](29-keyword-spotting.md) | keyword spotting on the board's mic: frames, window, FFT, mel bands in the ear's way, a log; 24 bands with two registers and shift-and-add; training data through the bit-exact model; forgetting the volume; a CNN sized for the MNIST accelerator, batch norm folded; deciding *when* a word was said; 88% on the official test set, 67% in a stream |
| 30 | [Skipping zeros](30-zero-skipping.md) | measure first: weights have no useful zeros but 60-80% of the later activations are; which zeros an output-stationary array can skip (all 8 lanes of a feed cycle); one 16-byte read examines three cycles; a row reader, a FIFO and a feeder that keep FIRST, P_MIN and BIAS right; a cycle-exact model that found a bug the outputs never showed; 25% fewer accelerator cycles, bit-exact |
| 31 | [Timing and size without Vivado](31-open-source-timing.md) | an open-source Xilinx flow in the cloud (Yosys, read_slang, nextpnr-xilinx), checking it against old Vivado reports, a post-synthesis path estimator, what each core change cost, the detector's size now (~24k LUTs, 170 DSPs, 83 BRAM), the paths to watch, why sv2v made the beamformer look 8x bigger, the stepper's braking test fixed |
| 32 | [Sending data by sound](32-acoustic-modem.md) | an acoustic modem from the board's audio jack to its mic: modelling a room's echo first, OFDM with a cyclic prefix, differential QPSK, a transmitter with no IFFT, Schmidl-Cox frame detection, why a voice looks like a preamble and the frame check that stops it, CRC + K=7 soft Viterbi + repetition across carriers, echo (not noise) as the limit, simulated message error rates |
| 33 | [FreeRTOS on the core](33-freertos.md) | what an RTOS adds to a main loop with interrupts: tasks, priorities, the tick and time slicing; what a context switch is and how the RISC-V port does it in its trap handler; what it needs from the core (nothing new); fitting the kernel in 32 KiB with no heap and no C library; seven tasks sharing the CPU in simulation, 7.4 us from a UART interrupt to its task; why the accelerator should have a done interrupt; breaking the port on purpose to prove the test |
| 34 | [Shortening the two slowest paths, for free](34-faster-paths.md) | what makes a path long (BRAM clock-to-out, fanout), checking a load's consumer one stage later from flops with the same bubbles, refreshing a waiting instruction's operands, computing the hazard flags a cycle ahead, a bus ack that is known on the request, keeping a prediction honest with formal, before/after estimates |
| 35 | [Predicting branches](35-branch-prediction.md) | why a taken branch costs two cycles in a 5-stage pipeline, measuring it on the real firmware first (15-26% of every run, minus the status polls), choosing a predictor from a Python model of the trace, a 32-entry branch target buffer in LUT RAM with 2-bit counters, checking every guess (and replaying when the table is wrong), keeping it off the longest paths, 9-18% fewer cycles |
| 36 | [Debugging the firmware with GDB](36-jtag-debug.md) | what GDB needs from the hardware, JTAG, the RISC-V debug spec's three layers (DTM, DMI, Debug Module), a TAP clocked by the system clock, halting a 5-stage pipeline at the commit point, single-step, software and hardware breakpoints, watchpoints, memory access while running, stock OpenOCD + GDB against the simulation and on Pmod JA |
| 37 | [Running programs from DDR2: caches](37-caches-and-ddr2.md) | why a cache works (locality, lines, tags, direct mapping), an instruction cache whose hit is decided from flops and a miss that refetches like a branch, a data cache that answers in WB and holds the pipeline on a miss, write-back vs write-through, fence.i for code written as data, sharing DDR2 with the accelerator, a boot loader and a program image, CoreMark within 4% of on-chip memory with 4 KB + 4 KB, which program wants which cache, why valid bits in flip-flops cost LUTs, two bugs the random tests found |
| 38 | [Neural-network instructions in the CPU](38-nn-instructions.md) | where a software CNN spends its time, a 4x int8 dot-product instruction in RISC-V custom-0 space, why the accumulators live in the unit and not the register file, an instruction that never stalls and two that wait in EX, a forwarding bug the random tests found, rewriting the CNN four-at-a-time (packed weights, channel-last activations, conv fused with pool), load scheduling with an empty asm, 18x from the instructions and 29x overall, two long paths found and fixed |
| 39 | [A 3D graphics unit](39-3d-graphics.md) | who does what (CPU geometry, hardware pixels), 12.4 fixed point, edge functions and the top-left rule, back-face culling, attribute planes and one divide per slope, why values may wrap, tiles that keep depth on chip, a tile writer that streams to DDR2, double buffering and a scanout that is never late, ordered dither to RGB444, checking every VGA frame against a model, a 12.9 ns path fixed |
| 40 | [Camera video as JPEG over Ethernet](40-jpeg-video.md) | what each JPEG step saves (YCbCr, 4:2:0, DCT, quantization, Huffman), 16-line strips instead of a frame buffer, an integer DCT with 8 multipliers per pass, dividing by multiplying with a reciprocal and building the next table ahead, Huffman codes and byte stuffing, never sending a broken frame (skip or finish stale), back-pressure from the network to the camera, RTP/JPEG and why no headers are sent, checking against ffmpeg's own RTP receiver, tests that passed with the RTL broken |
| 41 | [A Unix on the CPU: privilege modes, virtual memory and xv6](41-unix-xv6.md) | what a kernel needs from the CPU, M/S/U modes and trap delegation, Sv32 page tables and megapages, why the A and D bits fault instead of being set by hardware, two TLBs and a walker that reads through the data cache, translation decided in EX from flops, atomics as two micro-ops, porting xv6 from RV64/Sv39 to RV32/Sv32, a file system linked into the kernel, riscv-tests in U-mode under paging, a 12.5 ns path left as a follow-up |
| 42 | [Two CPUs: coherent caches, atomics and xv6 on both harts](42-two-harts.md) | what cache coherence means, write-through plus invalidate vs MESI, snoops and the fill-kill window, a bus lock for AMOs and lr/sc (and the spinlock that starved), a shared CLINT for IPIs and per-hart timers, fences and store-to-load reordering, parking hart 1 in the boot loader, xv6 with NCPU 2, a k-induction proof of coherence with mutants |
| 43 | [Floating point in hardware: the RISC-V F extension](43-floating-point.md) | how a float is stored, subnormals and NaNs, rounding and the one right answer, flags, fused multiply-add, one fused datapath for add/mul/fma, guard and sticky bits, f registers written after commit, the flw hazard from flops, mstatus.FS and lazy context switches in FreeRTOS, a float benchmark 10.5x faster than soft-float and bit-identical to it and to a PC, SoftFloat/TestFloat, formal and equivalence checks, what it costs in LUTs and MHz |
| 44 | [A disk that remembers: microSD storage for xv6](44-microsd-storage.md) | what is inside an SD card, SD mode vs SPI mode, commands, R1 and the CRC7, data tokens, CRC16 and busy, the start-up dance (CMD0, CMD8, ACMD41, SDHC vs SDSC), a controller that does bytes and leaves decisions to software, why polled and not DMA (an unsnooped write-back cache), a card model written from the spec that injects faults and referees the host, an MBR partition and a driver that retries, a runt SCK pulse the proof found, pulling the plug mid-write and xv6's log putting it right, a host fsck |
| 45 | [xv6 on the network: an Ethernet controller and a small IP stack](45-ethernet-for-xv6.md) | what a NIC does and leaves to software, buffers inside the controller instead of DMA (an unsnooped cache), receive and transmit rings, full vs empty with one extra pointer bit, two unrelated clocks and Gray-coded pointers, an interrupt without a PLIC (machine-mode handoff), receive livelock and polling, ARP/IPv4/ICMP/UDP and what each layer checks, a TAP device as the other end of the wire, hostile frames, a proof whose receive side had been optimised away |
| 46 | [A tiny language model: a transformer writing Shakespeare on the SoC](46-tiny-language-model.md) | what a transformer computes (embeddings, attention, the KV cache, feed-forward, RMSNorm, sampling), training a 0.8M-parameter character model, why batch-1 generation is limited by DDR2 bandwidth and not multipliers (16 lanes vs a systolic array), a matrix-vector engine with requantize in hardware, every number an integer and still no quality loss, the KV cache laid out as two more matrix-vector products, Amdahl's law in cycles per character, text on the UART identical to a PC character for character |
| 47 | [The language model on the board: from a simulation to a chat program](47-language-model-on-the-board.md) | a board top with the DDR2 controller and a second clock domain, loading 897 KiB into DDR2 over the USB-UART and checking it arrived, a write-back cache hiding data from an accelerator (and fence.i as the fix), a protocol a person and a program can both read, sliding the context to write stories longer than the model can see, testing at three levels (fake board, whole SoC with empty DDR2, board top on its pins) before Vivado |
| 48 | [Two instructions a cycle: a dual-issue CPU](48-dual-issue.md) | lanes and what a pair has to share, which instructions may go together and why (RAW, one bus, one redirect), a fetch queue so the RAM address never waits for ID, precise traps with two lanes (which lane trapped), proving pairing order with the spec's next pc, an equivalence proof that the old core didn't change, reading critical paths and the two patterns that kept coming back, cycles vs clock: 1.23x fewer cycles for roughly the same run time |
| 49 | [Only signed programs: secure boot with a hash engine](49-secure-boot.md) | hashes and signatures, why LMS (a signature made only of SHA-256: Winternitz chains, Merkle trees, trees of trees, and why each one-time key may sign once), checking against RFC and NIST vectors, a SHA-256 engine at one round a clock with a chain mode for the signature's inner loop, a boot ROM that trusts nothing in writable memory, a lock that holds until reset and keeps JTAG shut, 36-57x faster than software, proofs with a ROM that k-induction forgot, an honest list of what it does not protect against (start with the bitstream) |
| 50 | [Learning on the chip: teaching the digit network your handwriting](50-on-device-learning.md) | training in one page (softmax, cross-entropy, the gradient p - onehot, SGD), why only the last layer learns, int16 master weights so small updates add up, a softmax in base 2 with one division, an exact recipe three implementations match bit for bit, one engine whose 10 multipliers do both the forward pass and the update, catastrophic forgetting and rehearsal, 153x faster than the CPU, an honest study over 488 writers (helps the people it reads worst, forgets a little), a synthesis estimate that found RAMs built from 82,000 flip-flops |
| 51 | [Learning on the board: teach it your handwriting, keep what it learned](51-learning-on-the-board.md) | a board top for the learning build, where a trained layer lives (block RAM forgets at power-off) and keeping it on the PC instead of flash or an SD card, a checked upload command, profile files with the taught digits so training can carry on, a ring of digit slots, cleaning up the serial line after a broken command, a before/after check on your own digits, three levels of tests before Vivado |
| 52 | [Shifting before rounding: the requantize stage and the timer compare at 100 MHz](52-faster-requant.md) | why a round-then-shift is slow, the identity that shifts first and rounds with one bit, moving a clamp onto constants, proving the new logic equal to the old (and finding where the old one overflowed), compare once per kind of write so the bus decode only picks, same-session before/after estimates because of noise, what is still just over 10 ns and why it was left |
| 53 | [A music synthesizer in hardware](53-music-synthesizer.md) | a USB keyboard through the board's PS/2 emulation (frames, scan codes, typematic repeats), the phase accumulator and why its pitch is exact, aliasing and the PolyBLEP fix with a reciprocal instead of a divider, two-operator FM, exponential envelopes with a shift, a resonant state-variable filter and where it goes unstable, 16 voices on one multiplier, voice stealing and a sustain pedal, headroom and clipping, one open-drain pin to an audio jack (interpolation + delta-sigma), a demo rendered from the board top's audio pin |
| 54 | [A vector unit: the RISC-V V extension on the core](54-vector-unit.md) | length-agnostic vectors (vsetvli, LMUL groups, masks) and why they beat fixed-width SIMD, the embedded Zve32x profile, VLEN and lanes, arithmetic that retires as it starts and finishes in the background, loads and stores as micro-ops through the normal pipeline, vstart: a page fault or an interrupt in the middle of a 128-element load, proving the core unchanged when it is off, checking against Spike and an existing suite, MNIST with standard intrinsics (pool before requant, requant in one vsmul), 34x plain C and about nn.mac per cycle, and an honest synthesis: 5x the core and ~36 MHz |
| 55 | [Making the vector unit faster, and proving how its loads stop](55-faster-vector-unit.md) | reading a worst-path list, counters that step instead of arithmetic recomputed every cycle (and the sign trap in them), registers where the cycle is free (a registered write behind an existing interlock, operands latched while the port settles) and where it costs one, the cycle table before and after, why a flat list of paths means the easy part is over (~74 MHz, not 100), a formal check of vector load/store stop and restart written from the instruction bits, one shape per task to keep BMC in reach, and the segment-load VS bug it found |
| 56 | [A GPS receiver: finding satellites below the noise and working out where you are](56-gps-receiver.md) | pseudoranges and the clock as a fourth unknown, the C/A code and why correlation finds a signal 1/100 of the noise, a signal simulator that knows the answer, acquisition as a delay x Doppler search with 128 delays at once and thresholds from chi-square statistics, NCOs and early/prompt/late correlators, PLL/FLL/DLL in one shared integer loop engine, bit sync, the 20 ms bit loop that took tracking from 32 to 26 dB-Hz, LNAV parity and ephemerides, Kepler orbits, Sagnac and least squares on the RISC-V core, samples over UDP with lost datagrams filled, bit-exact tests from the model to the whole chip |
| 57 | [Out of order: a CPU that runs instructions when their inputs are ready](57-out-of-order.md) | renaming (a private home for every result), a reorder buffer that keeps program order, wake-up two cycles ahead so dependent instructions run back to back, checkpoints to take back a wrong guess, a load/store queue, precise traps, which IO reads may go early (and why a safe rule made the CPU slower than the in-order one), the double interrupt from an acknowledge still on its way, "is this instruction dead?" asked in the wrong place, 1.34x fewer CoreMark cycles but a 1.4x slower clock for 6x the logic |

## Runnable examples (numpy only)

```sh
python3 docs/learn/examples/dataflow_demo.py   # a conv computed 3 ways, incl. a cycle-level 8x8 systolic array
python3 docs/learn/examples/quant_demo.py      # requantization on the real digit model's conv1
```

Both check themselves against `ml/intmodel.py`, the spec of truth. `examples/worst_path_detect.txt`
is the detector build's real worst timing path, used in guide 11.

## Glossary

| term | meaning | guide |
|---|---|---|
| **activation** | a value flowing between layers (the input image counts too) | 1 |
| **AGU** | address generation unit: computes which bytes to read each cycle | 3, 4 |
| **AP50** | average precision with an IoU ≥ 0.5 match rule; 1.0 is perfect | 9 |
| **BMC** | bounded model checking: a solver checks every input sequence up to k cycles from reset | 15 |
| **BFM** | bus functional model: test code that drives a bus protocol | 12 |
| **BRAM** | block RAM, a 36 Kbit dual-port memory tile in the FPGA | 4, 11 |
| **bit-exact** | identical down to every bit, not just close | 2, 12 |
| **context switch** | saving one task's registers and loading another's, so the CPU carries on with a different program | 33 |
| **counterexample** | the input trace a formal tool returns when a property can fail | 15 |
| **CSR** | control/status register, a memory-mapped register | 4 |
| **custom opcode** | one of the four RISC-V major opcodes (custom-0..3) reserved for non-standard instructions, so they never collide with a standard one | 38 |
| **DSP48** | the FPGA's hard multiply-accumulate block | 4, 11, 16 |
| **dot-product instruction** | one instruction multiplying several packed small values pairwise and adding the products (nn.mac: four int8) | 38 |
| **dataflow** | which operand stays inside the PEs of a systolic array: outputs, weights or inputs | 16 |
| **FCS** | frame check sequence: the CRC-32 at the end of an Ethernet frame | 6 |
| **fanout** | how many inputs one signal drives | 11 |
| **folding** | running a big layer on a small array by looping over tiles | 3 |
| **forwarding** | sending a result straight to a later instruction before it reaches the register file | 5 |
| **induction (k-)** | a formal proof that a property holds forever: k good cycles always lead to a good next one | 15 |
| **LMS / HSS** | hash-based signatures (RFC 8554): one-time Winternitz keys under a Merkle tree; HSS stacks trees. Stateful: never sign twice with one leaf | 49 |
| **HWC** | channel-last layout: all channels of a pixel next to each other in memory | 38 |
| **im2col** | rewriting a convolution as a matrix multiply | 3 |
| **IoU** | intersection over union: overlap of two boxes, 0..1 | 9 |
| **IPC** | instructions per cycle: how many instructions finish each clock on average (1/CPI) | 48 |
| **K** | the reduction length, C_in × KH × KW, the MACs per output | 1, 3 |
| **MAC** | multiply-accumulate, `acc += a * b` | 1 |
| **MMCM** | the FPGA's clock synthesizer | 6, 11 |
| **MMIO** | memory-mapped I/O: hardware registers accessed like memory | 5, 6 |
| **mutex** | a lock that only one task can hold at a time, so shared things (a console) are used one at a time | 33 |
| **NMS** | non-max suppression: removing duplicate boxes | 9 |
| **output-stationary** | a dataflow where each PE keeps its output sum while inputs stream past | 3, 16 |
| **secure boot** | the first code the CPU runs starts only programs signed with a trusted key | 49 |
| **superscalar / dual issue** | a CPU that starts more than one instruction per cycle; in order = never letting a younger one overtake | 48 |
| **out of order** | running instructions as soon as their inputs are ready, then committing them in program order (reorder buffer, renaming) | 57 |
| **weight-stationary** | a dataflow where each PE holds one weight and partial sums flow through the array | 16 |
| **PE** | processing element, one MAC cell of the array | 3, 4 |
| **pblock** | a placement region constraint in Vivado | 11 |
| **requant** | rescaling an int32 sum to int8 with `(acc·M + round) >> S` and a clamp | 2, 4 |
| **RMII** | the 2-bit, 50 MHz interface between the Ethernet MAC and PHY | 6 |
| **RTOS** | real-time operating system: a small kernel that switches the CPU between tasks by priority | 33 |
| **scale** | the float a quantized integer is multiplied by to give its real value | 2 |
| **SGD** | stochastic gradient descent: after each example, move every weight a little against its gradient | 50 |
| **softmax / cross-entropy** | scores to probabilities that add up to 1 / the loss -log p(right answer); its gradient is p - onehot | 50 |
| **catastrophic forgetting** | a network trained only on new examples losing what it knew; rehearsal (mixing old examples in) fights it | 50 |
| **slack / WNS** | time to spare on a path / the worst one; negative = fails timing | 11 |
| **slew limit** | a cap on how fast a setpoint may change per step | 18 |
| **sparsity** | the share of zeros in a tensor; hardware can skip the work they would cost | 30 |
| **systolic array** | a grid of PEs passing data neighbour to neighbour each cycle | 3 |
| **task** | an RTOS program: a function that never returns, with its own stack and priority | 33 |
| **tick / time slice** | the RTOS's periodic timer interrupt; tasks of equal priority take turns, one tick each | 33 |
| **tile** | the 8 output pixels × 8 output channels the array computes at once | 3 |
| **UART** | a simple serial line: start bit, 8 data bits, stop bit | 6, 8 |
| **Wishbone** | the simple on-chip bus between the CPU and the peripherals | 5, 6 |
