# 33. FreeRTOS on the core: several programs sharing one CPU

Every program on this SoC so far has been one loop. `fw/detect.c` does a frame, then the
people counter, then the UART, then the sound tracker, round and round; the interrupts from
[guide 24](24-interrupts.md) and [guide 25](25-interrupt-driven-uart.md) only move bytes into
ring buffers for that loop to pick up later. That works until two jobs both want the CPU for
a long time, or one of them must answer *now* while the other is halfway through something.

A **real-time operating system** (RTOS) fixes that by running several *tasks*, each written
as if it had the CPU to itself, and switching between them: when something more urgent
becomes ready, and, for tasks of equal importance, every timer tick. This guide puts
**FreeRTOS**, the most widely used small RTOS, on the RV32IM core, and shows in simulation
seven tasks sharing it: MNIST on the accelerator, a CPU-only checksum, two register tests, a
periodic task, a UART link through an interrupt and a queue, and a monitor that checks them
all.

Nothing in the hardware changed. Everything FreeRTOS needs from a CPU was already in the core
(guides 24, 26 and 28); this is a pure firmware project, plus a 32 KiB memory option on the
MNIST board top.

Run it:

```
make run PROG=rtos            # ~20 s: builds fw/rtos.c, the 32 KiB SoC model, runs the self-test
```

## 33.1 Tasks, priorities and the tick

A FreeRTOS **task** is a C function that never returns, with its own stack:

```c
static void beat_task(void *arg) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&last, pdMS_TO_TICKS(10));   // sleep until 10 ms after the last wake
        LEDS ^= 1;
    }
}
```

Every task is in one of four states:

| state | meaning |
|---|---|
| **running** | it has the CPU (one task at a time on one core) |
| **ready** | it could run, but something else has the CPU |
| **blocked** | waiting for time to pass, or for a queue, semaphore or notification |
| **suspended** | taken out of scheduling until someone resumes it |

The **scheduler** has one rule: *the highest-priority ready task runs*. It applies the rule
whenever something can change the answer:

- a task blocks (`vTaskDelay`, `xQueueReceive` on an empty queue...) or yields (`taskYIELD`);
- an interrupt makes a task ready (a byte arrived, so the task waiting on the queue can go);
- the **tick**, a timer interrupt every 1 ms here, wakes tasks whose delay has run out.

When several ready tasks share the top priority, **time slicing** gives each one tick in turn,
round robin. That is the piece that lets two tasks that never block both make progress.

The difference from the main loop plus interrupts of guide 24 is where the waiting happens. A
task that waits for a byte *blocks*, using no CPU at all, and the kernel brings it back the
instant the byte arrives, in front of whatever lower-priority work was running. Nobody has to
write the loop that decides who goes next.

## 33.2 What a context switch is

Switching from task A to task B means: save everything that is "A's state of the CPU" (its 31
registers, its program counter, its `mstatus`), and load B's. Each task's state lives on top
of its own stack while it isn't running; the kernel only keeps each task's stack pointer, in
its **TCB** (task control block).

On RISC-V the FreeRTOS port does this inside the trap handler, so a switch is always "take a
trap, save A, pick B, `mret` into B". There are three ways in:

| way in | cause | what happens |
|---|---|---|
| tick | `mtime >= mtimecmp`, mcause 0x8000_0007 | move `mtimecmp` one tick on, `xTaskIncrementTick()`, switch if that made a task ready or it's time to slice |
| other interrupt | UART RX here, mcause 0x8000_000B | the application's handler; it may make a task ready and ask for a switch |
| yield | `ecall` from a task, mcause 11 | switch; `mepc += 4` so B's return skips the `ecall` |

The port's handler, `freertos_risc_v_trap_handler` in `fw/freertos/portable/GCC/RISC-V/portASM.S`,
step by step:

1. `addi sp, sp, -124` and store x1, x5..x31, `mstatus` and the critical-nesting count on the
   **interrupted task's stack** (x2 is the stack pointer itself; x3/x4 are gp/tp, the same for
   every task).
2. Read `mcause` and `mepc`; save `mepc` (plus 4 for an `ecall`) with the rest.
3. Store `sp` in the current TCB, then switch `sp` to a separate **interrupt stack**, so a
   handler's calls don't need room on every task's stack.
4. Dispatch on `mcause` (table above). `vTaskSwitchContext()` only changes the pointer
   `pxCurrentTCB`.
5. Load `sp` from whatever TCB `pxCurrentTCB` points at *now*, restore that task's registers
   and `mepc`, `mret`. If nothing switched, that is the same task and it carries on.

A brand-new task gets a fake saved frame built by `pxPortInitialiseStack`, so the first
`mret` into it "returns" to the start of its function with its argument in `a0`.

**Critical sections** (`taskENTER_CRITICAL`) on this port are just `csrc mstatus, 8`
(interrupts off) and a nesting counter; the tick can't land in the middle of the kernel's own
list updates.

## 33.3 What the port needs from the core, and where it already was

| FreeRTOS needs | the core has it since | notes |
|---|---|---|
| `mtvec` direct mode, `mepc`, `mcause`, `mstatus.MIE/MPIE`, `mret` | guide 24 | the handler is 256-byte aligned (`.align 8`); `mtvec` needs only 4 |
| `ecall` as a trap, mcause 11 | guide 24 | the yield |
| a timer interrupt: `mtime`, `mtimecmp`, MTIE | guide 24 (CLINT at 0x1F00_0000) | addresses go in `configMTIME_BASE_ADDRESS` / `configMTIMECMP_BASE_ADDRESS` |
| a safe 64-bit `mtimecmp` update | guide 24 | the port writes the high word, then the low word. In between, `mtimecmp` holds the new high word with the old low word: if the low word wrapped, that is far above the new time; if not, it is the old time, already passed, and the handler runs with interrupts off. So no extra interrupt (guide 24's three-write sequence is for code that can be interrupted) |
| `mhartid` | reads 0 | the port picks `mtimecmp` for hart 0 |
| `mie` MEIE for the UART | guide 25 | the port turns on MTIE + MEIE when the scheduler starts |
| loads/stores of the saved frame | word aligned | no misaligned traps can come from the port (guide 26) |
| multiply/divide | guide 28 | not needed by the kernel; the firmware is built rv32im anyway |

One naming trap: the port computes the tick's step in `mtimecmp` as
`configCPU_CLOCK_HZ / configTICK_RATE_HZ`. On this SoC `mtime` counts microseconds whatever
the core clock (`TIMER_DIV = CLK_HZ / 1e6`), so `configCPU_CLOCK_HZ` is **1 000 000**, the rate
of `mtime`, not 100 MHz. Set it to the core clock and the tick comes every 100 ms.

The chip-specific header is the kernel's own `RV32I_CLINT_no_extensions`: there are no extra
registers to save (no FPU, no vector unit).

## 33.4 Fitting it in 32 KiB

The kernel is vendored unmodified in `fw/freertos/` (V11.3.3; `fw/freertos/README.md` lists
what was copied). The application's side is `fw/rtos/` and `fw/rtos.c`.

| what | bytes | |
|---|---|---|
| kernel code: `tasks.c` 7.6 k, `queue.c` 3.0 k, port 1.0 k, `list.c` 0.2 k | 11 800 | after `--gc-sections`; built without `configASSERT` the kernel would be about a quarter smaller |
| application code: `fw/rtos.c` 5.9 k, the register tests 1.2 k, `libc.c`, `crt0.S` | 7 400 | |
| read-only data | 5 700 | 4 000 of it is the integer model's scores for the 100 images |
| `.bss`: stacks, TCBs, the queue, kernel state (all static) | 7 000 | 9 tasks, 96 to 192 words of stack each |
| the interrupt stack | 600 | whatever is left between `.bss` and the top of RAM (the top 16 bytes are kept free by `link32.ld`) |
| **total** | **32 768** | |

Three choices keep it small and predictable:

- **Everything is static.** `configSUPPORT_DYNAMIC_ALLOCATION = 0`: every stack, TCB, queue and
  mutex is a `static` array (`xTaskCreateStatic` and friends), so there is no heap to size or
  run out of, and the linker's map shows where every byte goes. If it doesn't fit, the link
  fails, not the program.
- **No C library.** The firmware is built `-nostdlib` like all the others. The kernel calls
  `memset`, `memcpy`, `memcmp`, `strlen` and `strcpy`; `fw/rtos/libc.c` has byte loops for
  them, and `fw/rtos/string.h` / `stdlib.h` stand in for the system headers. (gcc can turn a
  byte loop *into* a call to `memset`, so those two functions turn that optimization off.)
- **The interrupt stack is main's old stack.** Once `vTaskStartScheduler()` runs, `main()`
  never comes back, so its stack at the top of RAM is free. The linker symbol
  `__freertos_irq_stack_top = _stack_top` (fw/Makefile) gives it to the port. `main()` paints
  that area before starting the scheduler and the monitor measures the deepest byte that
  changed: 112 bytes used of 600. The link itself fails if fewer than 512 bytes are left
  (`STACK_MIN=512` in fw/Makefile), so there are only about 90 bytes of room for more code or
  data before something has to give: the monitor's stack (95 words still free) or the
  interrupt stack's margin are the places to take it from.

It needs `MEM_WORDS = 8192` (32 KiB of instruction and data memory, like the detector and the
drone builds): `make run PROG=rtos` sets it, and so does `scripts/build.tcl -prog rtos` (the
MNIST board top got a `MEM_WORDS` parameter for this).

## 33.5 The demo

| task | priority | what it does | blocks? |
|---|---|---|---|
| `monitor` | 4 | (simulation) waits for the others' notifications, checks everything, prints the table, ends the run | yes, on notifications |
| `uart` | 3 | takes bytes from the UART interrupt's queue; checks the ping lines (simulation) or runs a tiny shell (board: `s` stats, `r` run MNIST again, anything else echoed) | yes, on the queue |
| `beat` | 2 | wakes every 10 ms with `xTaskDelayUntil`, measures how late it woke, blinks LED 0 at 2 Hz | yes, on time |
| `sender` | 2 | (simulation) 12 lines `ping N` out of the UART; the testbench's `+uart_loop` sends them back in | yes, between lines |
| `infer` | 1 | the 100 MNIST ROM images through the accelerator, every score compared with the integer model | **never** while working |
| `hog` | 1 | CRC-32 of the 78 400-byte image ROM, bit by bit (~6 M cycles) | **never** while working |
| `rt_pre` | 1 | `regtest_preempt`: fills x1, x5..x30 with known values and checks them forever | **never** |
| `rt_yld` | 1 | `regtest_yield`: the same, but yields (`ecall`) after every pass | yields |
| `IDLE` | 0 | the kernel's; never runs here (priority 1 is never empty) | |

The three tasks that never block share priority 1, so **only the tick** moves the CPU between
them: each gets about a third. Everything else preempts them the moment it has work.

Some details worth reading in `fw/rtos.c`:

- **The UART interrupt** (`freertos_risc_v_application_interrupt_handler`): the port calls it
  for every interrupt that isn't the tick. It drains the receive FIFO into a queue with
  `xQueueSendFromISR`, each byte stamped with `mcycle`, and ends with
  `portYIELD_FROM_ISR(woken)`: if the queue woke `uart` (priority 3), the trap returns straight
  into it instead of into the task it interrupted. Without that one line the byte would wait for
  the next tick, up to 1 ms (one of the broken variants in 33.7 shows it: 99 341 cycles).
- **The console** is shared by every task, so it is behind a **mutex**: a line from one task
  can't be cut in half by another's. In simulation it is the testbench's console register; on
  the board it is the UART.
- **The beat's lateness** needs the time of the tick that woke it. The port keeps `ullNextTime`
  two ticks ahead of the tick count, so `beat` works out once where tick 0 was in `mtime` and
  compares every wake with `base + tick * 1000 us`.
- **Counting preemptions**: the kernel calls `traceTASK_SWITCHED_OUT()` and
  `traceTASK_SWITCHED_IN()` on every switch (`FreeRTOSConfig.h` points them at `fw/rtos.c`).
  A switch away from a busy task that never blocks is a preemption; a switch *straight* from one
  busy priority-1 task to another priority-1 task can only be the tick's time slicing (anything
  else would put a higher-priority task in between).

### Why `infer` polls the accelerator instead of yielding

`accel.h` has a hook, `ACCEL_IDLE()`, called while waiting for a layer. Making it `taskYIELD()`
looks friendly, but it is the wrong trade here: a layer takes 9 to 43 us, and yielding hands
the CPU to `hog` or `rt_pre`, which never yield back, so `infer` waits for the rest of a 1 ms
slice, and with two of them, two slices. Three layers per image, 100 images: around half a
second of waiting for 8.9 ms of accelerator work. Polling 40 us is cheaper than one switch away
and back.

The real fix is in hardware: an accelerator **done interrupt**. Then `infer` would block on a
semaphore that the interrupt gives, use no CPU during a layer, and wake within a few
microseconds of the end of it (33.6 measures that path for the UART: 7.4 us). That is the usual
reason accelerators and DMA engines have interrupts, and a good next project.

## 33.6 Results (simulation)

`make run PROG=rtos`, 28.5 M cycles (285 ms at 100 MHz):

```
FreeRTOS V11.3.3 on jfpu_riscv, simulation self-test
ROM CRC-32 3d10159f
uart: all lines back
beat: 20 beats
hog: ROM CRC 3d10159f in 206426 us
infer: 100 images in 214368 us
task      prio   cpu us    cpu%  stack free (words)
monitor      4      136     0.0      95
rt_yld       1      388     0.1      59
rt_pre       1    79325    36.2      57
IDLE         0        0     0.0      93
beat         2      145     0.0      69
hog          1    62466    28.5      73
uart         3      403     0.1     123
sender       2      373     0.1      69
infer        1    75822    34.6     131
ticks 219, context switches 406, preempted while busy: infer 76 hog 72 regtest_preempt 81, time slices 175
```

- **Time slicing works**: `infer`, `hog` and `rt_pre` got 35%, 29% and 36% of the CPU. Alone,
  the 100 images take 76 ms; sharing, they took 214 ms, and the CRC (62 ms of CPU) took 206 ms.
  Same answers: 100/100 scores bit exact, and the CRC equal to the one computed before the
  scheduler started. (`3d10159f` is also what Python's `zlib.crc32` gives for `mem/images.hex`.)
- **Interrupt to task: 744 cycles on average (7.4 us), 758 at worst**, from the UART
  interrupt's first C line to the `uart` task holding the byte, while the priority-1 tasks were
  busy. That is the port's register save, the queue, the scheduler's pick, the stack-overflow
  check and the restore. The `sender` sends each line's first byte alone so that this is measured
  with nothing else in the way: the rest of a line arrives every 160 cycles (the simulation's
  UART runs at `UART_DIV = 16`), faster than a byte's trip through the kernel, so those bytes
  queue up (the queue holds 32; none were dropped).
- **The 10 ms beat woke at most 6 us after its tick.**
- **No register was ever lost**: `rt_pre` checked all 27 registers and `mstatus.MIE` 82 000
  times and was preempted mid-check more than 80 times; `rt_yld` went through the `ecall` path 81 times,
  every other time with interrupts off, and always came back with its own `mstatus`.
- **Critical sections hold the tick off**: spinning 1.5 ticks inside `taskENTER_CRITICAL`, the
  tick count didn't move; once it ended, the pending tick came in and the count caught up.
- **Stacks**: every task kept at least 57 words free (`uxTaskGetStackHighWaterMark`, also
  checked by `configCHECK_FOR_STACK_OVERFLOW = 2` at every switch). Interrupt stack: 112 of 600
  bytes.

## 33.7 How it was checked

The monitor's checks (all must pass for `SIM PASS`): every task reported in; 100 correct and 0
mismatched scores; no accelerator errors; `infer`, `hog` and `rt_pre` each preempted more than
10 times while busy; more than 100 time slices; CRC equal to the reference; both register tests
still passing with no error (and `rt_pre` always running with interrupts on); 12 lines back
intact; interrupt-to-task under 3000 cycles; beat under 200 us late; no tick counted inside a
1.5-tick critical section, and the count caught up after it; no stray interrupt; at least 128 bytes of interrupt stack spare. A kernel
`configASSERT`, a stack overflow or an unexpected trap (mcause, mepc, mtval printed) ends the run
as a failure; so does the monitor not hearing from everyone within 600 ms of simulated time, and
the testbench's 100 M cycle limit.

A test that never fails proves nothing, so each of these was broken on purpose and the run
re-done:

| broken on purpose | result |
|---|---|
| the port doesn't restore x28 after a switch | FAIL: both register tests see a wrong register and suspend themselves, and `infer` (whose compiled code keeps values in t3) never finishes its 100 images |
| the port doesn't save x28 | FAIL: the same checks |
| the port doesn't restore `mstatus` (a task gets the previous task's interrupt enable) | FAIL: `rt_pre` finds itself running with interrupts off after `rt_yld` yields with them off |
| `portDISABLE_INTERRUPTS()` does nothing (critical sections don't mask) | FAIL: 2 ticks counted inside the 1.5-tick critical section. Nothing else notices: a race needs an interrupt inside a few instructions, which 28 M cycles never happened to hit |
| interrupts return to `mepc + 4`, like an `ecall` | FAIL: a trap (load address misaligned) as soon as a skipped instruction matters |
| an `ecall` returns to `mepc`, not `mepc + 4` | FAIL (timeout): the yielding task yields again forever |
| the tick handler never switches (ignores `xTaskIncrementTick`) | FAIL (timeout) |
| `configUSE_TIME_SLICING = 0` | FAIL: 0 time slices. Everything still finishes, because every higher-priority wake rotates the priority-1 list too; only the slice count tells the two apart |
| the UART interrupt doesn't call `portYIELD_FROM_ISR` | FAIL: interrupt to task 99 332 cycles (it waits for the tick) |
| the tick handler doesn't write `mtimecmp`'s low word | FAIL (timeout): the tick stops, so does every delay, and the monitor's own deadline with them; the testbench's cycle limit ends it |
| the register test stacks cut to 34 words | FAIL: `configCHECK_FOR_STACK_OVERFLOW` reports `rt_yld` |

One that is *not* caught, on purpose: `beat` using `vTaskDelay(10)` instead of
`xTaskDelayUntil`. `vTaskDelay` counts from the tick the task calls it in, and `beat`'s work is
a few microseconds, far less than a tick, so it still wakes on every tenth tick. The difference
shows when a task's own work crosses a tick boundary: then each `vTaskDelay` period stretches
by a tick and the schedule drifts, while `xTaskDelayUntil` keeps it.

The testplan entry is CORE-22 (`dv/testplan.yaml`), and `make test` runs it after `irqdemo`.

## 33.8 On the board

Not tried yet: no board or Vivado in the cloud. To build it:

```
make fw                                                        # fw/hex/rtos.hex is committed too
vivado -mode batch -source scripts/build.tcl -tclargs -prog rtos
```

Leave **SW15 down** (SW15 up is the simulation self-test, which drives the UART into itself).
Open the USB serial port at 1 Mbaud: the banner and ROM CRC appear, then MNIST runs once (the
7-segment display shows the round, images done and correct count), LED 0 blinks at 2 Hz, typing
echoes, `s` prints the stats table and `r` runs the 100 images again.

What could differ on hardware: the UART at 1 Mbaud gives bytes every 1000 cycles instead of
160, so they won't pile up the way they do in simulation; and the 32 KiB build of the MNIST top
has never been through Vivado (+8 BRAM36 over the 16 KiB build; the MNIST SoC has plenty of
room).

## 33.9 Things to try

- Give the accelerator a done interrupt (OR it into `irq_ext_i` with the UART's, guide 25) and
  let `infer` block on a semaphore; measure how much CPU `hog` and `rt_pre` gain.
- Set `configUSE_PREEMPTION = 0` (cooperative scheduling): who starves, and what does the
  interrupt-to-task latency become?
- Raise `hog` to priority 2: `infer` and `rt_pre` get nothing until the CRC is done. That is
  *starvation*, the price of strict priorities.
- Shrink a task's stack below its high-water mark and watch `configCHECK_FOR_STACK_OVERFLOW`
  catch it.
- Measure a single context switch: time an `ecall` from `rt_yld` back to itself with no other
  priority-1 task ready.
