# FreeRTOS kernel (vendored, unmodified)

The files here are copied byte for byte from the FreeRTOS-Kernel repository, tag **V11.3.3**
(commit `89592801dd8b73329a7583719b7e3567b50910e5`), https://github.com/FreeRTOS/FreeRTOS-Kernel.
They are MIT licensed: see `LICENSE.md`.

Only what `fw/rtos.c` needs is kept:

| here | from the kernel repository |
|---|---|
| `tasks.c`, `queue.c`, `list.c` | the scheduler, queues/semaphores/mutexes, lists |
| `include/` | every public header (minus `CMakeLists.txt` and `stdint.readme`) |
| `portable/GCC/RISC-V/` | `port.c`, `portASM.S`, `portContext.h`, `portmacro.h` |
| `portable/GCC/RISC-V/chip_specific_extensions/RV32I_CLINT_no_extensions/` | the chip header: CLINT timer, no extra registers to save |

Not copied: `timers.c`, `event_groups.c`, `stream_buffer.c`, `croutine.c` (turned off in
`fw/rtos/FreeRTOSConfig.h`), the heap implementations (everything is statically allocated),
and the other ports.

The application side lives outside this folder, so the kernel can be updated by copying a
newer release over it:

- `fw/rtos/FreeRTOSConfig.h`: the configuration (1 kHz tick from the core's CLINT, mtime at 1 MHz)
- `fw/rtos/string.h`, `fw/rtos/stdlib.h`, `fw/rtos/libc.c`: the few C library pieces the
  kernel calls (the firmware has no C library)
- `fw/rtos/regtest.S`: register test tasks
- `fw/rtos.c`: the tasks, the UART interrupt, the self-test
- build: `make -C fw` (rule `$(BUILD)/rtos.elf` in `fw/Makefile`), run: `make run PROG=rtos`

To update: copy the same files from the new tag, run `make run PROG=rtos`, and fix whatever
the new version's `FreeRTOSConfig.h` checks complain about. Check that `cmp` against the
release shows no difference, so local edits never creep in here.
