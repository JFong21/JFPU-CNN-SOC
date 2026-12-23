// FreeRTOS configuration for jfpu_riscv on the CNN SoC (fw/rtos.c, docs/learn/33-freertos.md).
//
// The kernel is the unmodified FreeRTOS-Kernel V11.3.3 in fw/freertos/ with its GCC/RISC-V
// port and the RV32I_CLINT_no_extensions chip header: the core's CLINT timer (rv32i_timer at
// 0x1F00_0000) is the tick, ecall is the yield, and every trap goes through the port's
// freertos_risc_v_trap_handler (mtvec, direct mode).
#pragma once
#include <stdint.h>

// ---- the tick -------------------------------------------------------------------------
// The port computes the tick's step in mtimecmp as configCPU_CLOCK_HZ / configTICK_RATE_HZ, so
// "CPU clock" here means the rate mtime counts at, not the core clock. The SoC divides its
// clock down to 1 MHz for mtime (TIMER_DIV = CLK_HZ / 1e6), so this is 1 MHz whatever CLK_MHZ is.
#define configCPU_CLOCK_HZ                       1000000u
#define configTICK_RATE_HZ                       1000u      // 1 ms tick (100k core cycles)
#define configMTIME_BASE_ADDRESS                 0x1F00BFF8u
#define configMTIMECMP_BASE_ADDRESS              0x1F004000u

// ---- scheduling ------------------------------------------------------------------------
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1          // equal priorities share the CPU tick by tick
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  0          // the core has no clz instruction
#define configUSE_TICKLESS_IDLE                  0
#define configMAX_PRIORITIES                     5
#define configMINIMAL_STACK_SIZE                 128        // words (the idle task's stack)
#define configMAX_TASK_NAME_LEN                  8
#define configTICK_TYPE_WIDTH_IN_BITS            TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD                  1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES    1
#define configQUEUE_REGISTRY_SIZE                0
#define configENABLE_BACKWARD_COMPATIBILITY      0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS  0
#define configUSE_MINI_LIST_ITEM                 1
#define configSTACK_DEPTH_TYPE                   uint32_t
#define configUSE_NEWLIB_REENTRANT               0

// ---- memory: everything static, no heap ------------------------------------------------
// Every task, stack, queue and mutex is a static array in fw/rtos.c, so the linker map shows
// exactly where the 32 KiB goes and nothing can fail at run time for lack of heap.
#define configSUPPORT_STATIC_ALLOCATION          1
#define configSUPPORT_DYNAMIC_ALLOCATION         0
#define configKERNEL_PROVIDED_STATIC_MEMORY      1          // the kernel owns the idle task's stack

// ---- what is built in ------------------------------------------------------------------
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            0
#define configUSE_TIMERS                         0
#define configUSE_EVENT_GROUPS                   0
#define configUSE_STREAM_BUFFERS                 0
#define configUSE_CO_ROUTINES                    0
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configUSE_MALLOC_FAILED_HOOK             0
#define configUSE_DAEMON_TASK_STARTUP_HOOK       0
#define configCHECK_FOR_STACK_OVERFLOW           2          // checked at every switch-out
#define configUSE_TRACE_FACILITY                 1          // uxTaskGetSystemState for the stats
#define configUSE_STATS_FORMATTING_FUNCTIONS     0

// per-task CPU time, counted in mtime's microseconds (wraps after 71 minutes)
#define configGENERATE_RUN_TIME_STATS            1
#define configRUN_TIME_COUNTER_TYPE              uint32_t
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() ((void)0)
#define portGET_RUN_TIME_COUNTER_VALUE()         (*(volatile uint32_t *)0x1F00BFF8u)

#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskDelayUntil                  1
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_vTaskPrioritySet                 0
#define INCLUDE_vTaskDelete                      0
#define INCLUDE_xTaskGetIdleTaskHandle           1

// ---- interrupts -------------------------------------------------------------------------
// All interrupts on this core are one level (mstatus.MIE), so these are unused, but the
// kernel's headers want them defined.
#define configKERNEL_INTERRUPT_PRIORITY          0
#define configMAX_SYSCALL_INTERRUPT_PRIORITY     0

// ---- hooks into fw/rtos.c --------------------------------------------------------------
// configASSERT: report where, end a simulation as a failure, stop.
void rtos_assert_failed(const char *file, int line);
#define configASSERT(x) do { if (!(x)) rtos_assert_failed(__FILE__, __LINE__); } while (0)

// Count context switches and, for the tasks that never block, how often the tick took the CPU
// from them (fw/rtos.c). pxCurrentTCB is the kernel's own variable, visible where these expand.
void rtos_switched_in(void *tcb);
void rtos_switched_out(void *tcb);
#define traceTASK_SWITCHED_IN()  rtos_switched_in((void *)pxCurrentTCB)
#define traceTASK_SWITCHED_OUT() rtos_switched_out((void *)pxCurrentTCB)
