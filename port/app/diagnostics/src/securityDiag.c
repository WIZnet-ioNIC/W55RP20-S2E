/*
    securityDiag.c

    Test-only security diagnostics of the App (D-16 (A), F-05), see securityDiag.h.

    A low-priority task prints a report with printf and the prefix "[DIAG]" on
    the debug UART, independently of the DG flag: task states and stack high
    water marks, the FreeRTOS heap (used by mbedTLS since Q-09), the newlib heap
    (no user left), TLS memory records (SSL_Heap.c) and the timeout counters. The reset cause and the boot milestones
    are printed once at start.

    Only names, sizes, counters and register values are printed. Certificates,
    keys, passwords, PSK and TLS secrets must never be printed here.

    Timing impact (test build only):
    - uxTaskGetSystemState() suspends the scheduler while it scans every task
      stack for the high water mark. With the FreeRTOS SMP kernel the other
      core can't switch tasks either during that time (it waits for the task
      lock). The duration is measured and printed as sysstate_us (about 3.5 ms
      on the target, W55RP20-S2E at 200 MHz).
    - It waits for that lock with its interrupts disabled (a critical section,
      or the context switch an interrupt requests): the UART, SPI slave, W5500
      and timer interrupts of that core can be delayed by up to sysstate_us at
      every report (final review c6). The UART RX FIFO holds 32 bytes, about
      2.8 ms at 115200 bps, less than sysstate_us: received bytes can be lost
      already at 115200 bps when bytes arrive during the scan, SPI slave frames
      too. Use a long report period (SECURITY_DIAGNOSTICS_PERIOD_MS) for
      throughput and timing tests, a loss seen only with this build must be
      reproduced with the release image before it is counted (D-16).
    - printf() writes to the UART with busy waiting: about 11 us per character
      at 921600 bps, about 20 ms for a whole report (printed as report_us).
*/

#include "diagnostics/inc/securityDiag.h"

#if defined(W55_SECURITY_DIAGNOSTICS) && (W55_SECURITY_DIAGNOSTICS == 1)

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <malloc.h>

#include "port_common.h"
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"

#include "ConfigData.h"
#include "segcp.h"
#include "SSLInterface.h"

#ifndef W55_DIAG_REPORT_PERIOD_MS
#error "W55_DIAG_REPORT_PERIOD_MS is set from the CMake cache variable SECURITY_DIAGNOSTICS_PERIOD_MS"
#endif

#if (configUSE_TRACE_FACILITY != 1)
#error "uxTaskGetSystemState() needs configUSE_TRACE_FACILITY, see FreeRTOSConfig.h"
#endif

/* Lowest priority above the idle tasks: the report runs when a core has time left */
#define DIAG_TASK_PRIORITY          (tskIDLE_PRIORITY + 1)
/*  The stack depth of xTaskCreate() is given in words (StackType_t, 4 bytes on
    the RP2040), as all the stack sizes in App.c: 320 words are 1280 bytes.
    Static estimate (-fstack-usage) of the deepest path, a report line through
    the SDK printf to the UART: about 750 bytes, plus 84 bytes of context */
#define DIAG_TASK_STACK_WORDS       320
#define DIAG_MAX_TASKS              24
#define DIAG_MAX_MARKS              16
/* Waiting time of the report for the locks that guard the newlib allocator */
#define DIAG_ALLOC_LOCK_WAIT_MS     20
/*  Spin lock of the counters, the marks and the TLS records. A shared ('striped')
    lock is enough: it is held for a few stores only and nothing else is locked inside */
#define DIAG_SPIN_LOCK_NUM          PICO_SPINLOCK_ID_STRIPED_LAST
/* FreeRTOS heap_4 block of the given size: 8 bytes of header, rounded up to portBYTE_ALIGNMENT */
#define DIAG_HEAP4_BLOCK(size)      ((((size_t)(size) + 8u) + (portBYTE_ALIGNMENT - 1u)) & ~((size_t)portBYTE_ALIGNMENT - 1u))
/* Value which could not be measured */
#define DIAG_NA                     (-1)

#ifdef UART_PIO_DEBUG
void debug_uart_enable(void);   // uartHandler.c
#endif

extern char end;            // Start of the newlib heap (linker script)
extern char __StackLimit;   // Limit of the newlib heap used by the SDK _sbrk() (linker script)
void *_sbrk(int incr);      // pico_clib_interface/newlib_interface.c

typedef struct {
    const char *name;
    uint64_t time_us;
} diag_mark_t;

/* Heap state at one point, DIAG_NA: not measured */
typedef struct {
    int32_t rtos_free;      // FreeRTOS heap_4 free bytes
    int32_t newlib_used;    // newlib heap bytes in use (mallinfo uordblks)
    int32_t brk_used;       // Bytes the newlib heap took from _sbrk(), the newlib heap never shrinks
} diag_heap_t;

typedef struct {
    uint32_t hs_count;
    uint32_t hs_fail;
    int32_t hs_last_result;
    uint32_t hs_last_us;
    uint64_t hs_start_us;
    uint32_t hs_peak;           // Peak of the TLS bytes in use during the last handshake
    uint8_t hs_active;
    diag_heap_t hs_before;
    diag_heap_t hs_after;
    uint32_t init_count;
    uint32_t init_fail;
    diag_heap_t init_before;
    diag_heap_t init_after;
    uint32_t free_count;        // Sessions freed
    uint32_t free_empty;        // wiz_tls_deinit() calls without contexts
    uint8_t free_has_context;
    diag_heap_t free_before;
    diag_heap_t free_after;
    uint32_t mem_cur;           // TLS bytes in use (diag_tls_mem_update())
    uint32_t mem_peak;
} diag_tls_t;

static const char *const diag_counter_names[] = {
    "seg_lock_to",
    "tcp_send_to",
    "tcp_close_to",
    "connect_to",
    "dns_retry",
    "tls_alloc_fail",
    "segcp_lock_to",
    "session_lock_to",
};
_Static_assert(sizeof(diag_counter_names) / sizeof(diag_counter_names[0]) == DIAG_CNT_MAX, "diag_counter_names must match diag_counter_t");

// Shared, guarded by the spin lock
static diag_mark_t diag_marks[DIAG_MAX_MARKS];
static uint32_t diag_mark_count;
static uint32_t diag_mark_lost;
static bool diag_stdio_ready;
static uint32_t diag_counters[DIAG_CNT_MAX];
static diag_tls_t diag_tls;

// Used by start_task (once) and the report task only
static bool diag_initialized;
static size_t diag_own_heap;
static uint32_t diag_report_count;
static TaskStatus_t diag_task_status[DIAG_MAX_TASKS];
static uint8_t diag_task_order[DIAG_MAX_TASKS];
static diag_tls_t diag_tls_copy;
static char diag_line[256];

static inline uint32_t diag_lock(void) {
    return spin_lock_blocking(spin_lock_instance(DIAG_SPIN_LOCK_NUM));
}

static inline void diag_unlock(uint32_t save) {
    spin_unlock(spin_lock_instance(DIAG_SPIN_LOCK_NUM), save);
}

/**
    @brief The newlib allocator statistics.
    mallinfo() walks the lists of the newlib allocator without a lock: the SDK
    wrappers (__wrap_calloc, __wrap_free) use their own static malloc_mutex and
    the newlib lock is empty. Since Q-09 (Phase 7) nothing in the firmware uses
    the newlib heap (Mbed TLS allocates from the FreeRTOS heap), so the values
    stay 0; the locks are kept as before (every Mbed TLS call is made with the
    SEGCP lock or the session lock held). The lock order SEGCP -> session is
    kept. Called with the session lock held (TLS hooks), wait_ms must be 0.
    Check this again when a newlib heap user is added.
    @return 1: mi is valid / 0: the locks were busy, mallinfo() was not called
*/
static int diag_newlib_mallinfo(struct mallinfo *mi, uint32_t wait_ms) {
    int ret = 0;

    if (segcp_lock(pdMS_TO_TICKS(wait_ms))) {
        if (wiz_session_lock(pdMS_TO_TICKS(wait_ms))) {
            *mi = mallinfo();
            ret = 1;
            wiz_session_unlock();
        }
        segcp_unlock();
    }
    return ret;
}

// Called by the TLS hooks with the session lock held.
// brk_used is mallinfo arena (the bytes newlib took from _sbrk()): _sbrk(0) is not called after diag_init(), it writes
// the break without a lock and could lose the growth of the heap made by the other core.
static void diag_heap_snapshot(diag_heap_t *heap) {
    struct mallinfo mi;

    heap->rtos_free = (int32_t)xPortGetFreeHeapSize();
    if (diag_newlib_mallinfo(&mi, 0)) {
        heap->newlib_used = (int32_t)mi.uordblks;
        heap->brk_used = (int32_t)mi.arena;
    } else {
        heap->newlib_used = DIAG_NA;
        heap->brk_used = DIAG_NA;
    }
}

static void diag_print_mark(const char *name, uint64_t time_us) {
    printf("[DIAG] mark %s t_us=%llu\r\n", name, (unsigned long long)time_us);
}

static __noinline void diag_print_reset_cause(void) {
    uint32_t chip_reset = vreg_and_chip_reset_hw->chip_reset;
    uint32_t reason = watchdog_hw->reason;

    printf("[DIAG] reset chip_reset=0x%08lx had_por=%u had_run=%u had_psm_restart=%u wd_reason=0x%lx timer=%u force=%u "
           "wd_caused_reboot=%u wd_enable_caused_reboot=%u scratch4=0x%08lx\r\n",
           (unsigned long)chip_reset,
           (chip_reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_POR_BITS) ? 1u : 0u,
           (chip_reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_RUN_BITS) ? 1u : 0u,
           (chip_reset & VREG_AND_CHIP_RESET_CHIP_RESET_HAD_PSM_RESTART_BITS) ? 1u : 0u,
           (unsigned long)reason,
           (reason & WATCHDOG_REASON_TIMER_BITS) ? 1u : 0u,
           (reason & WATCHDOG_REASON_FORCE_BITS) ? 1u : 0u,
           watchdog_caused_reboot() ? 1u : 0u,
           watchdog_enable_caused_reboot() ? 1u : 0u,
           (unsigned long)watchdog_hw->scratch[4]);
}

static const char *diag_state_name(eTaskState state) {
    switch (state) {
    case eRunning:
        return "RUN";
    case eReady:
        return "RDY";
    case eBlocked:
        return "BLK";
    case eSuspended:
        return "SUS";
    case eDeleted:
        return "DEL";
    default:
        return "INV";
    }
}

static const char *diag_affinity_name(const TaskStatus_t *status) {
#if (configUSE_CORE_AFFINITY == 1) && (configNUMBER_OF_CORES > 1)
    switch (status->uxCoreAffinityMask & 0x3u) {
    case 0x1u:
        return "c0";
    case 0x2u:
        return "c1";
    case 0x3u:
        return "any";
    default:
        return "none";
    }
#else
    (void)status;
    return "-";
#endif
}

// A newlib value, "na" when it could not be measured
static const char *diag_fmt_value(char *buf, size_t size, int32_t value) {
    if (value == DIAG_NA) {
        return "na";
    }
    snprintf(buf, size, "%ld", (long)value);
    return buf;
}

// Bytes taken (+) or released (-) between two newlib values, "na" when one could not be measured
static const char *diag_fmt_delta(char *buf, size_t size, int32_t before, int32_t after) {
    if ((before == DIAG_NA) || (after == DIAG_NA)) {
        return "na";
    }
    snprintf(buf, size, "%+ld", (long)(after - before));
    return buf;
}

static __noinline void diag_report_tasks(void) {
    UBaseType_t total;
    UBaseType_t count;
    UBaseType_t i;
    UBaseType_t j;
    uint32_t start_us;
    uint32_t sysstate_us;
    uint8_t index;

    total = uxTaskGetNumberOfTasks();
    start_us = time_us_32();
    // The scheduler is suspended while all the task stacks are scanned
    count = uxTaskGetSystemState(diag_task_status, DIAG_MAX_TASKS, NULL);
    sysstate_us = time_us_32() - start_us;

    printf("[DIAG] tasks=%lu listed=%lu sysstate_us=%lu\r\n", (unsigned long)total, (unsigned long)count, (unsigned long)sysstate_us);
    if (count == 0) {
        printf("[DIAG] task list skipped, more than %d tasks\r\n", DIAG_MAX_TASKS);
        return;
    }

    // Creation order
    for (i = 0; i < count; i++) {
        index = (uint8_t)i;
        for (j = i; (j > 0) && (diag_task_status[diag_task_order[j - 1]].xTaskNumber > diag_task_status[index].xTaskNumber); j--) {
            diag_task_order[j] = diag_task_order[j - 1];
        }
        diag_task_order[j] = index;
    }

    // hwm: the stack never used since the task was created, in words (StackType_t) and in bytes
    printf("[DIAG] task  num name             pri base state aff  hwm_words hwm_bytes\r\n");
    for (i = 0; i < count; i++) {
        const TaskStatus_t *status = &diag_task_status[diag_task_order[i]];

        printf("[DIAG] task %4lu %-16.*s %3lu %4lu %-5s %-4s %9u %9lu\r\n",
               (unsigned long)status->xTaskNumber,
               (int)(configMAX_TASK_NAME_LEN - 1), status->pcTaskName,
               (unsigned long)status->uxCurrentPriority,
               (unsigned long)status->uxBasePriority,
               diag_state_name(status->eCurrentState),
               diag_affinity_name(status),
               (unsigned)status->usStackHighWaterMark,
               (unsigned long)status->usStackHighWaterMark * (unsigned long)sizeof(StackType_t));
    }
}

static __noinline void diag_report_heaps(void) {
    HeapStats_t stats;
    struct mallinfo mi;

    vPortGetHeapStats(&stats);
    printf("[DIAG] rtos_heap total=%u free=%u min_ever_free=%u largest=%u smallest=%u free_blocks=%u allocs=%u frees=%u\r\n",
           (unsigned)configTOTAL_HEAP_SIZE,
           (unsigned)stats.xAvailableHeapSpaceInBytes,
           (unsigned)stats.xMinimumEverFreeBytesRemaining,
           (unsigned)stats.xSizeOfLargestFreeBlockInBytes,
           (unsigned)stats.xSizeOfSmallestFreeBlockInBytes,
           (unsigned)stats.xNumberOfFreeBlocks,
           (unsigned)stats.xNumberOfSuccessfulAllocations,
           (unsigned)stats.xNumberOfSuccessfulFrees);

    // brk_used: mallinfo arena (taken from _sbrk(), see diag_heap_snapshot()), brk_left: never taken by the newlib heap,
    // free: free inside the taken part (mallinfo fordblks)
    if (diag_newlib_mallinfo(&mi, DIAG_ALLOC_LOCK_WAIT_MS)) {
        printf("[DIAG] newlib_heap start=0x%08lx limit=0x%08lx size=%lu brk_used=%u brk_left=%lu arena=%u in_use=%u free=%u\r\n",
               (unsigned long)(uintptr_t)&end, (unsigned long)(uintptr_t)&__StackLimit,
               (unsigned long)(&__StackLimit - &end), (unsigned)mi.arena, (unsigned long)(&__StackLimit - &end) - (unsigned long)mi.arena,
               (unsigned)mi.arena, (unsigned)mi.uordblks, (unsigned)mi.fordblks);
    } else {
        printf("[DIAG] newlib_heap start=0x%08lx limit=0x%08lx size=%lu brk_used=na brk_left=na arena=na in_use=na free=na (locks busy)\r\n",
               (unsigned long)(uintptr_t)&end, (unsigned long)(uintptr_t)&__StackLimit,
               (unsigned long)(&__StackLimit - &end));
    }
}

static __noinline void diag_report_tls(void) {
    char buf[6][12];
    uint32_t save;
    uint32_t alloc_fail;

    save = diag_lock();
    diag_tls_copy = diag_tls;
    alloc_fail = diag_counters[DIAG_CNT_TLS_ALLOC_FAIL];
    diag_unlock(save);

    // rtos: FreeRTOS heap free bytes, newlib: newlib heap bytes in use, brk: newlib heap bytes taken from _sbrk()
    printf("[DIAG] tls_handshake count=%lu fail=%lu last_result=%ld last_us=%lu rtos_free=%ld->%ld newlib_used=%s->%s brk_used=%s->%s tls_peak=%lu\r\n",
           (unsigned long)diag_tls_copy.hs_count, (unsigned long)diag_tls_copy.hs_fail,
           (long)diag_tls_copy.hs_last_result, (unsigned long)diag_tls_copy.hs_last_us,
           (long)diag_tls_copy.hs_before.rtos_free, (long)diag_tls_copy.hs_after.rtos_free,
           diag_fmt_value(buf[0], sizeof(buf[0]), diag_tls_copy.hs_before.newlib_used),
           diag_fmt_value(buf[1], sizeof(buf[1]), diag_tls_copy.hs_after.newlib_used),
           diag_fmt_value(buf[4], sizeof(buf[4]), diag_tls_copy.hs_before.brk_used),
           diag_fmt_value(buf[5], sizeof(buf[5]), diag_tls_copy.hs_after.brk_used),
           (unsigned long)diag_tls_copy.hs_peak);

    // Deltas of the last init / free: bytes taken (+) or released (-)
    printf("[DIAG] tls_session init=%lu init_fail=%lu init_rtos=%+ld init_newlib=%s free=%lu free_empty=%lu free_rtos=%+ld free_newlib=%s\r\n",
           (unsigned long)diag_tls_copy.init_count, (unsigned long)diag_tls_copy.init_fail,
           (long)(diag_tls_copy.init_before.rtos_free - diag_tls_copy.init_after.rtos_free),
           diag_fmt_delta(buf[2], sizeof(buf[2]), diag_tls_copy.init_before.newlib_used, diag_tls_copy.init_after.newlib_used),
           (unsigned long)diag_tls_copy.free_count, (unsigned long)diag_tls_copy.free_empty,
           (long)(diag_tls_copy.free_before.rtos_free - diag_tls_copy.free_after.rtos_free),
           diag_fmt_delta(buf[3], sizeof(buf[3]), diag_tls_copy.free_before.newlib_used, diag_tls_copy.free_after.newlib_used));

    printf("[DIAG] tls_mem in_use=%lu peak=%lu alloc_fail=%lu\r\n",
           (unsigned long)diag_tls_copy.mem_cur, (unsigned long)diag_tls_copy.mem_peak, (unsigned long)alloc_fail);
}

static __noinline void diag_report_counters(void) {
    uint32_t values[DIAG_CNT_MAX];
    uint32_t save;
    size_t len;
    int i;

    save = diag_lock();
    for (i = 0; i < DIAG_CNT_MAX; i++) {
        values[i] = diag_counters[i];
    }
    diag_unlock(save);

    len = (size_t)snprintf(diag_line, sizeof(diag_line), "[DIAG] cnt");
    for (i = 0; (i < DIAG_CNT_MAX) && (len < sizeof(diag_line)); i++) {
        len += (size_t)snprintf(&diag_line[len], sizeof(diag_line) - len, " %s=%lu", diag_counter_names[i], (unsigned long)values[i]);
    }
    printf("%s\r\n", diag_line);    // One printf call: the line is not mixed with other output
}

// Each part has its own frame (noinline), the stack of the report task holds only one of them at a time
static void diag_report(void) {
    uint32_t start_us = time_us_32();
    UBaseType_t hwm;

    diag_report_count++;
    printf("[DIAG] ==== report %lu uptime_ms=%lu\r\n", (unsigned long)diag_report_count, (unsigned long)(time_us_64() / 1000u));
    diag_report_tasks();
    diag_report_heaps();
    diag_report_tls();
    diag_report_counters();

    hwm = uxTaskGetStackHighWaterMark(NULL);
    printf("[DIAG] self stack_hwm=%luw/%luB stack=%uw/%uB rtos_heap_cost=%u report_us=%lu\r\n",
           (unsigned long)hwm, (unsigned long)hwm * (unsigned long)sizeof(StackType_t),
           (unsigned)DIAG_TASK_STACK_WORDS, (unsigned)(DIAG_TASK_STACK_WORDS * sizeof(StackType_t)),
           (unsigned)diag_own_heap, (unsigned long)(time_us_32() - start_us));
}

static void diag_task(void *argument) {
    TickType_t last_wake = xTaskGetTickCount();

    (void)argument;
    while (1) {
        diag_report();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(W55_DIAG_REPORT_PERIOD_MS));
    }
}

void diag_init(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint32_t save;
    uint32_t count;
    uint32_t lost;
    uint32_t i;

    if (diag_initialized) {
        return;
    }
    diag_initialized = true;

    // load_DevConfig_from_storage() starts the debug UART only when the DG flag is set
    if (!dev_config->serial_common.serial_debug_en) {
#ifdef UART_PIO_DEBUG
        debug_uart_enable();
#else
        stdio_init_all();
#endif
    }
    // The first _sbrk() call sets the start of the heap: done here while no other task uses the allocator
    (void)_sbrk(0);

    printf("[DIAG] security diagnostics ON (test build, not for release) period_ms=%u\r\n", (unsigned)W55_DIAG_REPORT_PERIOD_MS);
    diag_print_reset_cause();

    // The marks recorded before are printed now, the later ones by diag_mark()
    save = diag_lock();
    diag_stdio_ready = true;
    count = diag_mark_count;
    lost = diag_mark_lost;
    diag_unlock(save);
    for (i = 0; i < count; i++) {
        diag_print_mark(diag_marks[i].name, diag_marks[i].time_us);
    }
    if (lost > 0) {
        printf("[DIAG] marks lost=%lu\r\n", (unsigned long)lost);
    }
}

void diag_task_create(void) {
    if (xTaskCreate(diag_task, "DIAG_Task", DIAG_TASK_STACK_WORDS, NULL, DIAG_TASK_PRIORITY, NULL) != pdPASS) {
        printf("[DIAG] report task not created\r\n");
        return;
    }
    // Stack and TCB (StaticTask_t has the size of the TCB), each one a heap_4 block
    diag_own_heap = DIAG_HEAP4_BLOCK(DIAG_TASK_STACK_WORDS * sizeof(StackType_t)) + DIAG_HEAP4_BLOCK(sizeof(StaticTask_t));
    printf("[DIAG] report task prio=%u stack=%uw/%uB rtos_heap_cost=%u\r\n", (unsigned)DIAG_TASK_PRIORITY,
           (unsigned)DIAG_TASK_STACK_WORDS, (unsigned)(DIAG_TASK_STACK_WORDS * sizeof(StackType_t)), (unsigned)diag_own_heap);
}

void diag_mark(const char *name) {
    uint64_t now = time_us_64();
    uint32_t save;
    bool print;

    save = diag_lock();
    if (diag_mark_count < DIAG_MAX_MARKS) {
        diag_marks[diag_mark_count].name = name;
        diag_marks[diag_mark_count].time_us = now;
        diag_mark_count++;
    } else {
        diag_mark_lost++;
    }
    print = diag_stdio_ready;
    diag_unlock(save);

    if (print) {
        diag_print_mark(name, now);
    }
}

void diag_count(diag_counter_t id) {
    uint32_t save;

    if ((unsigned)id >= (unsigned)DIAG_CNT_MAX) {
        return;
    }
    save = diag_lock();
    diag_counters[id]++;
    diag_unlock(save);
}

void diag_tls_session_init_begin(void) {
    diag_heap_t heap;
    uint32_t save;

    diag_heap_snapshot(&heap);
    save = diag_lock();
    diag_tls.init_before = heap;
    diag_unlock(save);
}

// result: return value of tls_context_init(), 1 on success
void diag_tls_session_init_end(int result) {
    diag_heap_t heap;
    uint32_t save;

    diag_heap_snapshot(&heap);
    save = diag_lock();
    diag_tls.init_count++;
    if (result <= 0) {
        diag_tls.init_fail++;
    }
    diag_tls.init_after = heap;
    diag_unlock(save);
}

// has_context: the contexts exist (wiz_tls_deinit() can be called several times)
void diag_tls_session_free_begin(int has_context) {
    diag_heap_t heap;
    uint32_t save;

    if (!has_context) {
        save = diag_lock();
        diag_tls.free_has_context = 0;
        diag_tls.free_empty++;
        diag_unlock(save);
        return;
    }

    diag_heap_snapshot(&heap);
    save = diag_lock();
    diag_tls.free_has_context = 1;
    diag_tls.free_before = heap;
    diag_unlock(save);
}

void diag_tls_session_free_end(void) {
    diag_heap_t heap;
    uint32_t save;
    uint8_t has_context;

    save = diag_lock();
    has_context = diag_tls.free_has_context;
    diag_unlock(save);
    if (!has_context) {
        return;
    }

    diag_heap_snapshot(&heap);
    save = diag_lock();
    diag_tls.free_count++;
    diag_tls.free_after = heap;
    diag_unlock(save);
}

void diag_tls_handshake_begin(void) {
    diag_heap_t heap;
    uint32_t save;
    uint64_t now;

    diag_heap_snapshot(&heap);
    now = time_us_64();
    save = diag_lock();
    diag_tls.hs_before = heap;
    diag_tls.hs_peak = diag_tls.mem_cur;
    diag_tls.hs_active = 1;
    diag_tls.hs_start_us = now;
    diag_unlock(save);
}

// result: return value of tls_connect(), 0 on success
void diag_tls_handshake_end(int result) {
    diag_heap_t heap;
    uint32_t save;
    uint64_t now;

    now = time_us_64();
    diag_heap_snapshot(&heap);
    save = diag_lock();
    diag_tls.hs_count++;
    if (result != 0) {
        diag_tls.hs_fail++;
    }
    diag_tls.hs_last_result = (int32_t)result;
    diag_tls.hs_last_us = (uint32_t)(now - diag_tls.hs_start_us);
    diag_tls.hs_after = heap;
    diag_tls.hs_active = 0;
    diag_unlock(save);
}

void diag_tls_mem_update(size_t in_use) {
    uint32_t save;

    save = diag_lock();
    diag_tls.mem_cur = (uint32_t)in_use;
    if (diag_tls.mem_cur > diag_tls.mem_peak) {
        diag_tls.mem_peak = diag_tls.mem_cur;
    }
    if (diag_tls.hs_active && (diag_tls.mem_cur > diag_tls.hs_peak)) {
        diag_tls.hs_peak = diag_tls.mem_cur;
    }
    diag_unlock(save);
}

void diag_tls_alloc_failed(void) {
    diag_count(DIAG_CNT_TLS_ALLOC_FAIL);
}

#endif /* W55_SECURITY_DIAGNOSTICS */
