/*
    FreeRTOS V202111.00
    Copyright (C) 2020 Amazon.com, Inc. or its affiliates.  All Rights Reserved.

    Permission is hereby granted, free of charge, to any person obtaining a copy of
    this software and associated documentation files (the "Software"), to deal in
    the Software without restriction, including without limitation the rights to
    use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of
    the Software, and to permit persons to whom the Software is furnished to do so,
    subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS
    FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR
    COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
    IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
    CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

    http://www.FreeRTOS.org
    http://aws.amazon.com/freertos

    1 tab == 4 spaces!
*/

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/*  -----------------------------------------------------------
    Application specific definitions.

    These definitions should be adjusted for your particular hardware and
    application requirements.

    THESE PARAMETERS ARE DESCRIBED WITHIN THE 'CONFIGURATION' SECTION OF THE
    FreeRTOS API DOCUMENTATION AVAILABLE ON THE FreeRTOS.org WEB SITE.

    See http://www.freertos.org/a00110.html
    ----------------------------------------------------------*/

/* Scheduler Related */
#define configUSE_PREEMPTION                    1
#define configUSE_TICKLESS_IDLE                 0
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )
/*  Q-10 B (T-0803): The priorities of App.c (8 .. 65) are kept and are now effective. With 32 levels every task
    at 32 or above ran at 31 (the kernel clamps silently, configASSERT is empty in Release): START, SPI, ETH, the
    SEGCP tasks, SEG_Timer, SEG_U2E, SEG_Recv, the timer service and the SDK flash lockout task shared one level.
    66 levels: the order of App.c applies, the timer service and the flash lockout task (configMAX_PRIORITIES - 1)
    are at 65 with START. Cost: 20 bytes of ready list per level (+680 bytes of .bss). App.c checks the values. */
#define configMAX_PRIORITIES                    66
/*  The SMP kernel needs the generic task selection (no 32-level bitmap), the default: stated explicitly */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configMINIMAL_STACK_SIZE                ( configSTACK_DEPTH_TYPE ) 128
#define configUSE_16_BIT_TICKS                  0

#define configIDLE_SHOULD_YIELD                 1

/* Synchronization Related */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_APPLICATION_TASK_TAG          0
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_QUEUE_SETS                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_NEWLIB_REENTRANT              0
// todo need this for lwip FreeRTOS sys_arch to compile
#define configENABLE_BACKWARD_COMPATIBILITY     1
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 5

/* System */
#define configSTACK_DEPTH_TYPE                  uint16_t
#define configMESSAGE_BUFFER_LENGTH_TYPE        size_t

/* Memory allocation related definitions. */
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
/*  The FreeRTOS heap (ucHeap in .bss) holds the task stacks, the TLS contexts, the update buffers and, since
    Q-09 (Phase 7), every allocation of Mbed TLS within its budget (SSL_Heap.c: about 80 KB of heap_4 blocks, the
    unsplit remainders not counted; 20 KB left to the other users, exactly except the credit of SSL_Heap.c: up to one
    block and 16 bytes per credited block below it). The newlib heap (end of .bss to __StackLimit, 0x20040000) has no user left,
    about 4.6 KB of it remain (2 KB of them the .heap the SDK reserves, PICO_HEAP_SIZE; 2.8 KB in the diagnostics build).
    History (App_linker): 96 KB, then 112 KB for the larger stacks of Mbed TLS 4.1.2 (newlib heap 98,432
    bytes, used by Mbed TLS), then 204 KB: the 92 KB moved from the newlib heap.
    Estimated peak demand: about 107 KB without TLS (SPI + web + MQTTS during a SEGCP firmware update) plus
    about 68 KB of a TLS 1.3 ffdhe8192 session (64.8 KB requested, measured with this configuration on a
    64-bit PC, plus the block overhead), about 175 KB of 204 KB. 51.1 KB requested with TLS 1.3 + RSA client
    authentication. An allocation failure of TLS fails only that session (D-15 A), the other users check
    NULL. To be confirmed on the hardware (diagnostics build: rtos_heap min_ever_free; tls_mem peak is the TLS share
    without the unsplit remainders of heap_4). */
#if defined(W55_SECURITY_DIAGNOSTICS) && (W55_SECURITY_DIAGNOSTICS == 1)
/*  The test-only diagnostics build has about 2.9 KB more static data. With the ready lists of Q-10 B (+680 bytes)
    the full heap no longer fits besides the 2 KB .heap of the SDK, this build has 1 KB less: add 1,024 bytes to the
    rtos_heap free values it reports to compare them with the product image (and its own cost, rtos_heap_cost). */
#define configTOTAL_HEAP_SIZE                   (203*1024)
#else
#define configTOTAL_HEAP_SIZE                   (204*1024)
#endif
#define configAPPLICATION_ALLOCATED_HEAP        0

/* Hook function related definitions. */
#define configCHECK_FOR_STACK_OVERFLOW          1
#define configUSE_MALLOC_FAILED_HOOK            0
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

/* Run time and task stats gathering related definitions. */
#define configGENERATE_RUN_TIME_STATS           0
#if defined(W55_SECURITY_DIAGNOSTICS) && (W55_SECURITY_DIAGNOSTICS == 1)
/*  D-16, F-05: uxTaskGetSystemState() for the test-only diagnostics build
    (port/app/diagnostics). It adds a few bytes to every TCB, queue and timer. */
#define configUSE_TRACE_FACILITY                1
#else
#define configUSE_TRACE_FACILITY                0
#endif
#define configUSE_STATS_FORMATTING_FUNCTIONS    0

/* Co-routine related definitions. */
#define configUSE_CO_ROUTINES                   0
#define configMAX_CO_ROUTINE_PRIORITIES         1

/* Software timer related definitions. */
#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               ( configMAX_PRIORITIES - 1 )
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            1024

/* Interrupt nesting behaviour configuration. */
/*
    #define configKERNEL_INTERRUPT_PRIORITY         [dependent of processor]
    #define configMAX_SYSCALL_INTERRUPT_PRIORITY    [dependent on processor and application]
    #define configMAX_API_CALL_INTERRUPT_PRIORITY   [dependent on processor and application]
*/
#define configKERNEL_INTERRUPT_PRIORITY         ( 3 << (8 - __NVIC_PRIO_BITS) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    ( 1 << (8 - __NVIC_PRIO_BITS) )


#if FREE_RTOS_KERNEL_SMP // set by the RP2040 SMP port of FreeRTOS
/* SMP port only */
#define configNUM_CORES                         2
#define configNUMBER_OF_CORES                   configNUM_CORES
#define configTICK_CORE                         0
#define configRUN_MULTIPLE_PRIORITIES           1
#define configUSE_CORE_AFFINITY                 1
#define configUSE_MINIMAL_IDLE_HOOK             0
#define configUSE_PASSIVE_IDLE_HOOK             1
#endif

#define configUSE_TIME_SLICING 1


/* RP2040 specific */
#define configSUPPORT_PICO_SYNC_INTEROP         1
#define configSUPPORT_PICO_TIME_INTEROP         1

#include <assert.h>
/* Define to trap errors during development. */
#define configASSERT(x)                         assert(x)

/*  Set the following definitions to 1 to include the API function, or zero
    to exclude the API function. */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xResumeFromISR                  1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTimerPendFunctionCall          1
#define INCLUDE_xTaskAbortDelay                 1
#define INCLUDE_xTaskGetHandle                  1
#define INCLUDE_xTaskResumeFromISR              1
#define INCLUDE_xQueueGetMutexHolder            1

/* A header file that defines trace macro can be included here. */

#endif /* FREERTOS_CONFIG_H */

