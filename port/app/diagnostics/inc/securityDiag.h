/*
    securityDiag.h

    Test-only security diagnostics of the App (D-16 (A), F-05).

    Built only with the CMake option ENABLE_SECURITY_DIAGNOSTICS=ON, which
    defines W55_SECURITY_DIAGNOSTICS=1 and W55_DIAG_REPORT_PERIOD_MS for the
    App images. Release images are built with the option OFF: then every hook
    below is an empty macro, its arguments are not evaluated, and no
    diagnostics code or string is linked.

    Include this header as "diagnostics/inc/securityDiag.h" (relative to
    port/app), it must not pull in the mbedTLS headers (see App.c).
*/

#ifndef _SECURITY_DIAG_H_
#define _SECURITY_DIAG_H_

#include <stddef.h>

/* Generic timeout / lock wait counters, incremented by diag_count() */
typedef enum {
    DIAG_CNT_SEG_LOCK_TIMEOUT = 0,  // seg_critical_sem could not be taken in time
    DIAG_CNT_TCP_SEND_TIMEOUT,      // TCP send gave up
    DIAG_CNT_TCP_CLOSE_TIMEOUT,     // TCP disconnect / close gave up
    DIAG_CNT_CONNECT_TIMEOUT,       // TCP / TLS connect gave up
    DIAG_CNT_DNS_RETRY,             // DNS query repeated
    DIAG_CNT_TLS_ALLOC_FAIL,        // TLS memory allocation failed (diag_tls_alloc_failed())
    DIAG_CNT_SEGCP_LOCK_TIMEOUT,    // SEGCP lock could not be taken in time
    DIAG_CNT_SESSION_LOCK_TIMEOUT,  // TLS / MQTT session lock could not be taken in time
    DIAG_CNT_MAX
} diag_counter_t;

#if defined(W55_SECURITY_DIAGNOSTICS) && (W55_SECURITY_DIAGNOSTICS == 1)

/*  Boot: call once after load_DevConfig_from_storage(). Makes sure the debug
    UART is up even when the DG flag is off, prints the reset cause and the
    milestones recorded before. */
void diag_init(void);
/* Boot: create the low-priority report task, after all other tasks */
void diag_task_create(void);
/*  Record a milestone, printed with the time since boot in us. The SDK runtime
    init of the App resets the timer, so the time of Boot is not included.
    name must be a string literal */
void diag_mark(const char *name);
/* Increment a counter, can be called from tasks and ISRs */
void diag_count(diag_counter_t id);

/*  TLS (SSLInterface.c), called with the session lock held. The heap is
    recorded before and after each step. */
void diag_tls_session_init_begin(void);
void diag_tls_session_init_end(int result);
void diag_tls_session_free_begin(int has_context);
void diag_tls_session_free_end(void);
void diag_tls_handshake_begin(void);
void diag_tls_handshake_end(int result);
/*  TLS allocator (SSL_Heap.c, Q-09): bytes currently allocated by TLS, and one
    refused or failed allocation. Task context. */
void diag_tls_mem_update(size_t in_use);
void diag_tls_alloc_failed(void);

#else

#define diag_init()                             ((void)0)
#define diag_task_create()                      ((void)0)
#define diag_mark(name)                         ((void)0)
#define diag_count(id)                          ((void)0)
#define diag_tls_session_init_begin()           ((void)0)
#define diag_tls_session_init_end(result)       ((void)0)
#define diag_tls_session_free_begin(has_context) ((void)0)
#define diag_tls_session_free_end()             ((void)0)
#define diag_tls_handshake_begin()              ((void)0)
#define diag_tls_handshake_end(result)          ((void)0)
#define diag_tls_mem_update(in_use)             ((void)0)
#define diag_tls_alloc_failed()                 ((void)0)

#endif /* W55_SECURITY_DIAGNOSTICS */

#endif /* _SECURITY_DIAG_H_ */
