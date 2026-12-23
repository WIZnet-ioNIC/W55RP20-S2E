/*
    file: SSL_Heap.c
    description: the allocator of Mbed TLS / TF-PSA-Crypto (Q-09, D-15 A)

    Mbed TLS allocates from the FreeRTOS heap (heap_4), shared with the task stacks, the update buffers, the flash
    work buffer and the save of the settings. The memory of a session depends on the peer (e.g. the length of the
    certificate chain it sends, kept for the session by MBEDTLS_SSL_KEEP_PEER_CERTIFICATE), so Mbed TLS gets a
    budget and can't take the memory the other functions need:
    - at most WIZ_TLS_HEAP_LIMIT bytes of heap_4 blocks as heap_4 computes them for the requests (the largest
      measured session, TLS 1.3 ffdhe8192, requests 64.7 KB). A remainder of at most 16 bytes per block that heap_4
      doesn't split off is not counted: the real use can be that much higher, it is not an exact limit, and
    - WIZ_TLS_HEAP_RESERVE bytes of the FreeRTOS heap always left free for the other users (a firmware update, the
      flash work buffer and the flash lockout task, the save of the settings). This check is exact, except for the
      next allocation of Mbed TLS after a free of a block at least as large (the credit below): it is not checked,
      the free heap can end up below the reserve by that block (another user took the freed memory meanwhile) and by
      the remainder of at most 16 bytes heap_4 doesn't split off. The budget never grows by a credit.
    A refused allocation returns NULL: Mbed TLS fails that call with an allocation error and only that session or
    certificate check fails, the device keeps working (D-15 A). Nothing halts or reboots.
*/

#include <stdint.h>
#include <string.h>

#include "port_common.h"     // The FreeRTOS heap and the critical sections

#include "SSL_Heap.h"
#include "diagnostics/inc/securityDiag.h"   // Test-only, every hook is empty unless ENABLE_SECURITY_DIAGNOSTICS

// The size counted for the block is kept in front of it. 8 bytes keep the alignment of heap_4 (portBYTE_ALIGNMENT).
#define WIZ_TLS_HEAP_HDR        8

/*  heap_4 (RP2040 port) adds its block header (xHeapStructSize, 8 bytes) and rounds the block to portBYTE_ALIGNMENT
    (8 bytes): The budget counts the block as heap_4 computes it for the request. A remainder of at most
    heapMINIMUM_BLOCK_SIZE (16 bytes) that heap_4 doesn't split off is not counted, the reserve check leaves room for it. */
#define WIZ_TLS_HEAP4_HDR       8
#define WIZ_TLS_HEAP4_ALIGN     8
#define WIZ_TLS_HEAP4_SLACK     16
#define WIZ_TLS_HEAP_EXTRA      (WIZ_TLS_HEAP_HDR + WIZ_TLS_HEAP4_HDR + (WIZ_TLS_HEAP4_ALIGN - 1))

static size_t tls_heap_used;    // Bytes of heap_4 blocks (as computed for the requests) taken by Mbed TLS

/*  Final review c1: every reseed of the PSA random generator frees the SHA-256 context of the entropy accumulator and
    allocates it again at once (TF-PSA-Crypto entropy.c). A refused allocation there leaves the accumulator without its
    context (it is still marked as started) and the next reseed writes through a NULL pointer: the device halts instead
    of failing the session (D-15 A). The size of the block given back last is a credit: the next allocation of Mbed TLS
    (no other allocation of it in between, at any later time) is not checked against the reserve when it is not larger.
    The free heap ends up at most that block (another user took the freed memory meanwhile) plus the unsplit heap_4
    remainder (at most 16 bytes per credited block) below the value before that free; the budget still applies. */
static size_t tls_heap_credit;

size_t wiz_tls_heap_used(void) {
    return tls_heap_used;
}

void *wiz_tls_calloc(size_t n, size_t size) {
    size_t bytes;
    size_t block;
    uint8_t *p = NULL;
    int ok;
    int credit;

    // As pvPortCalloc() before: no block of 0 bytes
    if ((n == 0) || (size == 0)) {
        return NULL;
    }
    if (size > ((SIZE_MAX - WIZ_TLS_HEAP_EXTRA) / n)) {
        diag_tls_alloc_failed();
        return NULL;
    }
    bytes = n * size;
    block = (bytes + WIZ_TLS_HEAP_EXTRA) & ~(size_t)(WIZ_TLS_HEAP4_ALIGN - 1);

    // The budget is taken before the allocation, given back when it fails. Any allocation ends the credit.
    taskENTER_CRITICAL();
    ok = (block <= WIZ_TLS_HEAP_LIMIT) && (tls_heap_used <= (WIZ_TLS_HEAP_LIMIT - block));
    if (ok) {
        tls_heap_used += block;
    }
    credit = (block <= tls_heap_credit);
    tls_heap_credit = 0;
    taskEXIT_CRITICAL();

    if (ok && (credit || (xPortGetFreeHeapSize() >= (block + WIZ_TLS_HEAP4_SLACK + WIZ_TLS_HEAP_RESERVE)))) {
        p = pvPortMalloc(bytes + WIZ_TLS_HEAP_HDR);
    }
    if (p == NULL) {
        if (ok) {
            taskENTER_CRITICAL();
            tls_heap_used -= block;
            taskEXIT_CRITICAL();
        }
        diag_tls_alloc_failed();
        return NULL;
    }
    memcpy(p, &block, sizeof(block));
    memset(p + WIZ_TLS_HEAP_HDR, 0x00, bytes);
    diag_tls_mem_update(tls_heap_used);
    return p + WIZ_TLS_HEAP_HDR;
}

void wiz_tls_free(void *ptr) {
    uint8_t *p;
    size_t block;

    if (ptr == NULL) {
        return;
    }
    p = (uint8_t *)ptr - WIZ_TLS_HEAP_HDR;
    memcpy(&block, p, sizeof(block));
    vPortFree(p);

    taskENTER_CRITICAL();
    tls_heap_used -= block;
    tls_heap_credit = block;
    taskEXIT_CRITICAL();
    diag_tls_mem_update(tls_heap_used);
}
