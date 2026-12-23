/*
    file: SSL_Heap.h
    description: the allocator of Mbed TLS / TF-PSA-Crypto (Q-09, D-15 A), see SSL_Heap.c
*/

#ifndef _SSL_HEAP_H_
#define _SSL_HEAP_H_

#include <stddef.h>

/*  The budget of Mbed TLS in the FreeRTOS heap (see SSL_Heap.c). The limit counts the block heap_4 computes for each
    request; a remainder of at most 16 bytes that heap_4 doesn't split off is not counted, so the real use can be up to
    16 bytes per live block higher. The guarantee for the other users is the reserve (the next allocation after a free
    of a block at least as large is not checked against it: up to that block plus the unsplit heap_4 remainder of at
    most 16 bytes per credited block below it, see SSL_Heap.c). */
#define WIZ_TLS_HEAP_LIMIT      (80 * 1024)     // Bytes of heap_4 blocks (as computed for the requests) at most
#define WIZ_TLS_HEAP_RESERVE    (20 * 1024)     // Bytes of the FreeRTOS heap always left to the other users

/*  MBEDTLS_PLATFORM_CALLOC_MACRO / MBEDTLS_PLATFORM_FREE_MACRO (PSACryptoConfig.h): every allocation of
    Mbed TLS and TF-PSA-Crypto. Task context only (the FreeRTOS heap suspends the scheduler). */
void *wiz_tls_calloc(size_t n, size_t size);
void wiz_tls_free(void *ptr);

// Bytes of heap_4 blocks (as computed for the requests) taken by Mbed TLS now, without the unsplit remainders
size_t wiz_tls_heap_used(void);

#endif /* _SSL_HEAP_H_ */
