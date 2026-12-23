/*
    file: SSLInterface.h
    description: wiznet network interface for mbedtls
    author: peter
    company: wiznet
    data: 2015.11.26
*/

#ifndef _SSLINTERFACE_H_
#define _SSLINTERFACE_H_

#if 0
#if !defined(MBEDTLS_CONFIG_FILE)
#include "mbedtls/config.h"
#else
#include MBEDTLS_CONFIG_FILE
#endif
#endif

#include "mbedtls/ssl.h"   // Includes x509_crt.h and pk.h
//#include "mbedtls/compat-1.3.h"

#include <stdlib.h>

#define DEBUG_LEVEL 3

#define DEBUG_BUFFER_SIZE	1024
#define WIZ_TLS_ENABLED     1
#define WIZ_TLS_DISABLED    0

#define SSL_RECV_MAX_TIMEOUT 60000

// Network waiting time allowed for the whole handshake, the calculation time is not included
#define WIZ_TLS_HANDSHAKE_WAIT_MS   30000
// The session is closed if the record can't be sent within this time
#define WIZ_TLS_SEND_TIMEOUT_MS     5000
#define WIZ_TLS_CLOSE_TIMEOUT_MS    200
// Bytes processed by one wiz_tls_read() call, the session lock is released after that
#define WIZ_TLS_READ_BUDGET         (1024 * 20)
// Wait for the session lock in check_ca() / check_pkey(): the check fails when a TLS session holds it longer
#define WIZ_TLS_CHECK_LOCK_WAIT_MS  5000

/*
    Call Back function registration
*/
#define SSLSendCB 				WIZnetSend
#define SSLRecvCB 				WIZnetRecv //WIZnetRecvNB//WIZnetRecv
#define SSLRecvTimeOutCB        WIZnetRecvTimeOut

typedef struct {
    uint8_t socket_fd;
    volatile uint8_t established;   // The handshake and the verification were finished, the data can be transferred
    volatile uint8_t failed;        // Fatal error, the session must be closed
    // The random generator is the one of the PSA core (psa_crypto_init()), there is no RNG context per session
    mbedtls_ssl_context* ssl;
    mbedtls_ssl_config* conf;
    mbedtls_x509_crt* cacert;
    mbedtls_x509_crt* clicert;
    mbedtls_pk_context* pkey;
} wiz_tls_context;

/*
    name: WIZnetRecv
    brief: WIZnet socket(recv) interface function for mbedTLS
    param ctx: Context for callback(socket handler = w5500 socket number)
    param buf: buffer
    param len: number of bytes to read
*/
int WIZnetRecv(void *ctx, unsigned char *buf, size_t len);

/*
    name: WIZnetRecvNB
    brief: WIZnet socket(recv non-blocking) interface function for mbedTLS
    param ctx: Context for callback(socket handler = w5500 socket number)
    param buf: buffer
    param len: number of bytes to read
*/
int WIZnetRecvNB(void *ctx, unsigned char *buf, size_t len);


/*
    name: WIZnetRecvTimeOut
    brief: WIZnet socket(recv) interface function for mbedTLS
    param ctx: Context for callback(socket handler = w5500 socket number)
    param buf: buffer
    param len: number of bytes to read
    param timeout: timeout value in millisecond
*/

//int WIZnetRecvTimeOut(void *ctx, unsigned char *buf, unsigned int len, unsigned int timeout);
int WIZnetRecvTimeOut(void *ctx, unsigned char *buf, size_t len, uint32_t timeout);

/*
    name: WIZnetSend
    brief: WIZnet socket(send) interface function for mbedTLS
    param ctx: Context for callback(socket handler = w5500 socket number)
    param buf: buffer
    param len: number of bytes to write
*/
int WIZnetSend(void *ctx, const unsigned char *buf, size_t len);


#if defined (MBEDTLS_DEBUG_C)
/*
    name: WIZnetDebugCB
    brief: printf callback function for debug
    param ctx: Context for callback - ignored
    param level: debug level - 0/1/2/3(0 is no debug)
    param file: file pointer - ignored
    param line: - ignored
    param str: debug message pointer
*/
void WIZnetDebugCB(void *ctx, int level, const char *file, int line, const char *str);
#endif

/*
    name: wiz_tls_init
    brief: Initialize SSL/TLS Contexts.
    param SSL/TLS Context
    param socket file descriptor ( socket number)
    param host name
    param certificate
*/
int wiz_tls_init(wiz_tls_context* tlsContext, int* socket_fd);

void wiz_tls_deinit(wiz_tls_context* tlsContext);

int wiz_tls_socket(wiz_tls_context* tlsContext, uint8_t sock, unsigned int port);

int wiz_tls_connect(wiz_tls_context* tlsContext, char * addr, unsigned int port);

int wiz_tls_socket_connect(wiz_tls_context* tlsContext, char * addr, unsigned int port);

int wiz_tls_close(wiz_tls_context* tlsContext);

/*
    name: wiz_tls_read
    return: number of bytes / 0: no data / negative: not connected or fatal error, the session has to be closed
*/
int wiz_tls_read(wiz_tls_context* tlsContext, unsigned char* readbuf, unsigned int len);

/*
    name: wiz_tls_write
    return: number of bytes / negative: not connected or fatal error, the session has to be closed
*/
int wiz_tls_write(wiz_tls_context* tlsContext, const unsigned char* writebuf, unsigned int len);

int wiz_tls_is_failed(const wiz_tls_context* tlsContext);

/* Close the TLS session and free the contexts, nothing is done when there is no session */
void wiz_tls_session_close(wiz_tls_context* tlsContext);

/*
    Session lock: The TLS and MQTT contexts are used by several tasks, every access has to be done with this lock (recursive).
    Lock order: SEGCP lock -> seg_critical_sem -> session lock. The other locks must not be taken while this lock is held.
*/
void wiz_session_lock_init(void);
int wiz_session_lock(uint32_t wait_ticks);
void wiz_session_unlock(void);

/*
    PSA crypto (random generator, key store) is used by the TLS session and by the certificate checks.
    It is initialized once by start_task after wiz_session_lock_init() and before the tasks are created,
    tls_context_init(), check_ca() and check_pkey() call it again (no-op after a success, retry after a failure).
    Takes the session lock. return 0: initialized / -1: failed
*/
int wiz_crypto_init(void);

int wiz_tls_disconnect(wiz_tls_context* tlsContext, uint32_t timeout);

int wiz_tls_close_notify(wiz_tls_context* tlsContext);

int wiz_tls_session_reset(wiz_tls_context* tlsContext);

/*
    Parse check of the certificate / private key before it is stored, ca_data[ca_len] / pkey_data[pkey_len] must be 0.
    The PSA key store is used, the session lock is taken (WIZ_TLS_CHECK_LOCK_WAIT_MS at most).
    return: check_ca() the number of the certificates, every certificate of the data was parsed / check_pkey() 0
            check_ca() < 0 / check_pkey() -1: invalid (check_ca(): also when a certificate wasn't parsed), the lock wasn't
            available or PSA crypto isn't initialized
*/
int check_ca(uint8_t *ca_data, uint32_t ca_len);
int check_pkey(uint8_t *pkey_data, uint32_t pkey_len);
int get_wiz_tls_init_state(void);
void set_wiz_tls_init_state(int state);

#endif

