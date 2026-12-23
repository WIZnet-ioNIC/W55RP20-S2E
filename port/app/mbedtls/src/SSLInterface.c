/*
    file: SSLInterface.c
    description: mbedtls callback functions
    author: peter
    company: wiznet
    data: 2015.11.26
*/
#include <stdio.h>
#include <string.h>
//#include "stm32l5xx.h"

#include "mbedtls/x509_crt.h"
#include "mbedtls/error.h"
#include "mbedtls/debug.h"
#include "mbedtls/net_sockets.h"
#include "psa/crypto.h"
#include "port_common.h"

#include "SSLInterface.h"
#include "socket.h"
#include "ConfigData.h"
#include "timerHandler.h"
#include "deviceHandler.h"
#include "storageHandler.h"
#include "common.h"
#include "util.h"
#include "diagnostics/inc/securityDiag.h"   // Test-only, every hook is empty unless ENABLE_SECURITY_DIAGNOSTICS

//unsigned char tempBuf[DEBUG_BUFFER_SIZE] = {0,};
static int wiz_tls_init_state;

// Lock of the TLS and MQTT session
static SemaphoreHandle_t wiz_session_mutex;

// The following variables are used only with the session lock
static uint32_t tls_handshake_wait_ms;
static uint32_t tls_handshake_wait_max;
static uint32_t tls_read_budget;

void wiz_session_lock_init(void) {
    if (wiz_session_mutex == NULL) {
        wiz_session_mutex = xSemaphoreCreateRecursiveMutex();
    }
}

// return 1: locked / 0: failed
int wiz_session_lock(uint32_t wait_ticks) {
    if (wiz_session_mutex == NULL) {
        return 0;
    }
    return (xSemaphoreTakeRecursive(wiz_session_mutex, wait_ticks) == pdTRUE) ? 1 : 0;
}

void wiz_session_unlock(void) {
    xSemaphoreGiveRecursive(wiz_session_mutex);
}

/* Called with the session lock. psa_crypto_init() does nothing after a success and can be retried after a failure */
static int crypto_init_locked(void) {
    psa_status_t psa_status = psa_crypto_init();

    if (psa_status != PSA_SUCCESS) {
        PRT_SSL(" failed\r\n  ! psa_crypto_init returned %d\r\n", (int)psa_status);
        return -1;
    }
    return 0;
}

int wiz_crypto_init(void) {
    int ret;

    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    ret = crypto_init_locked();
    wiz_session_unlock();

    return ret;
}

// Read the data in the socket buffer without waiting
static int tls_socket_recv(uint8_t sock, unsigned char *buf, size_t len) {
    uint16_t recv_size = getSn_RX_RSR(sock);
    int32_t ret;

    if (recv_size == 0) {
        if (getSn_SR(sock) == SOCK_ESTABLISHED) {
            return MBEDTLS_ERR_SSL_WANT_READ;
        }
        recv_size = getSn_RX_RSR(sock);     // The last data may be received just before the peer closed the connection
        if (recv_size == 0) {
            return 0;   // EOF
        }
    }

    ret = recv(sock, (uint8_t *)buf, (recv_size > len) ? (uint16_t)len : recv_size);
    if (ret < 0) {
        return MBEDTLS_ERR_NET_RECV_FAILED;
    }
    return (ret == 0) ? MBEDTLS_ERR_SSL_WANT_READ : (int)ret;
}

// Wait for the network during the handshake, return 0 when the waiting time is over
static int tls_handshake_wait(uint32_t ms) {
    if (tls_handshake_wait_ms >= tls_handshake_wait_max) {
        return 0;
    }
    tls_handshake_wait_ms += ms;
    vTaskDelay(pdMS_TO_TICKS(ms));
    return 1;
}

/*Shell for mbedtls recv function with timeout, used only during the handshake*/
int WIZnetRecvTimeOut(void *ctx, unsigned char *buf, size_t len, uint32_t timeout) {
    uint32_t start_ms = (uint32_t)millis();
    int ret;

    do {
        ret = tls_socket_recv((uint8_t)(uintptr_t)ctx, buf, len);
        if (ret != MBEDTLS_ERR_SSL_WANT_READ) {
            return ret;
        }
        if (!tls_handshake_wait(10)) {
            break;
        }
    } while (((uint32_t)millis() - start_ms) < timeout);

    return MBEDTLS_ERR_SSL_TIMEOUT;
}

/*Shell for mbedtls recv function, used after the handshake: It must not wait because the session lock is held*/
int WIZnetRecv(void *ctx, unsigned char *buf, size_t len) {
    int ret;

    if (tls_read_budget == 0) {
        return MBEDTLS_ERR_SSL_WANT_READ;
    }
    if (len > tls_read_budget) {
        len = tls_read_budget;
    }
    ret = tls_socket_recv((uint8_t)(uintptr_t)ctx, buf, len);
    if (ret > 0) {
        tls_read_budget -= (uint32_t)ret;
    }
    return ret;
}

/*Shell for mbedtls recv non-block function*/
int WIZnetRecvNB(void *ctx, unsigned char *buf, size_t len) {
    return tls_socket_recv((uint8_t)(uintptr_t)ctx, buf, len);
}


/*Shell for mbedtls send function*/
int WIZnetSend(void *ctx, const unsigned char *buf, size_t len) {
    int32_t ret = send((uint8_t)(uintptr_t)ctx, (uint8_t *)buf, (len > 0xFFFF) ? 0xFFFF : (uint16_t)len);

    if (ret < 0) {
        return MBEDTLS_ERR_NET_SEND_FAILED;
    }
    return (ret == SOCK_BUSY) ? MBEDTLS_ERR_SSL_WANT_WRITE : (int)ret;
}

/*  Shell for mbedtls debug function.
    DEBUG_LEBEL can be changed from 0 to 3*/
#ifdef MBEDTLS_DEBUG_C
void WIZnetDebugCB(void *ctx, int level, const char *file, int line, const char *str) {
    if (level <= DEBUG_LEVEL) {
        printf("%s\r\n", str);
    }
}
#endif


/* Release the memory of the contexts, the pointers must not remain after that */
static void tls_context_release(wiz_tls_context* tlsContext) {
    vPortFree(tlsContext->ssl);
    tlsContext->ssl = NULL;
    vPortFree(tlsContext->conf);
    tlsContext->conf = NULL;
    vPortFree(tlsContext->cacert);
    tlsContext->cacert = NULL;
    vPortFree(tlsContext->clicert);
    tlsContext->clicert = NULL;
    vPortFree(tlsContext->pkey);
    tlsContext->pkey = NULL;
}

/*  SSL context initialization, called with the session lock
 * */
static int tls_context_init(wiz_tls_context* tlsContext, int* socket_fd) {
    struct __ssl_option *ssl_option = (struct __ssl_option *) & (get_DevConfig_pointer()->ssl_option);
    int ret = 1;
    uint8_t *rootca_addr = NULL;
    uint8_t *clica_addr = NULL;
    uint8_t *pkey_addr = NULL;
#if defined (MBEDTLS_ERROR_C)
    char error_buf[100];
#endif

#if defined (MBEDTLS_DEBUG_C)
    mbedtls_debug_set_threshold(DEBUG_LEVEL);
#endif

    /*
        Initialize session data
    */
    /*  PSA crypto is the random generator of TLS and keeps the keys: it must be initialized before
        any certificate or key is parsed. Normally done by start_task already, retried here after a failure */
    if (crypto_init_locked() != 0) {
        return -1;
    }
    /*  Fresh seed for every session, as the CTR_DRBG per session of 3.6.5 (same personalization).
        Called in seg_task (32 KB stack): the reseed interval of the global PSA random generator starts
        again, an automatic reseed in a task with a small stack needs the whole interval in one session */
    psa_status_t psa_status = psa_random_reseed((const uint8_t *)"ssl_client1", 11);
    if (psa_status != PSA_SUCCESS) {
        PRT_SSL(" failed\r\n  ! psa_random_reseed returned %d\r\n", (int)psa_status);
        return -1;
    }
    tlsContext->ssl = pvPortMalloc(sizeof(mbedtls_ssl_context));
    tlsContext->conf = pvPortMalloc(sizeof(mbedtls_ssl_config));
    tlsContext->cacert = pvPortMalloc(sizeof(mbedtls_x509_crt));
    tlsContext->clicert = pvPortMalloc(sizeof(mbedtls_x509_crt));
    tlsContext->pkey = pvPortMalloc(sizeof(mbedtls_pk_context));

    if ((tlsContext->ssl == NULL) || (tlsContext->conf == NULL) ||
            (tlsContext->cacert == NULL) || (tlsContext->clicert == NULL) || (tlsContext->pkey == NULL)) {
        PRT_SSL(" failed\r\n  ! memory allocation\r\n");
        tls_context_release(tlsContext);    // The contexts are not initialized yet
        return -1;
    }

    mbedtls_ssl_init(tlsContext->ssl);
    mbedtls_ssl_config_init(tlsContext->conf);
    mbedtls_x509_crt_init(tlsContext->cacert);
    mbedtls_x509_crt_init(tlsContext->clicert);
    mbedtls_pk_init(tlsContext->pkey);
    const int *ciphersuite_list = mbedtls_ssl_list_ciphersuites();
    while (*ciphersuite_list != 0) {
        const char *name = mbedtls_ssl_get_ciphersuite_name(*ciphersuite_list);
        if (name != NULL) {
            PRT_SSL("%s\r\n", name);
        }
        ciphersuite_list++;
    }

#if defined (MBEDTLS_DEBUG_C)
    mbedtls_ssl_conf_dbg(tlsContext->conf, WIZnetDebugCB, stdout);
#endif

    /*
        Parse certificate
    */
    if (ssl_option->root_ca_option != MBEDTLS_SSL_VERIFY_NONE) {
        PRT_SSL(" Loading the CA root certificate len = %d\r\n", ssl_option->rootca_len);
        if (ssl_option->rootca_len >= FLASH_SECTOR_SIZE) {
            PRT_SSL(" failed\r\n  !  invalid root cert length\r\n");
            return -1;
        }
        rootca_addr = (uint8_t *)(FLASH_ROOTCA_ADDR + XIP_BASE);
        ret = mbedtls_x509_crt_parse(tlsContext->cacert, (const char *)rootca_addr, ssl_option->rootca_len + 1);
        if (ret < 0) {
            PRT_SSL(" failed\r\n  !  mbedtls_x509_crt_parse returned -0x%x while parsing root cert\r\n", -ret);
            return -1;
        }
        if (ret > 0) {  // Not expected (check_ca() parsed every certificate): no heap; the certificates parsed are used
            PRT_SSL(" warning\r\n  !  mbedtls_x509_crt_parse could not parse %d root certificates\r\n", ret);
        } else {
            PRT_SSL("ok! mbedtls_x509_crt_parse returned -0x%x while parsing root cert\r\n", -ret);
        }

        uint8_t ip_temp[4];
        struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
        if (!is_ipaddr(network_connection->dns_domain_name, ip_temp)) {
            if ((ret = mbedtls_ssl_set_hostname(tlsContext->ssl, network_connection->dns_domain_name)) != 0) {
                PRT_SSL(" failed mbedtls_ssl_set_hostname returned %d\r\n", ret);
                return -1;
            }
        } else {
            if ((ret = mbedtls_ssl_set_hostname(tlsContext->ssl, NULL)) != 0) {
                PRT_SSL(" failed mbedtls_ssl_set_hostname returned %d\r\n", ret);
                return -1;
            }
        }
        PRT_SSL("ok! mbedtls_ssl_set_hostname returned %d\r\n", ret);
    }

    if (ssl_option->client_cert_enable == ENABLE) {
        if ((ssl_option->clica_len >= FLASH_SECTOR_SIZE) || (ssl_option->pkey_len >= FLASH_SECTOR_SIZE)) {
            PRT_SSL(" failed\r\n  !  invalid device cert or private key length\r\n");
            return -1;
        }
        clica_addr = (uint8_t *)(FLASH_CLICA_ADDR + XIP_BASE);
        pkey_addr = (uint8_t *)(FLASH_PRIKEY_ADDR + XIP_BASE);

        ret = mbedtls_x509_crt_parse((tlsContext->clicert), (const char *)clica_addr, ssl_option->clica_len + 1);
        if (ret != 0) {
            PRT_SSL(" failed\r\n  !  mbedtls_x509_crt_parse returned -0x%x while parsing device cert\r\n", -ret);
            return -1;
        }
        PRT_SSL("ok! mbedtls_x509_crt_parse returned -0x%x while parsing device cert\r\n", -ret);

        // The key is imported into the PSA key store, mbedtls_pk_free() destroys it
        ret = mbedtls_pk_parse_key(tlsContext->pkey, (const unsigned char *)pkey_addr, ssl_option->pkey_len + 1, NULL, 0);
        if (ret != 0) {
            PRT_SSL(" failed\r\n  !  mbedtls_pk_parse_key returned -0x%x while parsing private key\r\n", -ret);
            return -1;
        }
        PRT_SSL("ok! mbedtls_pk_parse_key returned -0x%x while parsing private key\r\n", -ret);
    }

    if ((ret = mbedtls_ssl_config_defaults(tlsContext->conf,
                                           MBEDTLS_SSL_IS_CLIENT,
                                           MBEDTLS_SSL_TRANSPORT_STREAM,
                                           MBEDTLS_SSL_PRESET_DEFAULT)) != 0) {
        PRT_SSL(" failed mbedtls_ssl_config_defaults returned %d\r\n", ret);
        return -1;
    }

#if defined(MBEDTLS_SSL_PROTO_TLS1_3)
    mbedtls_ssl_conf_tls13_key_exchange_modes(tlsContext->conf,
            MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_EPHEMERAL);
#endif

    PRT_SSL("ssl_option->root_ca_option = %d\r\n", ssl_option->root_ca_option);
    PRT_SSL("socket_fd = %d\r\n", socket_fd);
    mbedtls_ssl_conf_authmode(tlsContext->conf, ssl_option->root_ca_option);
    mbedtls_ssl_conf_ca_chain(tlsContext->conf, tlsContext->cacert, NULL);

    if (ssl_option->client_cert_enable == ENABLE) {
        if ((ret = mbedtls_ssl_conf_own_cert(tlsContext->conf, tlsContext->clicert, tlsContext->pkey)) != 0) {
            PRT_SSL("failed! mbedtls_ssl_conf_own_cert returned %d\r\n", ret);
            return -1;
        }
        PRT_SSL("ok! mbedtls_ssl_conf_own_cert returned %d\r\n", ret);
    }

    mbedtls_ssl_conf_endpoint(tlsContext->conf, MBEDTLS_SSL_IS_CLIENT);
    if (ssl_option->recv_timeout == 0) {
        ssl_option->recv_timeout = 2000;
    }
    mbedtls_ssl_conf_read_timeout(tlsContext->conf, ssl_option->recv_timeout);

    if ((ret = mbedtls_ssl_setup(tlsContext->ssl, tlsContext->conf)) != 0) {
        PRT_SSL(" failed mbedtls_ssl_setup returned -0x%x\r\n", -ret);
        return -1;
    }
    mbedtls_ssl_set_bio(tlsContext->ssl, socket_fd, SSLSendCB, SSLRecvCB, SSLRecvTimeOutCB);

    PRT_SSL("return 1\r\n");
    return 1;
}

int wiz_tls_init(wiz_tls_context* tlsContext, int* socket_fd) {
    int ret;

    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    wiz_tls_deinit(tlsContext);     // The previous contexts must not remain
    diag_tls_session_init_begin();
    ret = tls_context_init(tlsContext, socket_fd);
    diag_tls_session_init_end(ret);
    wiz_session_unlock();

    return ret;
}

/*Free the memory for ssl context, it can be called several times*/
void wiz_tls_deinit(wiz_tls_context* tlsContext) {
    if (!wiz_session_lock(portMAX_DELAY)) {
        return;
    }
    tlsContext->established = 0;
    tlsContext->failed = 0;
    diag_tls_session_free_begin(tlsContext->ssl != NULL);

    /*  free SSL context memory  */

    PRT_SSL("SSL Free\r\n");
    mbedtls_ssl_free(tlsContext->ssl);
    mbedtls_ssl_config_free(tlsContext->conf);
    mbedtls_x509_crt_free(tlsContext->cacert);
    mbedtls_x509_crt_free(tlsContext->clicert);
    mbedtls_pk_free(tlsContext->pkey);

    tls_context_release(tlsContext);
    diag_tls_session_free_end();
    wiz_session_unlock();
}

void wiz_tls_session_close(wiz_tls_context* tlsContext) {
    if (!wiz_session_lock(portMAX_DELAY)) {
        return;
    }
    if (get_wiz_tls_init_state() == ENABLE) {
        // The context can't be used any more after the fatal error
        if (tlsContext->established && !tlsContext->failed) {
            wiz_tls_close_notify(tlsContext);
        }
        PRT_SSL("wiz_tls_deinit\r\n");
        wiz_tls_deinit(tlsContext);
        set_wiz_tls_init_state(DISABLE);
    }
    wiz_session_unlock();
}

int wiz_tls_socket(wiz_tls_context* tlsContext, uint8_t sock, unsigned int port) {
    /*socket open*/
    tlsContext->socket_fd = sock;
    return socket((uint8_t)(tlsContext->socket_fd), Sn_MR_TCP, (uint16_t)port, (SF_TCP_NODELAY | SF_IO_NONBLOCK));
    //return socket((uint8_t)(tlsContext->socket_fd), Sn_MR_TCP, (uint16_t)port, 0x00);
}

/* Called with the session lock */
static int tls_connect(wiz_tls_context* tlsContext) {
    int ret;
    uint32_t flags;
    struct __ssl_option *ssl_option = (struct __ssl_option *) & (get_DevConfig_pointer()->ssl_option);

    PRT_SSL(" Performing the SSL/TLS handshake...\r\n");

    // A slow peer must not hold the session lock without limit
    tls_handshake_wait_ms = 0;
    tls_handshake_wait_max = WIZ_TLS_HANDSHAKE_WAIT_MS;
    if (ssl_option->recv_timeout > tls_handshake_wait_max) {
        tls_handshake_wait_max = ssl_option->recv_timeout;
    }

    while ((ret = mbedtls_ssl_handshake(tlsContext->ssl)) != 0) {
        if ((ret != MBEDTLS_ERR_SSL_WANT_READ && ret != MBEDTLS_ERR_SSL_WANT_WRITE) || !tls_handshake_wait(10)) {
            //mbedtls_strerror(ret, (char *) tempBuf, DEBUG_BUFFER_SIZE );
            //PRT_SSL( " failed\n\r  ! mbedtls_ssl_handshake returned %d: %s\n\r", ret, tempBuf );
            PRT_SSL(" failed\n\r  ! mbedtls_ssl_handshake returned -0x%x\n\r", -ret);
            return (-1);
        }
    }

    if (ssl_option->root_ca_option == MBEDTLS_SSL_VERIFY_REQUIRED) {
        PRT_SSL("  . Verifying peer X.509 certificate...\r\n");

        /* In real life, we probably want to bail out when ret != 0 */
        if ((flags = mbedtls_ssl_get_verify_result(tlsContext->ssl)) != 0) {
            char vrfy_buf[512];
            PRT_SSL("failed\r\n");
            mbedtls_x509_crt_verify_info(vrfy_buf, sizeof(vrfy_buf), "  ! ", flags);
            PRT_SSL("%s\r\n", vrfy_buf);
            return -1;
        } else {
            PRT_SSL("ok\r\n");
        }
    }
    PRT_SSL(" ok\n\r    [ Ciphersuite is %s ]\n\r",
            mbedtls_ssl_get_ciphersuite(tlsContext->ssl));

    // The data is received without waiting
    mbedtls_ssl_set_bio(tlsContext->ssl, (void *)(uintptr_t)tlsContext->socket_fd, SSLSendCB, SSLRecvCB, NULL);
    tlsContext->established = 1;
    return (0);
}

int wiz_tls_connect(wiz_tls_context* tlsContext, char * addr, unsigned int port) {
    int ret = -1;

    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    if ((get_wiz_tls_init_state() == ENABLE) && (tlsContext->ssl != NULL) && !tlsContext->established && !tlsContext->failed) {
        diag_tls_handshake_begin();
        ret = tls_connect(tlsContext);
        diag_tls_handshake_end(ret);
        if (ret != 0) {
            tlsContext->failed = 1;
        }
    }
    wiz_session_unlock();

    return ret;
}

/* SSL handshake */
int wiz_tls_socket_connect(wiz_tls_context* tlsContext, char * addr, unsigned int port) {
    int ret;
    uint8_t sock = (uint8_t)(tlsContext->socket_fd);

#if defined(MBEDTLS_ERROR_C)
    char error_buf[1024];
#endif
    /*socket open*/
    ret = socket(sock, Sn_MR_TCP, 0, (SF_TCP_NODELAY | SF_IO_NONBLOCK));
    if (ret != sock) {
        return ret;
    }

    /*Connect to the target*/
    ret = connect(sock, addr, port);
    if (ret != SOCK_OK) {
        return ret;
    }

#if defined(MBEDTLS_DEBUG_C)
    printf(" Performing the SSL/TLS handshake...\r\n");
#endif

    while ((ret = mbedtls_ssl_handshake(tlsContext->ssl)) != 0) {
        if (ret != MBEDTLS_ERR_SSL_WANT_READ && ret != MBEDTLS_ERR_SSL_WANT_WRITE) {
#if defined(MBEDTLS_ERROR_C)
            memset(error_buf, 0, 1024);
            mbedtls_strerror(ret, (char *) error_buf, DEBUG_BUFFER_SIZE);
            printf(" failed\n\r  ! mbedtls_ssl_handshake returned %d: %s\n\r", ret, error_buf);
#endif
            return (-1);
        }
    }

#if defined(MBEDTLS_DEBUG_C)
    printf(" ok\n\r    [ Ciphersuite is %s ]\n\r",
           mbedtls_ssl_get_ciphersuite(tlsContext->ssl));
#endif

    return (0);
}

int wiz_tls_close(wiz_tls_context* tlsContext) {
    uint8_t sock = (uint8_t)(tlsContext->socket_fd);

    wiz_tls_session_close(tlsContext);

    close(sock);

    return (0);
}

// The data can be transferred only on the established session
static int tls_session_ready(const wiz_tls_context* tlsContext) {
    return (get_wiz_tls_init_state() == ENABLE) && (tlsContext->ssl != NULL) && tlsContext->established && !tlsContext->failed;
}

// These results are not errors, the function can be called again later
static int tls_is_retry(int ret) {
    return (ret == MBEDTLS_ERR_SSL_WANT_READ) || (ret == MBEDTLS_ERR_SSL_WANT_WRITE) || (ret == MBEDTLS_ERR_SSL_TIMEOUT) ||
           (ret == MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET) ||
           (ret == MBEDTLS_ERR_SSL_ASYNC_IN_PROGRESS) || (ret == MBEDTLS_ERR_SSL_CRYPTO_IN_PROGRESS);
}

int wiz_tls_read(wiz_tls_context* tlsContext, unsigned char* readbuf, unsigned int len) {
    int ret = -1;

    if (len == 0) {
        return 0;
    }
    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    if (tls_session_ready(tlsContext)) {
        tls_read_budget = WIZ_TLS_READ_BUDGET;
        ret = mbedtls_ssl_read(tlsContext->ssl, readbuf, len);
        if (tls_is_retry(ret)) {
            ret = 0;
        } else if ((ret <= 0) || ((unsigned int)ret > len)) {
            PRT_SSL(" failed\r\n  ! mbedtls_ssl_read returned %d\r\n", ret);
            tlsContext->failed = 1;     // EOF, close notify or fatal error
            ret = -1;
        }
    }
    wiz_session_unlock();

    return ret;
}

int wiz_tls_write(wiz_tls_context* tlsContext, const unsigned char* writebuf, unsigned int len) {
    int ret = -1;
    uint32_t start_ms;

    if (len == 0) {
        return 0;
    }
    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    if (tls_session_ready(tlsContext)) {
        start_ms = (uint32_t)millis();
        // The same data has to be given until the record is sent completely
        while (tls_is_retry(ret = mbedtls_ssl_write(tlsContext->ssl, writebuf, len))) {
            if (((uint32_t)millis() - start_ms) >= WIZ_TLS_SEND_TIMEOUT_MS) {
                break;
            }
            vTaskDelay(1);
        }
        if ((ret <= 0) || ((unsigned int)ret > len)) {
            PRT_SSL(" failed\r\n  ! mbedtls_ssl_write returned %d\r\n", ret);
            tlsContext->failed = 1;
            ret = -1;
        }
    }
    wiz_session_unlock();

    return ret;
}

int wiz_tls_is_failed(const wiz_tls_context* tlsContext) {
    return tlsContext->failed;
}

int wiz_tls_disconnect(wiz_tls_context* tlsContext, uint32_t timeout) {
    int ret = 0;
    uint8_t sock = (uint8_t)(tlsContext->socket_fd);
    uint32_t tickStart = (uint32_t)millis();

    do {
        ret = disconnect(sock);
        if ((ret == SOCK_OK) || (ret == SOCKERR_TIMEOUT)) {
            break;
        }
    } while (((uint32_t)millis() - tickStart) < timeout);

    if (ret == SOCK_OK) {
        ret = sock;    // socket number
    }

    return ret;
}


/* ssl Close notify */
int wiz_tls_close_notify(wiz_tls_context* tlsContext) {
    int rc = -1;
    uint32_t start_ms = (uint32_t)millis();

    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    // Not after a fatal error, as wiz_tls_session_close() already: the alert is a record, it can need the random
    // generator again (TLS 1.2 CBC: the IV). Defense in depth for direct callers (final review c1): the built close
    // paths go through wiz_tls_session_close(), mqttsHandler.c (mqtt_tls_deinit) calls this directly but is not built.
    if ((tlsContext->ssl != NULL) && !tlsContext->failed) {
        while ((rc = mbedtls_ssl_close_notify(tlsContext->ssl)) == MBEDTLS_ERR_SSL_WANT_WRITE) {
            if (((uint32_t)millis() - start_ms) >= WIZ_TLS_CLOSE_TIMEOUT_MS) {
                break;
            }
            vTaskDelay(1);
        }
    }
    wiz_session_unlock();

    return rc;
}


/* ssl session reset */
int wiz_tls_session_reset(wiz_tls_context* tlsContext) {
    int rc = -1;

    if (!wiz_session_lock(portMAX_DELAY)) {
        return -1;
    }
    if (tlsContext->ssl != NULL) {
        tlsContext->established = 0;
        rc = mbedtls_ssl_session_reset(tlsContext->ssl);
    }
    wiz_session_unlock();

    return rc;
}


/*
    Context of check_ca() / check_pkey(), used only with the session lock.
    Not on the stack: the checks run in the SEGCP tasks (segcp_serial_task: 4 KB, static worst case of the
    task with a check about 2.4 KB) and a Mbed TLS 4.x certificate context embeds the raw public key (948 bytes).
*/
static union {
    mbedtls_x509_crt crt;
    mbedtls_pk_context pk;
} check_ctx;

/*
    The parsed keys are imported into the PSA key store, which is shared with the TLS session and has no
    lock of its own (no MBEDTLS_THREADING_C): the session lock is taken. return 1: locked and PSA ready
*/
static int check_begin(void) {
    if (!wiz_session_lock(pdMS_TO_TICKS(WIZ_TLS_CHECK_LOCK_WAIT_MS))) {
        PRT_SSL(" failed\r\n  !  the TLS session is busy, the certificate can't be checked\r\n");
        return 0;
    }
    if (crypto_init_locked() != 0) {
        wiz_session_unlock();
        return 0;
    }
    return 1;
}

int check_ca(uint8_t *ca_data, uint32_t ca_len) {
    const mbedtls_x509_crt *crt;
    int ret;

    if (!check_begin()) {
        return -1;
    }
    mbedtls_x509_crt_init(&check_ctx.crt);

    //PRT_SSL("ca_len = %d\r\n", ca_len);
    ret = mbedtls_x509_crt_parse(&check_ctx.crt, (const unsigned char *)ca_data, ca_len + 1);
    if (ret < 0) {
        PRT_SSL(" failed\r\n  !  mbedtls_x509_crt_parse returned -0x%x while parsing root cert\r\n", -ret);
    } else if (ret > 0) {
        // The number of the certificates which were not parsed, the others were: not accepted
        PRT_SSL(" failed\r\n  !  mbedtls_x509_crt_parse could not parse %d certificates\r\n", ret);
        ret = -1;
    } else {
        for (crt = &check_ctx.crt; (crt != NULL) && (crt->version != 0); crt = crt->next) {
            ret++;
        }
        PRT_SSL("ok! mbedtls_x509_crt_parse parsed %d certificates\r\n", ret);
    }

    mbedtls_x509_crt_free(&check_ctx.crt);
    wiz_session_unlock();
    return ret;
}

// The key of the TLS session is not touched, only the PSA random generator and key store are shared
int check_pkey(uint8_t *pkey_data, uint32_t pkey_len) {
    int ret;

    if (!check_begin()) {
        return -1;
    }
    mbedtls_pk_init(&check_ctx.pk);

    //PRT_SSL("pkey_len = %d\r\n", pkey_len);

    ret = mbedtls_pk_parse_key(&check_ctx.pk, (const unsigned char *)pkey_data, pkey_len + 1, NULL, 0);
    if (ret != 0) {
        PRT_SSL(" failed\r\n  !  mbedtls_pk_parse_key returned -0x%x while parsing private key\r\n", -ret);
        ret = -1;
    } else {
        PRT_SSL(" ok !  mbedtls_pk_parse_key returned -0x%x while parsing private key\r\n", -ret);
    }

    mbedtls_pk_free(&check_ctx.pk);     // Destroys the key in the PSA key store
    wiz_session_unlock();
    return ret;
}

int get_wiz_tls_init_state(void) {
    return wiz_tls_init_state;
}


void set_wiz_tls_init_state(int state) {
    if (state > 0) {
        wiz_tls_init_state = ENABLE;
    } else {
        wiz_tls_init_state = DISABLE;
    }
}

