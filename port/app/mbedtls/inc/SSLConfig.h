/**
    \file SSLConfig.h

    \brief Mbed TLS 4.1.2 configuration: TLS and X.509 options only (MBEDTLS_CONFIG_FILE).

    Complete replacement of include/mbedtls/mbedtls_config.h, not an overlay.
    The cryptography, platform, PK, PEM, ASN.1 and Base64 options are in
    PSACryptoConfig.h (TF_PSA_CRYPTO_CONFIG_FILE), which is read first by
    <mbedtls/build_info.h>. A cryptography option defined here is a build
    error (generated config checks of Mbed TLS 4.x).

    Feature set: TLS 1.2 + TLS 1.3 client, RSA and ECDSA certificates, the
    same TLS options as the former 3.6.5 configuration. The TLS 1.2 static RSA
    and DHE-RSA key exchanges of 3.6.5 were removed in Mbed TLS 4.0, ECDHE-RSA
    and ECDHE-ECDSA replace them.
*/
#ifndef W55_MBEDTLS_CONFIG_H
#define W55_MBEDTLS_CONFIG_H

#define MBEDTLS_CONFIG_VERSION 0x04000000

/* ---- General ---- */
//#define MBEDTLS_DEBUG_C
//#define MBEDTLS_ERROR_C
#define MBEDTLS_ERROR_STRERROR_DUMMY
#define MBEDTLS_VERSION_C
/*  Not defined: MBEDTLS_NET_C, MBEDTLS_TIMING_C (W5500 sockets and own timeouts are used),
    MBEDTLS_VERSION_FEATURES */

/* ---- TLS ---- */
#define MBEDTLS_SSL_TLS_C
#define MBEDTLS_SSL_CLI_C
#define MBEDTLS_SSL_PROTO_TLS1_2
#define MBEDTLS_SSL_PROTO_TLS1_3

/* TLS 1.2 key exchanges (3.6.5 had RSA and DHE_RSA, both removed in Mbed TLS 4.0) */
#define MBEDTLS_KEY_EXCHANGE_ECDHE_RSA_ENABLED
#define MBEDTLS_KEY_EXCHANGE_ECDHE_ECDSA_ENABLED

/* TLS 1.3 */
#define MBEDTLS_SSL_TLS1_3_KEY_EXCHANGE_MODE_EPHEMERAL_ENABLED
#define MBEDTLS_SSL_TLS1_3_COMPATIBILITY_MODE
#define MBEDTLS_SSL_KEEP_PEER_CERTIFICATE           /* required by TLS 1.3 */

#define MBEDTLS_SSL_ALL_ALERT_MESSAGES
#define MBEDTLS_SSL_ALPN
#define MBEDTLS_SSL_SERVER_NAME_INDICATION
/*  Not defined (as in 3.6.5): MBEDTLS_SSL_SRV_C, MBEDTLS_SSL_SESSION_TICKETS, MBEDTLS_SSL_RENEGOTIATION,
    MBEDTLS_SSL_EXTENDED_MASTER_SECRET, MBEDTLS_SSL_ENCRYPT_THEN_MAC, MBEDTLS_SSL_MAX_FRAGMENT_LENGTH,
    PSK key exchanges. MBEDTLS_SSL_IN_CONTENT_LEN / OUT_CONTENT_LEN keep the default 16384. */

/* ---- X.509 ---- */
#define MBEDTLS_X509_USE_C
#define MBEDTLS_X509_CRT_PARSE_C
#define MBEDTLS_X509_CRL_PARSE_C
#define MBEDTLS_X509_CSR_PARSE_C
#define MBEDTLS_X509_RSASSA_PSS_SUPPORT

#endif /* W55_MBEDTLS_CONFIG_H */
