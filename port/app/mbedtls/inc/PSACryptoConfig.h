/**
    \file PSACryptoConfig.h

    \brief TF-PSA-Crypto 1.1.2 configuration (TF_PSA_CRYPTO_CONFIG_FILE) for Mbed TLS 4.1.2.

    Complete replacement of tf-psa-crypto/include/psa/crypto_config.h, not an
    overlay: only the mechanisms used by the TLS client of SSLConfig.h are
    enabled. The set matches what the former 3.6.5 configuration provided to
    TLS (SHA-256/384/512, AES-GCM/CBC, ECDH/ECDSA on secp256r1/secp384r1,
    RSA PKCS#1 v1.5 and PSS, FFDHE groups for TLS 1.3), minus the mechanisms
    that were only used by the removed TLS 1.2 RSA and DHE-RSA key exchanges.
*/
#ifndef W55_PSA_CRYPTO_CONFIG_H
#define W55_PSA_CRYPTO_CONFIG_H

#define TF_PSA_CRYPTO_CONFIG_VERSION 0x01000000

/* ---- Mechanisms ---- */

/* Hashes and MAC */
#define PSA_WANT_ALG_SHA_256                    1
#define PSA_WANT_ALG_SHA_384                    1
#define PSA_WANT_ALG_SHA_512                    1   /* 3.6.5 had MBEDTLS_SHA512_C: sha512 signatures */
#define PSA_WANT_ALG_HMAC                       1
#define PSA_WANT_KEY_TYPE_HMAC                  1

/* Key derivation: TLS 1.2 PRF, TLS 1.3 key schedule */
#define PSA_WANT_ALG_TLS12_PRF                  1
#define PSA_WANT_ALG_HKDF_EXTRACT               1
#define PSA_WANT_ALG_HKDF_EXPAND                1

/* Ciphers: AES-GCM (TLS 1.2 and 1.3), AES-CBC (TLS 1.2 *-CBC-SHA256/SHA384) */
#define PSA_WANT_KEY_TYPE_AES                   1
#define PSA_WANT_ALG_GCM                        1
#define PSA_WANT_ALG_CBC_NO_PADDING             1

/* ECC: ECDHE, ECDSA certificates and keys, secp256r1 and secp384r1 */
#define PSA_WANT_ALG_ECDH                       1
#define PSA_WANT_ALG_ECDSA                      1
#define PSA_WANT_ECC_SECP_R1_256                1
#define PSA_WANT_ECC_SECP_R1_384                1
#define PSA_WANT_KEY_TYPE_ECC_PUBLIC_KEY        1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_BASIC    1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_IMPORT   1
#define PSA_WANT_KEY_TYPE_ECC_KEY_PAIR_GENERATE 1   /* ephemeral ECDHE keys */

/*  FFDH: TLS 1.3 ffdhe2048..ffdhe8192 groups, offered by 3.6.5 through MBEDTLS_DHM_C.
    (TLS 1.2 DHE-RSA was removed in Mbed TLS 4.0.) */
#define PSA_WANT_ALG_FFDH                       1
#define PSA_WANT_DH_RFC7919_2048                1
#define PSA_WANT_DH_RFC7919_3072                1
#define PSA_WANT_DH_RFC7919_4096                1
#define PSA_WANT_DH_RFC7919_6144                1
#define PSA_WANT_DH_RFC7919_8192                1
#define PSA_WANT_KEY_TYPE_DH_PUBLIC_KEY         1
#define PSA_WANT_KEY_TYPE_DH_KEY_PAIR_BASIC     1
#define PSA_WANT_KEY_TYPE_DH_KEY_PAIR_IMPORT    1
#define PSA_WANT_KEY_TYPE_DH_KEY_PAIR_GENERATE  1   /* ephemeral FFDHE keys */

/* RSA: certificates (PKCS#1 v1.5, PSS for TLS 1.3 and RSASSA-PSS certificates) and the client key */
#define PSA_WANT_ALG_RSA_PKCS1V15_SIGN          1
#define PSA_WANT_ALG_RSA_PSS                    1
#define PSA_WANT_KEY_TYPE_RSA_PUBLIC_KEY        1
#define PSA_WANT_KEY_TYPE_RSA_KEY_PAIR_BASIC    1
#define PSA_WANT_KEY_TYPE_RSA_KEY_PAIR_IMPORT   1

/*  Not enabled: SHA-1 and SHA-224 (not in 3.6.5 either), MD5 (only for encrypted legacy PEM keys,
    no password is given), CCM, ChaCha20-Poly1305, ECB, CTR, RSA encryption (PKCS1V15_CRYPT, OAEP:
    only used by the removed TLS 1.2 RSA key exchange), deterministic ECDSA, key pair export and
    generation of RSA keys, PSK, HKDF as one step, PBKDF2. */

/* ---- Platform ---- */
#define MBEDTLS_PLATFORM_C
/*  Allocator (Q-09, Phase 7): the FreeRTOS heap with a budget (SSL_Heap.c), bound at compile time, so no
    allocation of Mbed TLS / TF-PSA-Crypto can reach the newlib heap. The budget keeps the memory of a session
    (which depends on the peer) away from the other users of the heap. A refused or failed allocation returns
    NULL: the call fails with an allocation error and only that session or check fails (D-15 A). Before,
    calloc() of the newlib heap halted the core on a failure (PICO_MALLOC_PANIC).
    The FreeRTOS heap suspends the scheduler: never called from an interrupt (Mbed TLS is used by tasks). */
#define MBEDTLS_PLATFORM_MEMORY
#include "SSL_Heap.h"
#define MBEDTLS_PLATFORM_CALLOC_MACRO   wiz_tls_calloc
#define MBEDTLS_PLATFORM_FREE_MACRO     wiz_tls_free
/*  Not defined (as in 3.6.5): MBEDTLS_HAVE_TIME, MBEDTLS_HAVE_TIME_DATE (no certificate validity
    period check), MBEDTLS_FS_IO, MBEDTLS_THREADING_C (every PK, X.509, TLS and PSA call is made with
    wiz_session_lock held, see SSLInterface.h) */

/* ---- Data formats and PK ---- */
#define MBEDTLS_MD_C
#define MBEDTLS_PK_C
#define MBEDTLS_PK_PARSE_C
#define MBEDTLS_PK_PARSE_EC_EXTENDED
#define MBEDTLS_ASN1_PARSE_C
#define MBEDTLS_ASN1_WRITE_C
#define MBEDTLS_BASE64_C
#define MBEDTLS_PEM_PARSE_C
/*  Not defined: MBEDTLS_PK_WRITE_C, MBEDTLS_PEM_WRITE_C, MBEDTLS_PKCS5_C (encrypted PKCS#8 keys),
    MBEDTLS_PK_PARSE_EC_COMPRESSED (not in 3.6.5 either) */

/* ---- PSA core and random generator ---- */
#define MBEDTLS_PSA_CRYPTO_C
#define MBEDTLS_CTR_DRBG_C
/*  Entropy: mbedtls_platform_get_entropy() in SSL_Random.c (RP2040 pico_rand, as mbedtls_hardware_poll()
    with 3.6.5). MBEDTLS_PSA_BUILTIN_GET_ENTROPY must stay undefined: it is only for Unix and Windows. */
#define MBEDTLS_PSA_DRIVER_GET_ENTROPY
/* Static key store as with 3.6.5 (no MBEDTLS_PSA_KEY_STORE_DYNAMIC), default size */
#define MBEDTLS_PSA_KEY_SLOT_COUNT 32
/*  The PSA core does not copy the input / output buffers of every call. Without this option each TLS
    record is copied through a heap buffer of up to the record size (about 33 KB transient per 16 KB
    record). Allowed here: one address space, no buffer shared with an untrusted party, and every PSA
    call (TLS records, PK, X.509) is made with wiz_session_lock held; the TLS record buffers belong to
    the session and are used only with this lock. Covered by the upstream CI
    (component_test_psa_assume_exclusive_buffers). */
#define MBEDTLS_PSA_ASSUME_EXCLUSIVE_BUFFERS
/*  Not defined: MBEDTLS_PSA_CRYPTO_STORAGE_C, MBEDTLS_PSA_ITS_FILE_C, MBEDTLS_PSA_KEY_STORE_DYNAMIC,
    MBEDTLS_PSA_STATIC_KEY_SLOTS, MBEDTLS_HMAC_DRBG_C, MBEDTLS_ENTROPY_NV_SEED, MBEDTLS_SELF_TEST,
    MBEDTLS_LMS_C, MBEDTLS_NIST_KW_C */

/* ---- Built-in drivers ---- */
#define MBEDTLS_HAVE_ASM
/*  1024 bytes (8192 bits) as in 3.6.5: needed by the TLS 1.3 groups ffdhe6144 / ffdhe8192, bignum
    mbedtls_mpi_exp_mod() rejects larger moduli. RSA stays limited to 4096 bits by PSA
    (PSA_VENDOR_RSA_MAX_KEY_BITS). The value also sizes stack buffers of the RSA operations (rsa.c,
    1 KB each); those run in the handshake, i.e. in seg_task (32 KB stack). */
#define MBEDTLS_MPI_MAX_SIZE 1024
/*  Not defined (as in 3.6.5): MBEDTLS_AESNI_C and MBEDTLS_AESCE_C (x86 / Armv8 only),
    MBEDTLS_ECP_NIST_OPTIM, MBEDTLS_AES_ROM_TABLES, MBEDTLS_PSA_P256M_DRIVER_ENABLED */

#endif /* W55_PSA_CRYPTO_CONFIG_H */
