/*
    file: SSL_Random.h
    description: entropy source of the PSA random generator (TF-PSA-Crypto MBEDTLS_PSA_DRIVER_GET_ENTROPY)
    author: peter
    company: wiznet
    data: 2015.11.26
*/


#ifndef __SSL_RANDOM_H_
#define __SSL_RANDOM_H_

#include <stdio.h>
#include <string.h>
#include "port_common.h"

/*
    The entropy callback is declared by mbedtls/platform.h:
    int mbedtls_platform_get_entropy(psa_driver_get_entropy_flags_t flags, size_t *estimate_bits,
                                     unsigned char *output, size_t output_size);
    It is called by the PSA random generator only (psa_crypto_init(), reseed), never by the application.
*/

#endif
