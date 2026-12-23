/*
    file: SSL_Random.c
    description: entropy source of the PSA random generator (TF-PSA-Crypto MBEDTLS_PSA_DRIVER_GET_ENTROPY)
    author: peter
    company: wiznet
    data: 2015.11.26
*/

#include "SSL_Random.h"
#include "mbedtls/platform.h"   // Prototype of mbedtls_platform_get_entropy(), psa_driver_get_entropy_flags_t
#include "psa/crypto.h"         // PSA_ERROR_NOT_SUPPORTED


/*
    Entropy of the CTR_DRBG of the PSA core, read by psa_crypto_init() and by every reseed.
    pico_rand (get_rand_32(), seeded from the ROSC and other hardware sources) is treated as full entropy,
    the same assumption as mbedtls_hardware_poll() with Mbed TLS 3.6.5. TF-PSA-Crypto 1.1 accepts only
    full entropy: *estimate_bits must be 8 * output_size, otherwise the poll fails.
*/
int mbedtls_platform_get_entropy(psa_driver_get_entropy_flags_t flags, size_t *estimate_bits,
                                 unsigned char *output, size_t output_size) {
    // No flag is defined in TF-PSA-Crypto 1.1, unknown requests are refused
    if (flags != 0) {
        return PSA_ERROR_NOT_SUPPORTED;
    }
    if ((estimate_bits == NULL) || ((output == NULL) && (output_size > 0))) {
        return PSA_ERROR_INSUFFICIENT_ENTROPY;
    }
    for (size_t i = 0; i < output_size; i += 4) {
        uint32_t r = get_rand_32(); // pico_rand (ROSC-based)
        size_t copy = (output_size - i) < 4 ? (output_size - i) : 4;
        memcpy(output + i, &r, copy);
    }
    *estimate_bits = 8 * output_size;
    return 0;
}
