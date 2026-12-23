#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include "util.h"


uint8_t is_ipaddr(uint8_t * ipaddr, uint8_t * ret_ip) {
    uint8_t ip[4] = {0, };
    uint8_t octet = 0;
    uint8_t digits = 0;
    uint16_t tval = 0;
    size_t i;
    // Bounded scan: The shortest form is "0.0.0.0" and the longest form is "255.255.255.255".
    size_t len = strnlen((char *)ipaddr, IPADDR_STR_MAX + 1);

    if (len > IPADDR_STR_MAX || len < IPADDR_STR_MIN) {
        return 0;
    }

    for (i = 0; i < len; i++) {
        if (isdigit(ipaddr[i])) {
            if (++digits > 3) {
                return 0;
            }
            tval = (tval * 10) + (ipaddr[i] - '0');
            if (tval > 255) {
                return 0;
            }
        } else if (ipaddr[i] == '.') {
            if (digits == 0 || octet >= 3) {
                return 0;
            }
            ip[octet++] = (uint8_t)tval;
            tval = 0;
            digits = 0;
        } else {
            return 0;
        }
    }

    if (digits == 0 || octet != 3) {
        return 0;
    }
    ip[octet] = (uint8_t)tval;

    // The destination is updated only after the whole string has been validated.
    memcpy(ret_ip, ip, sizeof(ip));

    return 1;
}


uint8_t is_hexstr(uint8_t * hexstr) {
    size_t i = 0;
    size_t len = strlen((char *)hexstr);

    for (i = 0; i < len; i++) {
        if (!isxdigit(hexstr[i])) {
            return 0;
        }
    }
    return 1;
}


uint8_t is_hex(uint8_t hex) {
    uint8_t ret = hex;

    if (hex < 0x11) {
        return 0xFF;
    }

    if (isdigit(hex)) {
        ret = hex - '0';
    } else if (hex > '\'' && hex < 'g') {
        ret = hex - 'a' + 0x10;
    } else if (hex > '@'  && hex > 'G') {
        ret = hex - 'A' + 0x10;
    }

    return ret;
}


uint8_t is_macaddr(uint8_t * macstr, uint8_t * digitstr, uint8_t * mac) {
    uint8_t tmp_mac[6];
    uint8_t tmp_hexstr[4];
    uint8_t i = 0;
    size_t len = strlen((char *)macstr);

    if (macstr[0] == 0 || len != 17) {
        return 0;
    }

    for (i = 0; i < 6; i++) {
        memcpy(tmp_hexstr, macstr + i * 3, 3);
        if (tmp_hexstr[2] == 0 || strchr((char *)digitstr, tmp_hexstr[2])) {
            tmp_hexstr[2] = 0;
            if (is_hexstr(tmp_hexstr)) {
                str_to_hex(tmp_hexstr, &tmp_mac[i], sizeof(tmp_mac[i]));
            } else {
                return 0;
            }
        } else {
            return 0;
        }
    }
    memcpy(mac, tmp_mac, sizeof(tmp_mac));
    return 1;
}


uint8_t str_to_hex(uint8_t * str, uint8_t * hex, size_t hex_size) {
    size_t i;
    size_t hexcnt = 0;
    uint8_t hn, ln;
    uint8_t str_tmp[2];
    size_t len = strlen((char *)str);

    if ((len == 0) || (len & 0x01) || (len > hex_size * 2)) {
        return 0;
    }

    if (!is_hexstr(str)) {
        return 0;
    }

    for (i = 0; i < len; i += 2) {
        //Convert each character to uppercase
        str_tmp[0] = (uint8_t)toupper(str[i]);
        str_tmp[1] = (uint8_t)toupper(str[i + 1]);

        hn = str_tmp[0] > '9' ? (str_tmp[0] - 'A' + 10) : (str_tmp[0] - '0');
        ln = str_tmp[1] > '9' ? (str_tmp[1] - 'A' + 10) : (str_tmp[1] - '0');

        hex[hexcnt++] = (hn << 4) | ln;
    }

    return 1;
}


/**
    @brief Copy a string field with the destination size.
    @param dst The destination field
    @param dst_size The size of the destination field including the null terminator
    @param src The source string
    @param src_len The length of the source string (without the null terminator)
    @return 1: Success / 0: The source doesn't fit, the destination is not changed
*/
uint8_t seg_copy_field(void * dst, size_t dst_size, const void * src, size_t src_len) {
    if (src_len >= dst_size) {
        return 0;
    }

    memcpy(dst, src, src_len);
    ((uint8_t *)dst)[src_len] = 0;

    return 1;
}


/**
    @brief Check the domain name before it is stored or used for the DNS query.
    @param domain The domain name
    @param len The length of the domain name
    @return 1: Valid / 0: Invalid character or invalid label length
*/
uint8_t is_domain_name(const uint8_t * domain, size_t len) {
    size_t i;
    size_t label_len = 0;
    uint8_t dotcnt = 0;
    uint8_t numeric = 1;

    if (len == 0) {
        return 0;
    }

    for (i = 0; i < len; i++) {
        if (domain[i] == '.') {
            if (label_len == 0) {
                return 0;
            }
            label_len = 0;
            dotcnt = 1;
        } else if (isalnum(domain[i]) || (domain[i] == '-') || (domain[i] == '_')) {
            if (++label_len > DNS_LABEL_MAX) {
                return 0;
            }
            if (!isdigit(domain[i])) {
                numeric = 0;
            }
        } else {
            return 0;
        }
    }

    // A malformed IP address is not a domain name, e.g., "192.168.11.3."
    if (dotcnt && numeric) {
        return 0;
    }

    return 1;
}


/**
    @brief Clear a buffer which may hold a secret (key, password). The stores are done through a volatile pointer,
           the compiler can't remove them even when the buffer is freed or goes out of scope right after.
    @param buf The buffer
    @param len The length of the buffer
*/
void secure_zero(void * buf, size_t len) {
    volatile uint8_t * p = (volatile uint8_t *)buf;

    while (len > 0) {
        *p++ = 0;
        len--;
    }
}


/**
    @brief Compare a received password with the stored one. The result is the same as
           (input_len == strnlen(secret, secret_size)) && (memcmp(input, secret, input_len) == 0).
           All secret_size bytes of the secret are read every time, the time depends only on input_len and secret_size,
           not on the contents or the length of the secret. Only input_len bytes of the input are read.
    @param input The received password, it doesn't have to be terminated
    @param input_len The length of the received password
    @param secret The stored password field, terminated within secret_size bytes or exactly secret_size bytes long
    @param secret_size The size of the stored password field
    @return 1: Equal / 0: Different
*/
uint8_t secure_pw_equal(const uint8_t * input, size_t input_len, const char * secret, size_t secret_size) {
    const volatile uint8_t * s = (const volatile uint8_t *)secret;
    uint8_t diff = 0;
    uint8_t c;
    uint8_t zero;
    size_t i;

    // The stored password can't be longer than its field, only the public length of the input is checked here
    if (input_len > secret_size) {
        return 0;
    }

    for (i = 0; i < secret_size; i++) {
        c = s[i];
        zero = (uint8_t)(((uint32_t)c - 1u) >> 8);  // 0xFF: c == 0, 0x00: c != 0 (without a branch)
        if (i < input_len) {                         // The branch depends only on the public input length
            diff |= (uint8_t)(c ^ input[i]);
            diff |= zero;                            // The secret is shorter than the input
        } else if (i == input_len) {
            diff |= (uint8_t)~zero;                  // The secret is longer than the input
        }
    }

    return (uint8_t)(diff == 0);
}


/**
    @brief Check strings and then execute callback function by each string.
    @param src The information of URI
    @param s1 The start string to be researched
    @param s2 The end string to be researched
    @param sub The string between s1 and s2
    @return The length value atfer working
*/
void _mid(char* src, char* s1, char* s2, char* sub) {
    char* sub1;
    char* sub2;
    uint16_t n;

    sub1 = strstr((char*)src, (char*)s1);
    sub1 += strlen((char*)s1);
    sub2 = strstr((char*)sub1, (char*)s2);

    n = sub2 - sub1;
    strncpy((char*)sub, (char*)sub1, n);
    sub[n] = '\0';
}
