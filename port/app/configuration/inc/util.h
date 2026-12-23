#ifndef __UTILS_H
#define __UTILS_H

#include <stddef.h>
#include <stdint.h>

#define IPADDR_STR_MIN      7       // "0.0.0.0"
#define IPADDR_STR_MAX      15      // "255.255.255.255"
#define DNS_LABEL_MAX       63      // RFC 1035

#define htons(X)  (X)
#define ntohs(X)  (X)
#define htonl(X)  (X)
#define ntohl(X)  (X)

uint8_t is_macaddr(uint8_t* macstr, uint8_t* digitstr, uint8_t* mac);
uint8_t is_ipaddr(uint8_t * ipaddr, uint8_t * ret_ip);
uint8_t is_hexstr(uint8_t* hexstr);
uint8_t str_to_hex(uint8_t * str, uint8_t * hex, size_t hex_size);
uint8_t seg_copy_field(void * dst, size_t dst_size, const void * src, size_t src_len);
uint8_t is_domain_name(const uint8_t * domain, size_t len);
uint8_t is_hex(uint8_t hex);
void secure_zero(void * buf, size_t len);
uint8_t secure_pw_equal(const uint8_t * input, size_t input_len, const char * secret, size_t secret_size);
void _mid(char* src, char* s1, char* s2, char* sub);

#endif
