/*
    dnsHandler.c

    Created on: Jan 19, 2021
        Author: Hoon-Mac
*/

#include <string.h>

#include "ConfigData.h"
#include "wizchip_conf.h"
#include "socket.h"

#include "dns.h"
#include "dnsMessage.h"
#include "dhcp.h"
#include "dnsHandler.h"
#include "common.h"
#include "port_common.h"
#include "timerHandler.h"
#include "seg.h"
#include "deviceHandler.h"
#include "netHandler.h"
#include "WIZ5XXSR-RP_Debug.h"

#define DNS_MSG_BUF_SIZE    512     // The maximum size of the DNS message by UDP

time_t (*getTick)(void);
static uint8_t dns_state = STATE_DNS_STOP;

static uint8_t dns_sock;            // Socket of the query
static uint8_t * dns_msg;           // Message buffer of DNS_MSG_BUF_SIZE bytes

/* DNS CLIENT INIT */
void DNS_init_handler(uint8_t s, uint8_t * buf, time_t (*tickFunc)(void)) {

    dns_sock = s;
    dns_msg = buf;

    getTick = tickFunc;
    dns_state = STATE_DNS_INIT;
}


/**
    @brief Receive one datagram and check that it comes from the DNS server
    @return The length of the datagram in dns_msg, 0: ignored
*/
static int32_t recv_dns_response(const uint8_t * dns_ip) {
    uint8_t ip[4] = {0, };
    uint8_t tmp[32], tmp_ip[4];
    uint16_t port = 0;
    uint16_t tmp_port;
    uint16_t remain = 0;
    int32_t rlen;

    rlen = recvfrom(dns_sock, dns_msg, DNS_MSG_BUF_SIZE, ip, &port);
    if (rlen < 0) {
        return 0;
    }
#ifdef _DNS_DEBUG_
    printf("> Receive DNS message from %d.%d.%d.%d(%d). len = %ld\r\n", ip[0], ip[1], ip[2], ip[3], port, rlen);
#endif

    // Drop the rest of the datagram, the next call has to start from the next datagram
    getsockopt(dns_sock, SO_REMAINSIZE, (void *)&remain);
    while (remain > 0) {
        if (recvfrom(dns_sock, tmp, (remain > sizeof(tmp)) ? sizeof(tmp) : remain, tmp_ip, &tmp_port) <= 0) {
            break;
        }
        getsockopt(dns_sock, SO_REMAINSIZE, (void *)&remain);
    }

    if ((rlen < DNSMSG_HDR_LEN) || memcmp(ip, dns_ip, sizeof(ip)) || (port != IPPORT_DOMAIN)) {
        return 0;
    }
    return rlen;
}

int8_t DNS_run_handler(uint8_t * dns_ip, uint8_t * name, uint8_t * ip_from_dns, uint32_t timeout) {
    static uint32_t tickStart;
    static uint16_t query_id;

    int8_t ret = DNS_RET_RUNNING;
    int8_t parsed;
    uint8_t ip[4] = {0, };
    int16_t len;
    int32_t rlen;

    if (dns_state == STATE_DNS_STOP) {
        return DNS_RET_STOPPED;
    }

    switch (dns_state) {
    case STATE_DNS_INIT:
        socket(dns_sock, Sn_MR_UDP, 0, 0x00);
        dns_state = STATE_DNS_SEND_QUERY;
        break;

    case STATE_DNS_SEND_QUERY:
        query_id = (uint16_t)get_rand_32();     // The ID of the query must not be predictable
        len = dnsmsg_make_query(query_id, (const char *)name, dns_msg, DNS_MSG_BUF_SIZE);
        if (len < 0) {
            // Not a valid host name: no query is sent
            ret = DNS_RET_FAILED;
            dns_state = STATE_DNS_DONE;
            break;
        }
        sendto(dns_sock, dns_msg, (uint16_t)len, dns_ip, IPPORT_DOMAIN);
#ifdef _DNS_DEBUG_
        printf("> DNS Query to DNS Server : %d.%d.%d.%d\r\n", dns_ip[0], dns_ip[1], dns_ip[2], dns_ip[3]);
#endif

        tickStart = (uint32_t)getTick();
        dns_state = STATE_DNS_RECV_RESPONSE;
        break;

    case STATE_DNS_RECV_RESPONSE:
        if (getSn_RX_RSR(dns_sock) > 0) {
            // The datagrams of the other hosts and the replies to other queries are ignored
            rlen = recv_dns_response(dns_ip);
            parsed = (rlen > 0) ? dnsmsg_parse_reply(dns_msg, (uint16_t)rlen, query_id, (const char *)name, ip) : DNSMSG_IGNORE;
            if (parsed != DNSMSG_IGNORE) {
                // The answer without an address (e.g., no data) is not a success
                if ((parsed > 0) && (ip[0] || ip[1] || ip[2] || ip[3])) {
                    memcpy(ip_from_dns, ip, sizeof(ip));
                    ret = DNS_RET_SUCCESS;
                } else {
                    ret = DNS_RET_FAILED;
                }
                dns_state = STATE_DNS_DONE;
                break;
            }
        }

        // timeout checker
        if (((uint32_t)getTick() - tickStart) >= timeout) {
            dns_state = STATE_DNS_DONE;
            ret = DNS_RET_TIMEOUT;
        }
        break;

    case STATE_DNS_DONE:
        tickStart = 0;
        close(dns_sock);
        dns_state = STATE_DNS_STOP;
        break;

    default:
        break;
    }

    return ret;
}


/*  The resolver of the remote host name (T-0608, Q-02 A). The services don't wait for it: net_status_task calls
    dns_resolver_service() while the IP is up, one query at a time on socket 3 (shared with DHCP and the firmware update),
    retried after 1 s, 2 s, 4 s ... at most 30 s. The result is valid only for the domain name and the DNS server it was
    resolved with: A change of either (SEGCP, web, DHCP) is never answered with the old address. */
#define DNS_RETRY_MIN_MS        1000
#define DNS_RETRY_MAX_MS        30000
#define DNS_RETRY_LIMIT         3           // Without __USE_DNS_INFINITE_LOOP__: The failures until the next reset

static struct {
    uint8_t valid;                          // ip is the address of domain by server
    uint8_t stopped;                        // DNS_RETRY_LIMIT reached (without __USE_DNS_INFINITE_LOOP__)
    uint8_t failures;
    uint8_t ip[4];
    uint8_t server[4];                      // The target of the last query
    char domain[DNS_DOMAIN_SIZE];
    uint32_t backoff_ms;
    TickType_t next_try;
} dns_res;

// The current setting is the target of the resolver (called in the critical section)
static uint8_t dns_resolver_match(const char * domain, const uint8_t * server) {
    return (strncmp(dns_res.domain, domain, sizeof(dns_res.domain)) == 0) && (memcmp(dns_res.server, server, sizeof(dns_res.server)) == 0);
}

// Link up, W5500 recovery: The name is resolved again
void dns_resolver_reset(void) {
    TickType_t now = xTaskGetTickCount();

    taskENTER_CRITICAL();
    dns_res.valid = 0;
    dns_res.stopped = 0;
    dns_res.failures = 0;
    dns_res.backoff_ms = DNS_RETRY_MIN_MS;
    dns_res.next_try = now;
    flag_process_dns_success = OFF;
    taskEXIT_CRITICAL();
}

/**
    @brief The address of the remote host name for the current domain name and DNS server
    @return 1: ip is set / 0: not resolved (yet), the connection must not use any other address
*/
uint8_t dns_resolver_get(uint8_t * ip) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint8_t ok;

    taskENTER_CRITICAL();
    ok = dns_res.valid && dns_resolver_match(dev_config->network_connection.dns_domain_name, dev_config->network_option.dns_server_ip);
    if (ok) {
        memcpy(ip, dns_res.ip, sizeof(dns_res.ip));
    }
    taskEXIT_CRITICAL();
    return ok;
}

static int8_t dns_query(const uint8_t * server, uint8_t * domain, uint8_t * ip_from_dns, uint32_t timeout);

// net_status_task, while the IP is up: At most one query of up to DNS_WAIT_TIME * 300 ms
void dns_resolver_service(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    char domain[DNS_DOMAIN_SIZE];
    uint8_t server[4];
    uint8_t ip[4];
    uint8_t run;
    uint8_t stored = 0;
    uint32_t delay_ms = 0;
    TickType_t now = xTaskGetTickCount();
    int8_t ret;

    if ((dev_config->network_connection.dns_use != ENABLE) || (dev_config->network_connection.working_mode == TCP_SERVER_MODE)) {
        // Not needed now: A later use starts again (no old result shown as the remote IP, no old retry time)
        taskENTER_CRITICAL();
        dns_res.valid = 0;
        memset(dns_res.domain, 0x00, sizeof(dns_res.domain));
        memset(dns_res.server, 0x00, sizeof(dns_res.server));
        taskEXIT_CRITICAL();
        return;
    }
    memcpy(domain, dev_config->network_connection.dns_domain_name, sizeof(domain));
    memcpy(server, dev_config->network_option.dns_server_ip, sizeof(server));

    taskENTER_CRITICAL();
    if (!dns_resolver_match(domain, server)) {
        // A new name or DNS server: The result and the retry interval of the previous one are dropped
        dns_res.valid = 0;
        dns_res.stopped = 0;
        dns_res.failures = 0;
        dns_res.backoff_ms = DNS_RETRY_MIN_MS;
        dns_res.next_try = now;
        memcpy(dns_res.domain, domain, sizeof(dns_res.domain));
        memcpy(dns_res.server, server, sizeof(dns_res.server));
        flag_process_dns_success = OFF;
    }
    run = !dns_res.valid && !dns_res.stopped && ((int32_t)(now - dns_res.next_try) >= 0);
    taskEXIT_CRITICAL();

    // No name (RH empty): nothing to resolve. A damaged name (no end) is never used to make the query.
    if (!run || (domain[0] == 0)) {
        return;
    }
    if (strnlen(domain, sizeof(domain)) >= sizeof(domain)) {
        PRT_ERR(" - DNS Failed, invalid domain name\r\n");
        ret = FALSE;
    } else if (!net_sock3_take()) {
        // The firmware update owns socket 3: Tried again later, not counted as a failure
        taskENTER_CRITICAL();
        dns_res.next_try = now + pdMS_TO_TICKS(DNS_RETRY_MIN_MS);
        taskEXIT_CRITICAL();
        return;
    } else {
        ret = dns_query(server, (uint8_t *)domain, ip, (DNS_WAIT_TIME * 300));
        net_sock3_give();
    }

    now = xTaskGetTickCount();
    taskENTER_CRITICAL();
    if (ret == DNS_RET_SUCCESS) {
        dns_res.valid = 1;
        memcpy(dns_res.ip, ip, sizeof(dns_res.ip));
        dns_res.failures = 0;
        dns_res.backoff_ms = DNS_RETRY_MIN_MS;
        // Shown as the remote IP as before, only while the setting is still the one resolved
        if ((dev_config->network_connection.dns_use == ENABLE) &&
                dns_resolver_match(dev_config->network_connection.dns_domain_name, dev_config->network_option.dns_server_ip)) {
            memcpy(dev_config->network_connection.remote_ip, ip, sizeof(dev_config->network_connection.remote_ip));
            flag_process_dns_success = ON;
            stored = 1;
        }
    } else {
        if (dns_res.failures < 0xFF) {
            dns_res.failures++;
        }
        delay_ms = dns_res.backoff_ms;
        dns_res.next_try = now + pdMS_TO_TICKS(delay_ms);
        dns_res.backoff_ms = ((dns_res.backoff_ms * 2) > DNS_RETRY_MAX_MS) ? DNS_RETRY_MAX_MS : (dns_res.backoff_ms * 2);
#ifndef __USE_DNS_INFINITE_LOOP__
        if (dns_res.failures >= DNS_RETRY_LIMIT) {
            dns_res.stopped = 1;
        }
#endif
    }
    taskEXIT_CRITICAL();

    if (stored) {
        display_Dev_Info_dns();
    } else if (ret != DNS_RET_SUCCESS) {
        PRT_ERR(" - DNS Failed, retry in %lu ms\r\n", (unsigned long)delay_ms);
    }
}

int8_t get_ipaddr_from_dns(uint8_t * domain, uint8_t * ip_from_dns, uint32_t timeout) {
    DevConfig *dev_config = get_DevConfig_pointer();

    return dns_query(dev_config->network_option.dns_server_ip, domain, ip_from_dns, timeout);
}

// One query, the result is written to ip_from_dns only on the success
static int8_t dns_query(const uint8_t * server, uint8_t * domain, uint8_t * ip_from_dns, uint32_t timeout) {
    int8_t ret;
    uint8_t *temp_buf;
    uint8_t dns_ip[4];

    memcpy(dns_ip, server, sizeof(dns_ip));
    temp_buf = pvPortMalloc(DNS_MSG_BUF_SIZE);
    if (temp_buf == NULL) {
        PRT_ERR(" - DNS: Memory allocation failed\r\n");
        return FALSE;
    }
    memset(temp_buf, 0x00, DNS_MSG_BUF_SIZE);

    DNS_init_handler(SOCK_DNS, temp_buf, millis);

    do {
        ret = DNS_run_handler(dns_ip, domain, ip_from_dns, timeout);
        if (ret == DNS_RET_RUNNING) {
            vTaskDelay(1);  // The response is awaited without the CPU
        }
    } while (ret == DNS_RET_RUNNING);

    // The socket is shared with the DHCP client, it must not be used with the port of the DNS query
    if (getSn_SR(SOCK_DNS) == SOCK_UDP) {
        close(SOCK_DNS);
    }
    dns_state = STATE_DNS_STOP;

    vPortFree(temp_buf);
    if (ret == DNS_RET_SUCCESS) {
        PRT_INFO(" - DNS: [%s] Get Server IP - %d.%d.%d.%d\r\n", domain, ip_from_dns[0], ip_from_dns[1], ip_from_dns[2], ip_from_dns[3]);
    } else {
        PRT_ERR(" - DNS: [%s] DNS failed (%d)\r\n", domain, ret);
        ret = FALSE; // DNS failed
    }
    return ret;
}



