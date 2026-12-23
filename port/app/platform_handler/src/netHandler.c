
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>

#include "port_common.h"
#include "netHandler.h"
#include "deviceHandler.h"
#include "dnsHandler.h"
#include "common.h"
#include "ConfigData.h"
#include "wizchip_conf.h"
#include "dhcp.h"
#include "dhcp_cb.h"
#include "seg.h"
#include "WIZ5XXSR-RP_Debug.h"
#include "socket.h"
#include "w5x00_spi.h"
#include "w5x00_gpio_irq.h"

#include "gpioHandler.h"

extern xSemaphoreHandle net_segcp_udp_sem;
extern xSemaphoreHandle net_segcp_tcp_sem;
extern xSemaphoreHandle net_http_webserver_sem;
extern xSemaphoreHandle net_seg_sem;
extern xSemaphoreHandle net_seg_u2e_sem;

extern uint8_t g_send_buf[DATA_BUF_SIZE];

// The MQTT receive buffer must not be shared, the DHCP messages are received during the MQTT session
static uint8_t dhcp_buf[DATA_BUF_SIZE];

NetStatus g_net_status = NET_LINK_DISCONNECTED;

uint8_t flag_process_dhcp_success = OFF;
uint8_t flag_dhcp_stop = OFF;
uint8_t flag_process_dns_success = OFF;

// NET_IP_UP: DHCP_run() and the link check as before, the DNS resolver of the data connection more often (T-0608)
#define NET_IP_UP_PERIOD_MS         2000
#define NET_DNS_POLL_MS             100
// The firmware update waits for the end of a DHCP or DNS exchange on socket 3. The longest one: a blocking sendto() waits
// for the ARP up to RTR x (RCR + 1) (W5500), then the DNS response up to 900 ms or the DHCP decline up to 2 s (margin).
#define NET_SOCK3_MARGIN_MS         3000

static volatile uint8_t net_sock3_busy;     // net_status_task uses socket 3 (DHCP_run(), DNS query)

NetStatus get_net_status(void) {
    return g_net_status;
}

void net_status_task(void *argument) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint8_t phylink_count;
    int ret;
    TickType_t next_period = 0;

    while (1) {
        switch (g_net_status) {
        case NET_LINK_DISCONNECTED:
            phylink_count = 0;
            while (check_phylink_status() == PHY_LINK_OFF) {
                vTaskDelay(100);
                phylink_count++;
                if (phylink_count == 50) {
                    phylink_count = 0;
                    PRT_INFO("NET_LINK_DISCONNECTED\r\n");
                    wizchip_recovery(dev_config->network_connection.working_mode);
                }
            }
            g_net_status = NET_LINK_CONNECTED;
            break;

        case NET_LINK_CONNECTED:
            xSemaphoreGive(net_segcp_udp_sem);
            if (dev_config->network_option.dhcp_use) {
                set_stop_dhcp_flag(0);
                //PRT_INFO("DHCP waiting 3 seconds...\r\n");
                //vTaskDelay(3000); // Wait for 3 seconds before starting DHCP
                if (process_dhcp() == DHCP_IP_LEASED) { // DHCP success
                    flag_process_dhcp_success = ON;
                } else {  // DHCP failed
                    //dev_config->network_option.dhcp_use = 0;
                    //Net_Conf(); // Set default static IP settings
                    PRT_ERR("NET_LINK_CONNECTED DHCP Failed\r\n");
                    wizchip_recovery(dev_config->network_connection.working_mode);
                    break;
                }
            }
            display_Net_Info();
            display_Dev_Info_dhcp();

            // T-0608 (Q-02 A): The services start at once, the remote host name is resolved while the IP is up
            dns_resolver_reset();
            g_net_status = NET_IP_UP;
            xSemaphoreGive(net_seg_sem);
            xSemaphoreGive(net_segcp_tcp_sem);
            xSemaphoreGive(net_http_webserver_sem);
            xSemaphoreGive(net_seg_u2e_sem);
            break;

        case NET_IP_UP:
            next_period = xTaskGetTickCount();  // At once, then every NET_IP_UP_PERIOD_MS
            while (1) {
                if ((int32_t)(xTaskGetTickCount() - next_period) >= 0) {
                    next_period = xTaskGetTickCount() + pdMS_TO_TICKS(NET_IP_UP_PERIOD_MS);
                    if (flag_process_dhcp_success == ON) {
                        if (net_sock3_take()) {     // Not while the firmware update owns socket 3
                            ret = DHCP_run();
                            net_sock3_give();
                            // ioLibrary v3.3.0: DHCP_IP_LOST (NAK or lease expired), the address is already 0.0.0.0
                            if ((ret == DHCP_FAILED) || (ret == DHCP_IP_LOST)) {
                                PRT_ERR("NET_IP_UP DHCP Failed (%d)\r\n", ret);
                                wizchip_recovery(dev_config->network_connection.working_mode);
                                request_socket_termination();   // Closed by seg_task, this task doesn't wait for seg_critical_sem
                                break;
                            }
                        }
                    }
                    if (check_phylink_status() == PHY_LINK_OFF) {
#if 1   //restore status
                        PRT_ERR("NET_IP_UP PHY_LINK_OFF\r\n");
                        wizchip_recovery(dev_config->network_connection.working_mode);
                        if (get_device_status() != ST_ATMODE) {
                            set_device_status(ST_OPEN);
                        }
                        //process_socket_termination(SEG_DATA0_SOCK, SOCK_TERMINATION_DELAY, TRUE);
#else   //device reset
                        device_raw_reboot();
#endif
                        break;
                    }
                }
                dns_resolver_service();     // At most one query (900 ms)
                vTaskDelay(pdMS_TO_TICKS(NET_DNS_POLL_MS));
            }
            break;
        }
        vTaskDelay(10);
    }
}

uint8_t set_stop_dhcp_flag(uint8_t flag) { //0:start, 1:stop
    flag_dhcp_stop = flag;
}

uint8_t get_stop_dhcp_flag(void) {
    return flag_dhcp_stop;
}

// net_status_task: return 1 when socket 3 may be used now (net_sock3_give() after the use), 0 while the firmware update owns it
uint8_t net_sock3_take(void) {
    uint8_t ok;

    taskENTER_CRITICAL();
    ok = (flag_dhcp_stop == 0);
    if (ok) {
        net_sock3_busy = 1;
    }
    taskEXIT_CRITICAL();
    return ok;
}

void net_sock3_give(void) {
    net_sock3_busy = 0;
}

/*  The firmware update (SEGCP task) takes socket 3: DHCP and DNS stop, the exchange in progress ends first. A DNS query
    re-opens and closes socket 3: Used together with the update, either of them ends the other.
    return 1: socket 3 is owned by the update, released by set_stop_dhcp_flag(0) after its last use
           0: still in use by DHCP / DNS, the update must not touch socket 3 (DHCP / DNS continue) */
uint8_t net_sock3_claim_for_fwup(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint32_t wait_ms = ((uint32_t)(NET_TCP_RTR_100US / 10) * ((uint32_t)dev_config->network_option.tcp_rcr_val + 1)) + NET_SOCK3_MARGIN_MS;
    TickType_t start = xTaskGetTickCount();

    taskENTER_CRITICAL();
    flag_dhcp_stop = 1;
    taskEXIT_CRITICAL();
    while (net_sock3_busy && ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(wait_ms))) {
        vTaskDelay(1);
    }
    if (net_sock3_busy) {
        taskENTER_CRITICAL();
        flag_dhcp_stop = 0;
        taskEXIT_CRITICAL();
        PRT_ERR(" > Socket 3 is still used by DHCP / DNS\r\n");
        return 0;
    }
    return 1;
}

int8_t process_dhcp(void) {
    uint8_t ret = 0;
    uint8_t dhcp_retry = 0;

    PRT_DHCP(" - DHCP Client running\r\n");

    close(SOCK_DHCP);
    DHCP_init(SOCK_DHCP, dhcp_buf);
    reg_dhcp_cbfunc(w5x00_dhcp_assign, w5x00_dhcp_assign, w5x00_dhcp_conflict);    // No W5500 reset on a conflict
    if (get_device_status() != ST_ATMODE) {
        set_device_status(ST_UPGRADE);
    }
    while (1) {
        ret = DHCP_run();
        vTaskDelay(10);

        if (ret == DHCP_IP_LEASED) {
            PRT_DHCP(" - DHCP Success\r\n");
            break;
        } else if (ret == DHCP_FAILED) {
            dhcp_retry++;
            if (dhcp_retry <= DHCP_RETRY_COUNT) {
                PRT_DHCP(" - DHCP Timeout occurred and retry [%d]\r\n", dhcp_retry);
            }
        }

        if (dhcp_retry > DHCP_RETRY_COUNT) {
#ifndef __USE_DHCP_INFINITE_LOOP__
            PRT_DHCP(" - DHCP Failed\r\n\r\n");
            DHCP_stop();
            break;
#else // If DHCP allocation failed, process_dhcp() function will try to DHCP steps again.
            PRT_DHCP(" - DHCP Failed, Reboot...\r\n\r\n");
            device_raw_reboot();
            //            DHCP_init(SOCK_DHCP, g_recv_mqtt_buf);
            //            dhcp_retry = 0;
#endif
        }
    }
    if (get_device_status() != ST_ATMODE) {
        set_device_status(ST_OPEN);
    }

    return ret;
}

// The reset of the W5500 restores the reset values of RTR / RCR: The settings of the boot are applied again
static void net_apply_tcp_timeout(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    wiz_NetTimeout net_timeout;

    net_timeout.retry_cnt = dev_config->network_option.tcp_rcr_val;
    net_timeout.time_100us = NET_TCP_RTR_100US;
    wizchip_settimeout(&net_timeout);
}

void wizchip_recovery(uint8_t working_mode) {
    PRT_INFO("W5500 RESET\r\n");

    g_net_status = NET_LINK_DISCONNECTED;
    dns_resolver_reset();
    flag_process_dhcp_success = OFF;

    wizchip_reset();
    wizchip_initialize();
    Net_Conf();
    net_apply_tcp_timeout();

    switch (working_mode) {
    case TCP_CLIENT_MODE:
    case TCP_SERVER_MODE:
    case TCP_MIXED_MODE:
    case SSL_TCP_CLIENT_MODE:
    case UDP_MODE:
        wizchip_gpio_interrupt_initialize(SEG_DATA0_SOCK, SIK_RECEIVED);
        break;
    }
}