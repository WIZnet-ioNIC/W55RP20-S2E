#ifndef NETHANDLER_H_
#define NETHANDLER_H_

typedef enum {
    NET_LINK_DISCONNECTED = 0,
    NET_LINK_CONNECTED,
    NET_IP_UP,
} NetStatus;

#define DHCP_RETRY_COUNT 2
#define NET_TCP_RTR_100US 2000  // TCP retransmission time (RTR) in 100us units, the value of set_W5X00_NetTimeout() (App.c)
NetStatus get_net_status(void);
void net_status_task(void *argument);

uint8_t set_stop_dhcp_flag(uint8_t flag);
uint8_t get_stop_dhcp_flag(void);
// Socket 3 is shared by DHCP and DNS (net_status_task) and the firmware update (SEGCP task)
uint8_t net_sock3_take(void);
void net_sock3_give(void);
uint8_t net_sock3_claim_for_fwup(void);
int8_t process_dhcp(void);
void wizchip_recovery(uint8_t working_mode);

#endif /* NETHANDLER_H_ */
