#ifndef SEG_H_
#define SEG_H_

#include <stdint.h>
#include "common.h"
#include "WIZnet_board.h"
#include "port_common.h"
#include "mqtt_transport_interface.h"

#define _SEG_DEBUG_


///////////////////////////////////////////////////////////////////////////////////////////////////////

#define SEG_DATA0_UART      DATA0_UART_PORTNUM // Data UART selector
#define SEG_DEBUG_UART      DEBUG_UART_PORTNUM // Debug UART

#define SEG_DATA_BUF_SIZE   4096 // UART Ring buffer size

///////////////////////////////////////////////////////////////////////////////////////////////////////
#define SOCK_TERMINATION_DELAY 10 //ms
#define SOCK_TERMINATION_REBOOT 2           // The parameter 'mutex' of process_socket_termination(), used only before the reboot
#define SOCK_TERMINATION_REBOOT_WAIT 3000   //ms

#define DEFAULT_MODESWITCH_INTER_GAP        500 // 500ms (0.5sec)

//#define MIXED_CLIENT_INFINITY_CONNECT
#ifndef MIXED_CLIENT_INFINITY_CONNECT
#define MIXED_CLIENT_LIMITED_CONNECT    //  TCP_MIXED_MODE: TCP CLIENT - limited count of connection retries
#define MAX_RECONNECTION_COUNT          10
#endif

#define MAX_CONNECTION_AUTH_TIME            5000 // 5000ms (5sec)
#define SEG_CLOSE_WAIT_TIMEOUT_MS           10000 // Waiting time to transfer the received data after the peer closed the connection
#define SEG_TLS_INIT_RETRY_MIN_MS           1000  // The TLS initialization failed: retried after the reconnection interval, at least this time

// T-0704, Q-03, T-0706: The data socket is never waited for with seg_critical_sem held
#define SEG_SERVER_SOCK_FLAG                SF_IO_NONBLOCK // TCP server data socket: non-blocking, the delayed ACK is not changed (no SF_TCP_NODELAY)
#define SEG_DISCON_TIMEOUT_MS               3000  // Graceful close: waiting time for the peer to finish the connection, then the socket is closed
#define SEG_SEND_STALL_TIMEOUT_MS           5000  // TCP server: no progress of the sending for this time, the session is closed
#define SEG_SPI_SEND_WAIT_MS                100   // SPI: The data written by the master is answered (ACK / NACK) within this time
#define SEG_U2E_RETRY_MS                    2     // The busy sending is retried after this time, without the lock
#define SEG_RX_LOCK_WAIT_MS                 50    // seg_rx_lock: the readers hold it for one read only
#define SEG_TERM_LOCK_WAIT_MS               1000  // process_socket_termination(TRUE): waiting time for seg_critical_sem
#define SEG_CONNECT_MARGIN_MS               500   // TCP client / mixed: the connection is given up this time after the timeout of the chip
#define SEG_SOCK_DEFERRED                   (-100) // The socket is not opened in this pass, a reader holds seg_rx_lock

///////////////////////////////////////////////////////////////////////////////////////////////////////

#ifndef DATA_BUF_SIZE
#define DATA_BUF_SIZE           2048
#endif

#define SEG_DISABLE                 0
#define SEG_ENABLE                  1

#define SEG_KILOBYTE                   (1024)
#define SEG_MEGABYTE                   (SEG_KILOBYTE * 1024)

extern uint8_t opmode;
extern uint8_t flag_process_dhcp_success;
extern uint8_t flag_process_dns_success;
extern char * str_working[];
extern int u2e_size;
extern int e2u_size;

typedef enum {SEG_UART_RX, SEG_UART_TX, SEG_ETHER_RX, SEG_ETHER_TX, SEG_ALL} teDATADIR;
typedef enum {
    SEG_DEBUG_DISABLED = 0,
    SEG_DEBUG_ENABLED  = 1,
    SEG_DEBUG_S2E      = 2,
    SEG_DEBUG_E2S      = 3,
    SEG_DEBUG_ALL      = 4
} teDEBUGTYPE;

enum {
    SEG_SERIAL_PROTOCOL_NONE = 0,
    SEG_SERIAL_MODBUS_RTU    = 1,
    SEG_SERIAL_MODBUS_ASCII  = 2
};

/* Remote monitor option */
enum {
    SEG_REMOTE_MONITOR_NONE   = 0,
    SEG_REMOTE_MONITOR_S2E    = 1,
    SEG_REMOTE_MONITOR_E2S    = 2,
    SEG_REMOTE_MONITOR_ALL    = 3,
};

/* Auto message - The first data packet from device */
// 0: No massage (default)
// 1: Send device type(name) when TCP connected
// 2: Send device MAC address when TCP connected
// 3: Send device IP address when TCP connected
// 4: Send device ID(device name + MAC) when TCP connected
// 5: Send device alias when TCP connected
// 6: Send device group when TCP connected

enum {
    SEG_LINK_MSG_NONE       = 0,
    SEG_LINK_MSG_DEVNAME    = 1,
    SEG_LINK_MSG_MAC        = 2,
    SEG_LINK_MSG_IP         = 3,
    SEG_LINK_MSG_DEVID      = 4,
    SEG_LINK_MSG_DEVALIAS   = 5,
    SEG_LINK_MSG_DEVGROUP   = 6,
};


// Serial to Ethernet function handler; call by main loop
void do_seg(uint8_t sock);

// Timer for S2E core operations
void seg_timer_sec(void);
void seg_timer_msec(void);

void init_trigger_modeswitch(uint8_t mode);

void set_device_status(teDEVSTATUS status);

uint8_t get_device_status(void);
uint8_t seg_peer_authorized(void);
uint8_t get_serial_communation_protocol(void);

uint8_t process_socket_termination(uint8_t sock, uint32_t timeout, uint8_t mutex);
void request_socket_termination(void);
void request_working_mode(uint8_t working_mode);

// Send Keep-alive packet manually (once)
void send_keepalive_packet_manual(uint8_t sock);

//These functions must be located in UART Rx IRQ Handler.
uint8_t check_serial_store_permitted(uint8_t ch);
uint8_t check_modeswitch_trigger(uint8_t ch);	        // Serial command mode switch trigger code (3-bytes) checker
void init_time_delimiter_timer(void); 		// Serial data packing option [Time]: Timer enable function for Time delimiter

// Send Auto-message function
void send_sid(uint8_t sock, uint8_t link_message);

// Serial debug messages for verifying data transfer
uint16_t debugSerial_dataTransfer(uint8_t * buf, uint16_t size, teDEBUGTYPE type);

// MQTT sub handler
void mqtt_subscribeMessageHandler(uint8_t *data, uint32_t data_len);

int wizchip_mqtt_publish(mqtt_config_t *mqtt_config, uint8_t *pub_topic, uint8_t qos, uint8_t *pub_data, uint32_t pub_data_len);

void seg_task(void *argument);
void seg_u2e_task(void *argument);
void seg_recv_task(void *argument);
void seg_timers_init(void);
void timers_stop(void);
void keepalive_timer_callback(TimerHandle_t xTimer);
void inactivity_timer_callback(TimerHandle_t xTimer);
void auth_timer_callback(TimerHandle_t xTimer);
void seg_timer_task(void *argument);

void ether_to_spi(uint8_t sock);
void seg_spi_data_transfer_task(void);
void seg_e2u_consumed(void);
uint8_t seg_e2u_spi_expired(void);
void seg_spi_write_released(void);
void seg_spi_e2u_retrigger(void);

// seg_rx_lock: Leaf lock of the reads of the data socket against its close / open.
// Lock order: SEGCP lock -> seg_critical_sem -> session lock -> seg_rx_lock. Never held across the serial output or a delay.
void seg_rx_lock_init(void);
uint8_t seg_rx_lock(uint32_t wait_ms);
void seg_rx_unlock(void);
uint32_t seg_get_session(void);

void seg_mqtt_yield_task(void *argument);

#endif /* SEG_H_ */

