#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "common.h"
#include "wizchip_conf.h"
#include "w5x00_spi.h"
#include "WIZnet_board.h"
#include "socket.h"

#include "mqtt_transport_interface.h"
#include "seg.h"
#include "deviceHandler.h"
#include "timerHandler.h"
#include "bufferHandler.h"
#include "uartHandler.h"
#include "gpioHandler.h"
#include "ConfigData.h"
#include "spiHandler.h"
#include "util.h"

//#include <semphr.h>

#include "port_common.h"

// TLS support
#ifdef __USE_S2E_OVER_TLS__
#include "SSLInterface.h"
wiz_tls_context s2e_tlsContext;
#endif

#include "mqtt_transport_interface.h"

#include "netHandler.h"
#include "dnsHandler.h"
#include "w5x00_gpio_irq.h"
#include "seg.h"

//Modbus supprot
#include "mb.h"
#include "mbrtu.h"
#include "mbtcp.h"
#include "mbascii.h"
#include "mbserial.h"

/* Private define ------------------------------------------------------------*/
// Ring Buffer
BUFFER_DECLARATION(data0_rx);

/* Private variables ---------------------------------------------------------*/
uint8_t opmode = DEVICE_GW_MODE;
uint8_t sw_modeswitch_at_mode_on = SEG_DISABLE;

// static variables for function: check_modeswitch_trigger()
static uint8_t triggercode_idx;
static uint8_t ch_tmp[3];

// Gateway mode <-> command mode switch gap time
uint8_t enable_modeswitch_timer = SEG_DISABLE;
volatile uint16_t modeswitch_time = 0;
volatile uint16_t modeswitch_gap_time = DEFAULT_MODESWITCH_INTER_GAP;

static uint8_t mixed_state = MIXED_SERVER;
static uint16_t client_any_port = 0;

uint8_t enable_serial_input_timer = SEG_DISABLE;
volatile uint16_t serial_input_time = 0;
uint8_t flag_serial_input_time_elapse = SEG_DISABLE; // for Time delimiter

// flags
uint8_t flag_connect_pw_auth = SEG_DISABLE; // TCP_SERVER_MODE only
uint8_t flag_auth_time = SEG_DISABLE; // TCP_SERVER_MODE only
uint8_t flag_send_keepalive = SEG_DISABLE;
uint8_t flag_first_keepalive = SEG_DISABLE;
uint8_t flag_inactivity = SEG_DISABLE;
static volatile uint32_t seg_session_cnt = 0;                   // Increased when the session is terminated
static volatile uint8_t flag_session_terminate = SEG_DISABLE;   // Requested by the other tasks, processed by seg_task
static volatile uint32_t seg_request_cnt = 0;                   // Increased by every termination / mode change request
static volatile uint8_t flag_mode_change = SEG_DISABLE;         // The working mode was changed, the session of the previous mode must not be used
static volatile uint32_t e2u_progress = 0;                      // Increased when the data of the peer is transferred to the serial
static volatile uint8_t flag_connect_msg = SEG_DISABLE;         // The connection message waits for the authentication
static volatile uint8_t flag_auth_notify = SEG_DISABLE;         // The authentication was finished by the receive task
static volatile uint8_t flag_mixed_client = SEG_DISABLE;        // TCP_MIXED_MODE: The session was opened by this device
static volatile uint8_t flag_mqtt_recv = SEG_DISABLE;           // The message received by MQTT_ProcessLoop() is in g_recv_buf
#ifdef __USE_S2E_OVER_TLS__
static uint8_t tls_init_retry_wait = SEG_DISABLE;               // wiz_tls_init() failed, the next initialization waits (seg_task only)
static TickType_t tls_init_fail_tick;
#endif

/*  The state of the data socket. Used by seg_task and seg_u2e_task with seg_critical_sem (the reboot path without it).
    Cleared when the socket is opened and at the end of the termination. */
typedef struct {
    uint8_t connecting;         // connect() was issued, the result is checked in the next passes (no waiting in seg_task)
    uint8_t post_connect;       // SSL / MQTT / MQTTS: The session was opened, the connection status is set in the next pass
    uint8_t closing;            // DISCON was issued: closed by the peer, or by close() after SEG_DISCON_TIMEOUT_MS
    uint8_t closing_connected;  // The closing session was connected (ST_CONNECT): its serial data is not sent on
    uint8_t cw_active;          // CLOSE_WAIT: The rest of the received data is transferred by seg_recv_task
    uint8_t next_try_armed;     // The reconnection interval is applied before the next connect()
    uint8_t stall_active;       // TCP server: The sending is busy since stall_tick
    uint16_t next_try_wait;
    uint16_t stall_fsr;
    uint32_t connect_wait;      // The connection is given up after this time (ms)
    uint32_t cw_progress;
    TickType_t connect_tick;
    TickType_t close_tick;
    TickType_t cw_tick;
    TickType_t next_try_tick;
    TickType_t stall_tick;
} seg_conn_t;

static seg_conn_t seg_conn;
static uint8_t mixed_reconnection_count = 0;    // TCP_MIXED_MODE: The failed connection attempts of the client
static uint8_t mixed_retry_wait = SEG_DISABLE;  // TCP_MIXED_MODE: The client connection was closed by the peer, the interval applies
static xSemaphoreHandle seg_rx_lock_handle = NULL;
static uint8_t u2e_busy = SEG_DISABLE;          // The data in g_send_buf was released once: The rest is sent without the packing condition
static uint8_t spi_u2e_wait = SEG_DISABLE;      // seg_u2e_task: The data of the SPI master waits for the answer since spi_u2e_tick
static TickType_t spi_u2e_tick;
static volatile uint16_t mqtt_spi_len = 0;      // SPI: The message in g_recv_buf, staged by process_mqtt_session()
static volatile TickType_t spi_stage_tick;      // SPI: The data was staged for the master at this time ...
static volatile uint32_t spi_stage_ms;          // ... and the master has to read it within this time (spi_reset_timer)

// The result of seg_connect_step()
#define SEG_CONN_WAIT           0   // Waiting for the reconnection interval or for the connection
#define SEG_CONN_EXCEPTION      1   // check_tcp_connect_exception(): Not connected, the interval is applied again
#define SEG_CONN_FAILED         2   // The attempt failed (connect() error, timeout): The socket was closed
#define SEG_CONN_CLOSED         3   // The socket was closed by the chip during the attempt (refused, timeout of the chip)
#define SEG_CONN_ESTABLISHED    4   // Connected in this pass
#define SEG_CONN_PEER_CLOSED    5   // Connected, and closed by the peer already (e.g. CLOSE_WAIT): Not a failed attempt

// The result of uart_to_ether()
#define SEG_U2E_IDLE            0   // Nothing was sent: No data, or the data is held back
#define SEG_U2E_SENT            1   // The whole data was sent
#define SEG_U2E_BUSY            2   // Not sent completely: The rest is kept and retried
#define SEG_U2E_FAILED          3   // The data was dropped

// User's buffer / size idx
extern uint8_t g_send_buf[DATA_BUF_SIZE];
extern uint8_t g_recv_buf[DATA_BUF_SIZE];
extern uint8_t g_recv_mqtt_buf[DATA_BUF_SIZE];

/*the flag of modbus*/
extern volatile uint8_t mb_state_rtu_finish;
extern volatile uint8_t mb_state_ascii_finish;

extern xSemaphoreHandle seg_e2u_sem;
extern xSemaphoreHandle seg_u2e_sem;
extern xSemaphoreHandle seg_spi_pending_sem;
extern xSemaphoreHandle seg_sem;
extern xSemaphoreHandle net_seg_sem;
extern xSemaphoreHandle net_seg_u2e_sem;
extern xSemaphoreHandle seg_timer_sem;
extern xSemaphoreHandle segcp_uart_sem;
extern xSemaphoreHandle seg_critical_sem;

extern TimerHandle_t seg_inactivity_timer;
extern TimerHandle_t seg_keepalive_timer;
extern TimerHandle_t seg_auth_timer;
extern TimerHandle_t spi_reset_timer;

extern TaskHandle_t seg_mqtt_yield_task_handle;

int u2e_size = 0;
int e2u_size = 0;

// UDP: Peer netinfo
uint8_t peerip[4] = {0, };
uint8_t peerip_tmp[4] = {0xff, };
uint16_t peerport = 0;

// XON/XOFF (Software flow control) flag, Serial data can be transmitted to peer when XON enabled.
uint8_t isXON = SEG_ENABLE;

char * str_working[] = {"TCP_CLIENT_MODE", "TCP_SERVER_MODE", "TCP_MIXED_MODE", "UDP_MODE", "SSL_TCP_CLIENT_MODE", "MQTT_CLIENT_MODE", "MQTTS_CLIENT_MODE"};

//Network mqtt_n;
//MQTTClient mqtt_c = DefaultClient;
//MQTTPacket_connectData mqtt_data = MQTTPacket_connectData_initializer;
NetworkContext_t g_network_context;
TransportInterface_t g_transport_interface;
mqtt_config_t g_mqtt_config;

/* Private functions prototypes ----------------------------------------------*/
void proc_SEG_tcp_client(uint8_t sock);
void proc_SEG_tcp_server(uint8_t sock);
void proc_SEG_tcp_mixed(uint8_t sock);
void proc_SEG_udp(uint8_t sock);
void proc_SEG_mqtt_client(uint8_t sock);
void proc_SEG_mqtts_client(uint8_t sock);

#ifdef __USE_S2E_OVER_TLS__
void proc_SEG_tcp_client_over_tls(uint8_t sock);
#endif

int uart_to_ether(uint8_t sock);
void ether_to_uart(uint8_t sock);
uint16_t get_serial_data(void);
void restore_serial_data(uint8_t idx);

uint8_t check_connect_pw_auth(uint8_t * buf, uint16_t len);
uint8_t check_tcp_connect_exception(uint8_t * target_ip);
static uint8_t udp_open_group[4];      // UDP: The multicast group the socket was opened with, 0.0.0.0: none
static uint8_t seg_pass_mode;          // The working mode of the current do_seg() pass (A-1)
static uint8_t seg_remote_ip(uint8_t * ip);
void reset_SEG_timeflags(void);

uint16_t get_tcp_any_port(void);

static void seg_inactivity_timer_start(uint16_t inactivity);
static void seg_inactivity_timer_reset(void);
static void seg_keepalive_timer_start(uint16_t keepalive_wait_time);
static void seg_auth_timer_start(void);
static int send_connect_message(uint8_t working_mode);
static void seg_session_start(void);
static uint8_t get_session_mode(void);
static void process_mqtt_session(void);
static void seg_spi_u2e_finish(uint8_t ok);

/* Data socket ---------------------------------------------------------------*/

void seg_rx_lock_init(void) {
    if (seg_rx_lock_handle == NULL) {
        seg_rx_lock_handle = xSemaphoreCreateMutex();   // Priority inheritance, the holder never waits for anything
    }
}

// return 1: locked. Before seg_rx_lock_init() nothing is locked.
uint8_t seg_rx_lock(uint32_t wait_ms) {
    if (seg_rx_lock_handle == NULL) {
        return 1;
    }
    return (xSemaphoreTake(seg_rx_lock_handle, pdMS_TO_TICKS(wait_ms)) == pdTRUE) ? 1 : 0;
}

void seg_rx_unlock(void) {
    if (seg_rx_lock_handle != NULL) {
        xSemaphoreGive(seg_rx_lock_handle);
    }
}

// Increased when the session is terminated: The data read for the previous session is not used
uint32_t seg_get_session(void) {
    return seg_session_cnt;
}

// The SPI master read the data, or the staged data was dropped: The next data can be read from the socket
void seg_e2u_consumed(void) {
    e2u_progress++;
    xSemaphoreGive(seg_e2u_sem);
}

// SPI: The staged data was not read by the master within its time. A stale expiry of spi_reset_timer doesn't drop newer data.
uint8_t seg_e2u_spi_expired(void) {
    return (e2u_size != 0) && ((xTaskGetTickCount() - spi_stage_tick) >= pdMS_TO_TICKS(spi_stage_ms));
}

// SPI: The write of the master was answered or abandoned. Called before spi_rx_resume(): The expiry of spi_reset_timer after
// the resume (the transfer not owned) sees the new time, not the time before the write (L2). spi_rx_resume() requests the
// read of the data of the socket held back meanwhile (seg_spi_e2u_retrigger()).
void seg_spi_write_released(void) {
    spi_stage_tick = xTaskGetTickCount();   // The staged data: The master has its whole time to read it after the answer
}

/*  SPI: A transfer of the tasks ended (spi_rx_resume()) or the staged data was dropped. ether_to_spi() didn't read the socket
    meanwhile: Its interrupt (Sn_IR) is still set, INTn makes no new falling edge, the read is requested here (Q1).
    A pending request is enough: It is taken after this call. With staged data seg_e2u_consumed() requests it. */
void seg_spi_e2u_retrigger(void) {
    if ((e2u_size == 0) && (uxSemaphoreGetCount(seg_e2u_sem) == 0)) {
        xSemaphoreGive(seg_e2u_sem);
    }
}

// The data of the previous session is not given: SPI, the staged data is dropped by spi_data_transfer_task (it owns the INT pin).
// The MQTT message held back is not staged in the next session (R5).
static void seg_e2u_reset(void) {
    if (get_uart_spi_if()) {
        spi_e2u_drop_request();
    } else {
        e2u_size = 0;
    }
    flag_mqtt_recv = SEG_DISABLE;
    mqtt_spi_len = 0;
}

static void seg_conn_reset(void) {
    memset(&seg_conn, 0, sizeof(seg_conn));
}

// DISCON without the waiting loop of disconnect(): Also for the blocking sockets in the reboot path
static void seg_sock_discon(uint8_t sn) {
    setSn_CR(sn, Sn_CR_DISCON);
    while (getSn_CR(sn));
}

// close() of the socket. The data socket is not closed while a task reads it (limited waiting, the reader checks the session).
static void seg_sock_close(uint8_t sock) {
    uint8_t locked = 0;

    if (sock == SEG_DATA0_SOCK) {
        locked = seg_rx_lock(SEG_RX_LOCK_WAIT_MS);
    }
    close(sock);
    if (locked) {
        seg_rx_unlock();
    }
    if (sock == SEG_DATA0_SOCK) {
        seg_conn_reset();
    }
}

/*  The serial data of the previous session is not sent. SPI: The master gets NACK.
    SPI: u2e_size belongs to the write of the master. seg_spi_u2e_finish() clears it before the interrupt is resumed, nothing
    writes it after: The next write may be accepted and read at once on the other core (Q3). */
static void seg_u2e_reset(void) {
    if (get_uart_spi_if()) {
        if (u2e_size > 0) {
            seg_spi_u2e_finish(SEG_DISABLE);
        }
        return;
    }
    u2e_size = 0;
    u2e_busy = SEG_DISABLE;
}

/**
    @brief Open the data socket for the next session, not while a task reads it
    @param reset_u2e SEG_DISABLE: The serial data is kept (TCP mixed mode: sent after the client connection)
    @return The result of socket(), SEG_SOCK_DEFERRED: Opened in the next pass
*/
/*  D-12 (2): The receive interrupt of the data socket is set again at every open. The interrupt masks of the chip were set
    at the boot only for the boot mode (never after an MQTT / MQTTS boot), and the SSL / MQTT / MQTTS connection clears the
    socket mask (seg_connect_step(), SSL sets it after the handshake): The TCP / UDP modes after a change at runtime received
    nothing. */
static void seg_socket_irq_setup(uint8_t sock) {
    switch (seg_pass_mode) {
    case TCP_CLIENT_MODE:
    case TCP_SERVER_MODE:
    case TCP_MIXED_MODE:
    case UDP_MODE:
        wizchip_gpio_interrupt_initialize(sock, SIK_RECEIVED);
        break;

    default:    // SSL / MQTT / MQTTS: cleared before connect()
        break;
    }
}

static int8_t seg_sock_open(uint8_t sock, uint8_t protocol, uint16_t port, uint8_t flag, uint8_t reset_u2e) {
    int8_t s;

    if (reset_u2e) {
        seg_u2e_reset();
    }
    if (!seg_rx_lock(SEG_RX_LOCK_WAIT_MS)) {
        return SEG_SOCK_DEFERRED;
    }
    seg_e2u_reset();
    s = socket(sock, protocol, port, flag);
    seg_rx_unlock();
    seg_conn_reset();
    if (s == sock) {
        seg_socket_irq_setup(sock);
    }
    return s;
}

// TCP server: FIN is sent and seg_task waits for the peer without the lock (SA-21).
// The mode change, the AT mode and the requests of the other tasks close the socket at once, as before.
static uint8_t seg_graceful_close(uint8_t sock) {
    return (sock == SEG_DATA0_SOCK) && (get_session_mode() == TCP_SERVER_MODE) && (flag_mode_change == SEG_DISABLE) &&
           (opmode == DEVICE_GW_MODE);
}

// FIN is sent, seg_close_poll() finishes the close
static void seg_close_begin(uint8_t sock) {
    seg_sock_discon(sock);
    seg_conn.closing = 1;
    seg_conn.close_tick = xTaskGetTickCount();
    if (get_device_status() == ST_CONNECT) {
        seg_conn.closing_connected = 1;
        set_device_status(ST_OPEN);
    }
}

// return 1: The socket is still closing, the state machine of the mode waits
static uint8_t seg_close_poll(uint8_t sock) {
    if (!seg_conn.closing) {
        return 0;
    }
    if (getSn_SR(sock) == SOCK_CLOSED) {
        seg_conn.closing = 0;
        return 0;
    }
    if ((xTaskGetTickCount() - seg_conn.close_tick) < pdMS_TO_TICKS(SEG_DISCON_TIMEOUT_MS)) {
        return 1;
    }
    PRT_SEG(" > SEG:DISCONNECT TIMEOUT\r\n");
    seg_sock_close(sock);
    return 0;
}

/**
    @brief CLOSE_WAIT: The rest of the received data is transferred by seg_recv_task, seg_task doesn't read the socket.
    The waiting is limited without progress (SEG_CLOSE_WAIT_TIMEOUT_MS), the mode change doesn't wait.
    @return 1: Waiting / 0: The connection is closed now
*/
static uint8_t seg_close_wait_drain(uint8_t sock, uint8_t tls) {
    uint8_t pending;

    if (get_serial_communation_protocol() != SEG_SERIAL_PROTOCOL_NONE) {
        return 0;
    }
    if (!seg_conn.cw_active || (seg_conn.cw_progress != e2u_progress)) {
        seg_conn.cw_active = 1;
        seg_conn.cw_progress = e2u_progress;
        seg_conn.cw_tick = xTaskGetTickCount();
    }
#ifdef __USE_S2E_OVER_TLS__
    if (tls) {
        pending = !wiz_tls_is_failed(&s2e_tlsContext) || (e2u_size != 0);
    } else
#endif
    {
        pending = (getSn_RX_RSR(sock) != 0) || (e2u_size != 0);
    }
    if (!pending || (flag_mode_change == SEG_ENABLE) ||
            ((xTaskGetTickCount() - seg_conn.cw_tick) >= pdMS_TO_TICKS(SEG_CLOSE_WAIT_TIMEOUT_MS))) {
        return 0;
    }
    if ((e2u_size == 0) && (uxSemaphoreGetCount(seg_e2u_sem) == 0)) {
        xSemaphoreGive(seg_e2u_sem);
    }
    return 1;
}

// The reconnection interval is applied from now
static void seg_connect_arm(uint16_t wait_ms) {
    seg_conn.next_try_armed = 1;
    seg_conn.next_try_tick = xTaskGetTickCount();
    seg_conn.next_try_wait = wait_ms;
}

/*  TCP client / mixed: The time of the W5500 to give up the connection, and a margin (only a backstop, the chip closes the socket).
    RTR is doubled for every retransmission while it is not larger than 0xFFFF, RCR + 1 times (data sheet, not measured). */
static uint32_t seg_connect_backstop_ms(void) {
    struct __network_option *network_option = (struct __network_option *) & (get_DevConfig_pointer()->network_option);
    uint32_t rtr = NET_TCP_RTR_100US;
    uint32_t total = 0;
    uint16_t i;

    for (i = 0; i <= network_option->tcp_rcr_val; i++) {
        total += rtr;
        if ((rtr * 2) <= 0xFFFF) {
            rtr *= 2;
        }
    }
    return (total / 10) + SEG_CONNECT_MARGIN_MS;
}

// SSL / MQTT / MQTTS: The connection is waited for tcp_rcr_val seconds, as before (Q-03b)
static uint32_t seg_connect_rcr_ms(void) {
    struct __network_option *network_option = (struct __network_option *) & (get_DevConfig_pointer()->network_option);

    return 1000 * (uint32_t)network_option->tcp_rcr_val;
}

/**
    @brief The client connection without waiting in seg_task: The reconnection interval, connect() and its result
    @param state Sn_SR read by the caller
    @param wait_ms The connection is given up after this time
    @param app_session SSL / MQTT / MQTTS: The interrupt of the socket is disabled until the session is opened,
                       and the connection closed by the peer before the session ends the attempt (no handshake)
    @return SEG_CONN_*. SEG_CONN_PEER_CLOSED: The state machine of the mode closes the connection (TCP client / mixed).
*/
static uint8_t seg_connect_step(uint8_t sock, uint8_t state, const char *mode_name, uint32_t wait_ms, uint8_t app_session) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    uint8_t target_ip[4];
    uint16_t reg_val;
    int8_t ret;

    if (!seg_conn.connecting) {
        if (state != SOCK_INIT) {
            return SEG_CONN_WAIT;
        }
        if (seg_conn.next_try_armed) {
            if ((xTaskGetTickCount() - seg_conn.next_try_tick) < pdMS_TO_TICKS(seg_conn.next_try_wait)) {
                return SEG_CONN_WAIT;
            }
            seg_conn.next_try_armed = 0;
        }
        // TCP connect exception checker; e.g., dns not resolved / zero srcip ... and etc. The checked address is connected.
        if (check_tcp_connect_exception(target_ip) == ON) {
            seg_connect_arm(tcp_option->reconnection);
            return SEG_CONN_EXCEPTION;
        }
        if (app_session) {
            reg_val = 0;
            ctlsocket(sock, CS_SET_INTMASK, (void *)&reg_val);
        }
        ret = connect(sock, target_ip, network_connection->remote_port);
        if (ret < 0) {
            PRT_SEG(" > SEG:%s:CONNECT ERROR %d\r\n", mode_name, ret);
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);  // Opened again with the reconnection interval (Q-03c)
            return SEG_CONN_FAILED;
        }
        seg_conn.connecting = 1;
        seg_conn.connect_tick = xTaskGetTickCount();
        seg_conn.connect_wait = wait_ms;
        state = getSn_SR(sock);
    }

    switch (state) {
    case SOCK_ESTABLISHED:
        seg_conn.connecting = 0;
        return SEG_CONN_ESTABLISHED;

    case SOCK_CLOSED:   // Refused, or the timeout of the chip: The CLOSED case opens the socket again
        PRT_SEG(" > SEG:%s:TCP CONNECT %s\r\n", mode_name, (getSn_IR(sock) & Sn_IR_TIMEOUT) ? "TIMEOUT" : "REFUSED");
        seg_conn.connecting = 0;
        return SEG_CONN_CLOSED;

    case SOCK_INIT:
    case SOCK_SYNSENT:
        if ((xTaskGetTickCount() - seg_conn.connect_tick) >= pdMS_TO_TICKS(seg_conn.connect_wait)) {
            PRT_SEG(" > SEG:%s:TCP CONNECT TIMEOUT\r\n", mode_name);
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            return SEG_CONN_FAILED;
        }
        return SEG_CONN_WAIT;

    default:    // Accepted and closed by the peer before this pass (CLOSE_WAIT ...): The attempt ended, it didn't fail
        seg_conn.connecting = 0;
        PRT_SEG(" > SEG:%s:CONNECTION CLOSED BY THE PEER\r\n", mode_name);
        if (app_session) {
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);   // No handshake, opened again with the interval
        }
        return SEG_CONN_PEER_CLOSED;
    }
}

// TCP_MIXED_MODE: The client connection is given up, the device waits for a connection again
static void seg_mixed_server_fallback(void) {
    mixed_reconnection_count = 0;
    mixed_retry_wait = SEG_DISABLE;
    data_buffer_flush();
    if (get_uart_spi_if() && (u2e_size > 0)) {
        seg_spi_u2e_finish(SEG_DISABLE);    // F-01: The data of the SPI master is not sent
    }
    mixed_state = MIXED_SERVER;
}

/*  TCP_MIXED_MODE: The client connection attempt failed. After tcp_rcr_val attempts the device waits as the server.
    The last attempt waits for its result too (the previous code closed it right after connect()). */
static void seg_mixed_attempt_failed(void) {
#ifdef MIXED_CLIENT_LIMITED_CONNECT
    struct __network_option *network_option = (struct __network_option *) & (get_DevConfig_pointer()->network_option);

    mixed_reconnection_count++;
    if (mixed_reconnection_count >= network_option->tcp_rcr_val) {
        PRT_SEG(" > SEG:TCP_MIXED_MODE:CLIENT_CONNECTION_RETRY FAILED\r\n");
        seg_mixed_server_fallback();
    }
#endif
}

// The data socket of another working mode (e.g. the graceful close of the TCP server, then the change to UDP) is closed,
// the state machine of the mode opens its socket. Its states are not handled by the mode.
static void seg_close_foreign_socket(uint8_t sock, uint8_t working_mode) {
    uint8_t state = getSn_SR(sock);
    uint8_t foreign;

    switch (working_mode) {
    case UDP_MODE:
        foreign = (state != SOCK_UDP) && (state != SOCK_CLOSED);
        break;

    case TCP_SERVER_MODE:
        foreign = (state == SOCK_UDP) || (state == SOCK_SYNSENT);
        break;

    case TCP_MIXED_MODE:
        foreign = (state == SOCK_UDP);
        break;

    default:    // The client modes
        foreign = (state == SOCK_UDP) || (state == SOCK_LISTEN);
        break;
    }
    if (foreign) {
        PRT_SEG(" > SEG:SOCKET OF THE PREVIOUS MODE CLOSED (0x%02X)\r\n", state);
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
    }
}

/* Public & Private functions ------------------------------------------------*/

void do_seg(uint8_t sock) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_option *serial_option = (struct __serial_option *) & (get_DevConfig_pointer()->serial_option);
    uint8_t working_mode;

    if (opmode == DEVICE_GW_MODE) {
        // A-1: One working mode for the whole pass. A change requested meanwhile is applied by seg_task first (termination),
        // the state machine of the new mode never runs on the socket of the previous one.
        working_mode = get_session_mode();
        if (flag_mode_change == SEG_ENABLE) {
            return;
        }
        seg_pass_mode = working_mode;
        seg_close_foreign_socket(sock, working_mode);
        switch (working_mode) {
        case TCP_CLIENT_MODE:
            proc_SEG_tcp_client(sock);
            break;

        case TCP_SERVER_MODE:
            proc_SEG_tcp_server(sock);
            break;

        case TCP_MIXED_MODE:
            proc_SEG_tcp_mixed(sock);
            break;

        case UDP_MODE:
            proc_SEG_udp(sock);
            break;

#ifdef __USE_S2E_OVER_TLS__
        case SSL_TCP_CLIENT_MODE:
            proc_SEG_tcp_client_over_tls(sock);
            break;
#endif

        case MQTT_CLIENT_MODE:
            proc_SEG_mqtt_client(sock);
            break;

#ifdef __USE_S2E_OVER_TLS__
        case MQTTS_CLIENT_MODE:
            proc_SEG_mqtts_client(sock);
            break;
#endif

        default:
            break;
        }

        // The data held back until the authentication: The connection message first, then the serial data
        if ((network_connection->working_state == ST_CONNECT) && (flag_connect_msg || flag_auth_notify) &&
                seg_peer_authorized() && (flag_mode_change == SEG_DISABLE)) {
            if (flag_connect_msg == SEG_ENABLE) {
                if (send_connect_message(working_mode) != SOCK_BUSY) {
                    flag_connect_msg = SEG_DISABLE;
                    flag_auth_notify = SEG_ENABLE;
                }
            } else if (getSn_TX_FSR(sock) == getSn_TxMAX(sock)) {   // The next send() is busy until the message is sent
                flag_auth_notify = SEG_DISABLE;
                if (!get_uart_spi_if()) {   // SPI: The data was not held back, it was answered with NACK
                    xSemaphoreGive(seg_u2e_sem);
                }
            }
        }

        // The data held back by the flow control is transferred by seg_recv_task when the serial takes it again.
        // MQTT: Transferred by process_mqtt_session(). SPI: seg_e2u_consumed() after the read of the master.
        if (!get_uart_spi_if() && (e2u_size > 0) && (working_mode != MQTT_CLIENT_MODE) && (working_mode != MQTTS_CLIENT_MODE) &&
                (uxSemaphoreGetCount(seg_e2u_sem) == 0)) {
            xSemaphoreGive(seg_e2u_sem);
        }

        // XON/XOFF Software flow control: Check the Buffer usage and Send the start/stop commands
        // [WIZnet Device] -> [Peer]
        if ((serial_option->flow_control == flow_xon_xoff) || (serial_option->flow_control == flow_rts_cts)) {
            check_uart_flow_control(serial_option->flow_control);
        }
    }
}

void set_device_status(teDEVSTATUS status) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __device_option *device_option = (struct __device_option *) & (get_DevConfig_pointer()->device_option);
    uint8_t prev_working_state = network_connection->working_state;
    uint8_t working_mode = get_session_mode();

    switch (status) {
    case ST_BOOT:       // Boot Mode
        network_connection->working_state = ST_BOOT;
        break;

    case ST_OPEN:       // TCP connection state: disconnected (or UDP mode)
        network_connection->working_state = ST_OPEN;
        break;

    case ST_CONNECT:    // TCP connection state: connected
        network_connection->working_state = ST_CONNECT;
        break;

    case ST_UPGRADE:    // TCP connection state: disconnected
        network_connection->working_state = ST_UPGRADE;
        break;

    case ST_ATMODE:     // TCP connection state: disconnected
        network_connection->working_state = ST_ATMODE;
        break;

    case ST_UDP:        // UDP mode
        network_connection->working_state = ST_UDP;
    default:
        break;
    }

    if (network_connection->working_state == ST_CONNECT) {
        if (device_option->device_eth_connect_data[0] != 0) {
            if (seg_peer_authorized() && (flag_mode_change == SEG_DISABLE)) {
                flag_connect_msg = SEG_DISABLE; // The previous session may be closed by the link loss
                send_connect_message(working_mode);
            } else {
                flag_connect_msg = SEG_ENABLE;  // Sent after the authentication
            }
        }

        if (device_option->device_serial_connect_data[0] != 0) {
            platform_uart_puts((const char *)device_option->device_serial_connect_data, strlen((const char *)device_option->device_serial_connect_data));
        }

        // Status indicator pins
#if (DEVICE_BOARD_NAME == PLATYPUS_S2E)
        set_connection_status_io(STATUS_TCPCONNECT_PIN, OFF); // Status I/O pin to low
#else
        set_connection_status_io(STATUS_TCPCONNECT_PIN, ON); // Status I/O pin to high
#endif
    }

    else if (prev_working_state == ST_CONNECT && network_connection->working_state == ST_OPEN) {
        if (device_option->device_serial_disconnect_data[0] != 0) {
            platform_uart_puts((const char *)device_option->device_serial_disconnect_data, strlen((const char *)device_option->device_serial_disconnect_data));
        }
#if (DEVICE_BOARD_NAME == PLATYPUS_S2E)
        // Status indicator pins
        set_connection_status_io(STATUS_TCPCONNECT_PIN, ON); // Status I/O pin to low
    } else {
        set_connection_status_io(STATUS_TCPCONNECT_PIN, ON);    // Status I/O pin to high
    }
#else
        // Status indicator pins
        set_connection_status_io(STATUS_TCPCONNECT_PIN, OFF); // Status I/O pin to low
    } else {
        set_connection_status_io(STATUS_TCPCONNECT_PIN, OFF);    // Status I/O pin to high
    }
#endif
}

// Send the connection message to the peer, return SOCK_BUSY when it has to be sent again
static int send_connect_message(uint8_t working_mode) {
    struct __device_option *device_option = (struct __device_option *) & (get_DevConfig_pointer()->device_option);
    struct __mqtt_option *mqtt_option = (struct __mqtt_option *) & (get_DevConfig_pointer()->mqtt_option);
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    int ret = SOCK_OK;

    if (working_mode == MQTT_CLIENT_MODE || working_mode == MQTTS_CLIENT_MODE) {
        wizchip_mqtt_publish(&g_mqtt_config, mqtt_option->pub_topic, mqtt_option->qos, device_option->device_eth_connect_data, strlen((char *)device_option->device_eth_connect_data));
    }
#ifdef __USE_S2E_OVER_TLS__
    else if (working_mode == SSL_TCP_CLIENT_MODE) {
        wiz_tls_write(&s2e_tlsContext, device_option->device_eth_connect_data, strlen((char *)device_option->device_eth_connect_data));
    }
#endif
    else {
        ret = send(SEG_DATA0_SOCK, device_option->device_eth_connect_data, strlen((char *)device_option->device_eth_connect_data));
    }

    if (tcp_option->keepalive_en == ENABLE && flag_first_keepalive == DISABLE) {
        flag_first_keepalive = ENABLE;
        if (seg_keepalive_timer != NULL) {
            xTimerStart(seg_keepalive_timer, 0);
        }
    }
    return ret;
}

/**
    @brief Check whether the data can be sent to the peer.
    The connection password is required for the session accepted by this device (TCP server / mixed mode).
*/
uint8_t seg_peer_authorized(void) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);

    if ((tcp_option->pw_connect_en != SEG_ENABLE) || (flag_connect_pw_auth == SEG_ENABLE)) {
        return SEG_ENABLE;
    }
    if (network_connection->working_mode == TCP_SERVER_MODE) {
        return SEG_DISABLE;
    }
    if ((network_connection->working_mode == TCP_MIXED_MODE) && (flag_mixed_client == SEG_DISABLE)) {
        return SEG_DISABLE;
    }
    return SEG_ENABLE;
}

uint8_t get_device_status(void) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    return network_connection->working_state;
}


void proc_SEG_udp(uint8_t sock) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);

    // Serial communication mode
    uint8_t serial_mode = get_serial_communation_protocol();

    // Socket state
    uint8_t state = getSn_SR(sock);
    uint8_t udp_dest_ip[4];
    uint8_t group[4] = {0, };

    uint8_t flag = 0;

    switch (state) {
    case SOCK_UDP:
        // DNS (T-0608): The socket is opened before the name is resolved. A name of a multicast group (or a changed result)
        // needs the socket opened with the group: Opened again by the next pass.
        if (network_connection->dns_use == SEG_ENABLE) {
            if (seg_remote_ip(udp_dest_ip) && (udp_dest_ip[0] >= 224) && (udp_dest_ip[0] <= 239)) {
                memcpy(group, udp_dest_ip, sizeof(group));
            }
            if (memcmp(group, udp_open_group, sizeof(group)) != 0) {
                PRT_SEG(" > SEG:UDP_MODE:MULTICAST GROUP CHANGED, SOCKET OPENED AGAIN\r\n");
                process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            }
        }
        break;

    case SOCK_CLOSED:
        if (serial_mode == SEG_SERIAL_PROTOCOL_NONE) {
            // UART Ring buffer clear
            data_buffer_flush();
        }

        // If remote ip is multicast address, enable the multicasting. DNS: Only the resolved address (T-0608).
        if (seg_remote_ip(udp_dest_ip) && (udp_dest_ip[0] >= 224) && (udp_dest_ip[0] <= 239)) {
            uint8_t multicast_mac[6];
            memcpy(group, udp_dest_ip, sizeof(group));
            multicast_mac[0] = 0x01;
            multicast_mac[1] = 0x00;
            multicast_mac[2] = 0x5e;
            multicast_mac[3] = udp_dest_ip[1] & 0x7F;
            multicast_mac[4] = udp_dest_ip[2];
            multicast_mac[5] = udp_dest_ip[3];
            setSn_DIPR(sock, udp_dest_ip);
            setSn_DPORT(sock, network_connection->remote_port);
            setSn_DHAR(sock, multicast_mac);
            flag |= SF_MULTI_ENABLE;
        }
        flag |= SOCK_IO_NONBLOCK;
        int8_t s = seg_sock_open(sock, Sn_MR_UDP, network_connection->local_port, flag, SEG_ENABLE);

        if (s == sock) {
            memcpy(udp_open_group, group, sizeof(udp_open_group));
            set_device_status(ST_UDP);

            if (serial_data_packing->packing_time) {
                modeswitch_gap_time = serial_data_packing->packing_time; // replace the GAP time (default: 500ms)
            }

            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:UDP_MODE:SOCKOPEN\r\n");
            }
        }
        break;
    default:
        break;
    }
}

void proc_SEG_tcp_client(uint8_t sock) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);
    struct __serial_command *serial_command = (struct __serial_command *) & (get_DevConfig_pointer()->serial_command);

    uint16_t source_port;
    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    // Serial communication mode
    uint8_t serial_mode = get_serial_communation_protocol();

    // Socket state
    uint8_t state;
    int8_t s;
    uint16_t reg_val;

    if (seg_close_poll(sock)) {
        return;
    }
    state = getSn_SR(sock);
    // TCP connect: The timeout of the chip closes the socket, the backstop is used only when it doesn't
    if ((state == SOCK_INIT) || seg_conn.connecting) {
        switch (seg_connect_step(sock, state, "TCP_CLIENT_MODE", seg_connect_backstop_ms(), 0)) {
        case SEG_CONN_ESTABLISHED:
        case SEG_CONN_CLOSED:
        case SEG_CONN_PEER_CLOSED:  // CLOSE_WAIT: The data is transferred, then closed and connected again after the interval
            break;

        default:
            return;
        }
        state = getSn_SR(sock);
    }

    switch (state) {
    case SOCK_ESTABLISHED:
        if (getSn_IR(sock) & Sn_IR_CON) {
            ///////////////////////////////////////////////////////////////////////////////////////////////////
            // S2E: TCP client mode initialize after connection established (only once)
            ///////////////////////////////////////////////////////////////////////////////////////////////////
            // Interrupt clear
            reg_val = SIK_CONNECTED & 0x00FF; // except SIK_SENT(send OK) interrupt
            ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

            // Serial debug message printout
            if (serial_common->serial_debug_en) {
                getsockopt(sock, SO_DESTIP, &destip);
                getsockopt(sock, SO_DESTPORT, &destport);
                PRT_SEG(" > SEG:CONNECTED TO - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
            }

            if (serial_mode == SEG_SERIAL_PROTOCOL_NONE) {
                data_buffer_flush();    // UART Ring buffer clear
            }

            if (tcp_option->inactivity) {
                flag_inactivity = SEG_DISABLE;
                seg_inactivity_timer_start(tcp_option->inactivity);
            }

            if (tcp_option->keepalive_en) {
                seg_keepalive_timer_start(tcp_option->keepalive_wait_time);
            }
            set_device_status(ST_CONNECT);
        }
        break;

    case SOCK_CLOSE_WAIT:
        if (!seg_close_wait_drain(sock, 0)) {
            seg_close_begin(sock);
        }
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        set_device_status(ST_OPEN);
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);

        if (network_connection->fixed_local_port) {
            source_port = network_connection->local_port;
        } else {
            source_port = get_tcp_any_port();
        }

#ifdef _SEG_DEBUG_
        PRT_SEG(" > TCP CLIENT: client_any_port = %d\r\n", client_any_port);
#endif
        s = seg_sock_open(sock, Sn_MR_TCP, source_port, (SF_TCP_NODELAY | SF_IO_NONBLOCK), SEG_ENABLE);
        if (s == SEG_SOCK_DEFERRED) {
            break;
        }
        mbTCPSessionStart();    // Drop the incomplete Modbus frame of the previous session

        if (s == sock) {
            if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                modeswitch_gap_time = serial_data_packing->packing_time;
            }

            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:TCP_CLIENT_MODE:SOCKOPEN\r\n");
            }
            seg_connect_arm(tcp_option->reconnection);
        } else {
            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:TCP_CLIENT_MODE:SOCKOPEN FAILED\r\n");
            }
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        }
        break;

    default:
        break;
    }
}

#ifdef __USE_S2E_OVER_TLS__
// The interval before the next TLS initialization after a failure: The reconnection interval, at least SEG_TLS_INIT_RETRY_MIN_MS
static uint32_t seg_tls_init_retry_ms(void) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);

    return (tcp_option->reconnection > SEG_TLS_INIT_RETRY_MIN_MS) ? tcp_option->reconnection : SEG_TLS_INIT_RETRY_MIN_MS;
}

/**
    @brief Check the retry interval after the failure of wiz_tls_init(). seg_task doesn't wait, the other work goes on.
    @return SEG_ENABLE: The TLS contexts must not be initialized yet
*/
static uint8_t seg_tls_init_retry_wait(void) {
    if (tls_init_retry_wait == SEG_DISABLE) {
        return SEG_DISABLE;
    }
    if ((xTaskGetTickCount() - tls_init_fail_tick) < pdMS_TO_TICKS(seg_tls_init_retry_ms())) {
        return SEG_ENABLE;
    }
    tls_init_retry_wait = SEG_DISABLE;
    return SEG_DISABLE;
}

// The contexts are released and the next initialization waits for the retry interval (F-06, also when the socket failed)
static void seg_tls_retry_later(void) {
    wiz_tls_deinit(&s2e_tlsContext);
    set_wiz_tls_init_state(DISABLE);
    tls_init_retry_wait = SEG_ENABLE;
    tls_init_fail_tick = xTaskGetTickCount();
}

/**
    @brief wiz_tls_init() failed, e.g. the Root CA is not registered or can't be parsed while the verification needs it.
    The contexts are released and the next initialization waits for the retry interval. The certificates are not printed.
*/
static void seg_tls_init_failed(const char *mode_name) {
    struct __ssl_option *ssl_option = (struct __ssl_option *) & (get_DevConfig_pointer()->ssl_option);

    seg_tls_retry_later();
    PRT_SEG(" > SEG:%s:TLS INIT FAILED (RC %d, Root CA %lu bytes), retry in %lu ms\r\n", mode_name, ssl_option->root_ca_option,
            (unsigned long)ssl_option->rootca_len, (unsigned long)seg_tls_init_retry_ms());
}

// Open the data socket of the TLS session, not while a task reads it (see seg_sock_open())
static int seg_tls_sock_open(uint8_t sock, uint16_t port) {
    int s;

    seg_u2e_reset();
    if (!seg_rx_lock(SEG_RX_LOCK_WAIT_MS)) {
        return SEG_SOCK_DEFERRED;
    }
    seg_e2u_reset();
    s = wiz_tls_socket(&s2e_tlsContext, sock, port);
    seg_rx_unlock();
    seg_conn_reset();
    return s;
}

// The interrupt of the received data is enabled after the TLS handshake
static void seg_tls_irq_enable(uint8_t sock) {
    uint16_t reg_val;

    reg_val = SIK_RECEIVED & 0x00FF;
    ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

    reg_val =  SIK_RECEIVED & 0x00FF; // except SIK_SENT(send OK) interrupt
    ctlsocket(sock, CS_SET_INTMASK, (void *)&reg_val);

    ctlwizchip(CW_GET_INTRMASK, (void *)&reg_val);
#if (_WIZCHIP_ == W5100S)
    reg_val = (1 << sock);
#elif (_WIZCHIP_ == W5500)
    reg_val = ((1 << sock) << 8) | reg_val;
#endif
    ctlwizchip(CW_SET_INTRMASK, (void *)&reg_val);
}

// SSL: The TCP connection was established, the TLS session is opened (the handshake waits at most max(30 s, recv_timeout))
static void seg_tls_client_connected(uint8_t sock) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
    uint16_t reg_val;
    int ret;

    reg_val = SIK_CONNECTED & 0x00FF;
    ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

    ret = wiz_tls_connect(&s2e_tlsContext,
                          (char *)network_connection->remote_ip,
                          (unsigned int)network_connection->remote_port);
    seg_tls_irq_enable(sock);

    if (ret != 0) { // TLS connection failed
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:TCP_CLIENT_OVER_TLS_MODE: CONNECTION FAILED\r\n");
        }
        return;
    }
    seg_conn.post_connect = 1;
    xSemaphoreGive(seg_e2u_sem);    // The data may be received before the interrupt was enabled

    PRT_SEG(" > SEG:TCP_CLIENT_OVER_TLS_MODE: TCP CLIENT CONNECTED\r\n");
}

void proc_SEG_tcp_client_over_tls(uint8_t sock) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
    struct __serial_command *serial_command = (struct __serial_command *)&get_DevConfig_pointer()->serial_command;

    uint16_t source_port;
    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    // Serial communication mode
    uint8_t serial_mode = get_serial_communation_protocol();

    // Socket state
    uint8_t state;
    int s;

    if (seg_close_poll(sock)) {
        return;
    }
    state = getSn_SR(sock);
    if ((state == SOCK_INIT) || seg_conn.connecting) {
        switch (seg_connect_step(sock, state, "TCP_CLIENT_OVER_TLS_MODE", seg_connect_rcr_ms(), 1)) {
        case SEG_CONN_ESTABLISHED:
            seg_tls_client_connected(sock);
            return;

        case SEG_CONN_CLOSED:
            break;

        default:
            return;
        }
        state = getSn_SR(sock);
    }

    switch (state) {
    case SOCK_ESTABLISHED:
        // Fatal error of the TLS session: The contexts are released only by this task
        if (wiz_tls_is_failed(&s2e_tlsContext)) {
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            break;
        }
        //if(getSn_IR(sock) & Sn_IR_CON)
        if (seg_conn.post_connect) {
            ///////////////////////////////////////////////////////////////////////////////////////////////////
            // S2E: TCP client mode initialize after connection established (only once)
            ///////////////////////////////////////////////////////////////////////////////////////////////////

            // Serial debug message printout
            if (serial_common->serial_debug_en) {
                getsockopt(sock, SO_DESTIP, &destip);
                getsockopt(sock, SO_DESTPORT, &destport);
                PRT_SEG(" > SEG:CONNECTED TO - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
            }

            if (serial_mode == SEG_SERIAL_PROTOCOL_NONE) {
                data_buffer_flush();    // UART Ring buffer clear
            }

            if (tcp_option->inactivity) {
                flag_inactivity = SEG_DISABLE;
                seg_inactivity_timer_start(tcp_option->inactivity);
            }

            if (tcp_option->keepalive_en) {
                seg_keepalive_timer_start(tcp_option->keepalive_wait_time);
            }
            seg_conn.post_connect = 0;
            set_device_status(ST_CONNECT);
        }
        break;

    case SOCK_CLOSE_WAIT:
        // The remaining data is transferred by seg_recv_task until EOF, the buffer must not be used by both tasks
        if (!seg_close_wait_drain(sock, 1)) {
            seg_close_begin(sock);
        }
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        if ((state == SOCK_CLOSED) && seg_tls_init_retry_wait()) {
            break;
        }
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        set_device_status(ST_OPEN);
        if (wiz_tls_init(&s2e_tlsContext, (int *)sock) > 0) {
            tls_init_retry_wait = SEG_DISABLE;

            if (network_connection->fixed_local_port) {
                source_port = network_connection->local_port;
            } else {
                source_port = get_tcp_any_port();
            }

            PRT_SEG(" > TCP CLIENT over TLS: client_any_port = %d\r\n", client_any_port);
            s = seg_tls_sock_open(sock, source_port);
            if (s == SEG_SOCK_DEFERRED) {
                wiz_tls_deinit(&s2e_tlsContext);    // Initialized again in the next pass
                set_wiz_tls_init_state(DISABLE);
                break;
            }
            if (s == sock) {
                // Replace the command mode switch code GAP time (default: 500ms)
                if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                    modeswitch_gap_time = serial_data_packing->packing_time;
                }

                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:TCP_CLIENT_OVER_TLS_MODE:SOCKOPEN\r\n");
                }
                set_wiz_tls_init_state(ENABLE);
                seg_connect_arm(tcp_option->reconnection);
            } else {
                // e.g. SIPR is 0 while DHCP runs again: The contexts are not initialized again in every pass
                PRT_SEG("wiz_tls_socket() failed\r\n");
                seg_tls_retry_later();
                process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            }
        } else {
            seg_tls_init_failed("TCP_CLIENT_OVER_TLS_MODE");
        }
        break;

    default:
        break;
    }
}

#endif

/**
    @brief MQTT / MQTTS: The TCP connection was established, the MQTT session is opened (MQTTS: the TLS session first).
    The waiting is limited by the TLS handshake (max(30 s, recv_timeout)) and by the CONNACK time limit.
*/
static void seg_mqtt_client_connected(uint8_t sock, uint8_t tls) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __mqtt_option *mqtt_option = (struct __mqtt_option *) & (get_DevConfig_pointer()->mqtt_option);
    const char *mode_name = tls ? "MQTTS_CLIENT_MODE" : "MQTT_CLIENT_MODE";
    uint8_t *sub_topic[3] = {mqtt_option->sub_topic_0, mqtt_option->sub_topic_1, mqtt_option->sub_topic_2};
    uint32_t mqtt_conn_timeout = tcp_option->reconnection;
    uint16_t reg_val = SIK_ALL & 0x00FF;
    uint8_t i;
    int ret;

    if (!tls) {
        PRT_SEG(" > SEG:MQTT_CLIENT_MODE:TCP_CONNECTION\r\n");
    }
    ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

#ifdef __USE_S2E_OVER_TLS__
    if (tls) {
        struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
        struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
        struct __ssl_option *ssl_option = (struct __ssl_option *) & (get_DevConfig_pointer()->ssl_option);

        PRT_SEG(" > SEG:MQTTS_CLIENT_MODE:TCP CONNECTED\r\n");

        ret = wiz_tls_connect(&s2e_tlsContext,
                              (char *)network_connection->remote_ip,
                              (unsigned int)network_connection->remote_port);

        if (ret != 0) { // TLS connection failed
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:MQTTS_CLIENT_MODE: CONNECTION FAILED\r\n");
            }
            return;
        }
        PRT_SEG(" > SEG:MQTTS_CLIENT_MODE: SSL CLIENT CONNECTED\r\n");

        // MQTTS connect, 0 is the default waiting time. At least one receive timeout of TLS is needed for CONNACK.
        if ((mqtt_conn_timeout != 0) && (mqtt_conn_timeout < ssl_option->recv_timeout)) {
            mqtt_conn_timeout = ssl_option->recv_timeout;
        }
    }
#endif

    ret = mqtt_transport_connect(&g_mqtt_config, mqtt_conn_timeout);
    if (ret < 0) {
        PRT_SEG(" > SEG:%s:MQTTConnect Err %d\r\n", mode_name, ret);
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        return;
    }
    PRT_SEG(" > SEG:%s:MQTT_CONNECTION\r\n", mode_name);

    for (i = 0; i < 3; i++) {
        if ((sub_topic[i][0] != 0) && (sub_topic[i][0] != 0xFF)) {
            ret = mqtt_transport_subscribe(&g_mqtt_config, mqtt_option->qos, (char *)sub_topic[i]);
            if (ret < 0) {
                PRT_SEG(" > SEG:%s:MQTTSubscribe Err %d\r\n", mode_name, ret);
                process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
                return;
            }
        }
    }
    PRT_SEG(" > SEG:%s:MQTTSubscribed\r\n", mode_name);
    seg_conn.post_connect = 1;
}

void proc_SEG_mqtt_client(uint8_t sock) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
    struct __serial_command *serial_command = (struct __serial_command *)&get_DevConfig_pointer()->serial_command;
    struct __mqtt_option *mqtt_option = (struct __mqtt_option *) & (get_DevConfig_pointer()->mqtt_option);

    uint16_t source_port;
    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    uint8_t serial_mode = get_serial_communation_protocol();
    uint8_t state;
    int8_t s;
    int ret;

    if (seg_close_poll(sock)) {
        return;
    }
    state = getSn_SR(sock);
    // MQTT connect
    if ((state == SOCK_INIT) || seg_conn.connecting) {
        switch (seg_connect_step(sock, state, "MQTT_CLIENT_MODE", seg_connect_rcr_ms(), 1)) {
        case SEG_CONN_ESTABLISHED:
            seg_mqtt_client_connected(sock, 0);
            return;

        case SEG_CONN_CLOSED:
            break;

        default:
            return;
        }
        state = getSn_SR(sock);
    }

    switch (state) {
    case SOCK_ESTABLISHED:
        if (mqtt_transport_is_failed(&g_mqtt_config)) {
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            break;
        }
        if (seg_conn.post_connect) {
            // Serial debug message printout
            if (serial_common->serial_debug_en) {
                getsockopt(sock, SO_DESTIP, &destip);
                getsockopt(sock, SO_DESTPORT, &destport);
                PRT_SEG(" > SEG:CONNECTED TO - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
            }

            if (serial_mode == SEG_SERIAL_PROTOCOL_NONE) {
                data_buffer_flush();    // UART Ring buffer clear
            }

            if (tcp_option->inactivity) {
                flag_inactivity = SEG_DISABLE;
                seg_inactivity_timer_start(tcp_option->inactivity);
            }

            if (tcp_option->keepalive_en) {
                seg_keepalive_timer_start(tcp_option->keepalive_wait_time);
            }
            seg_conn.post_connect = 0;
            set_device_status(ST_CONNECT);
        }
        // D-12 (1): MQTT_ProcessLoop() is called by seg_mqtt_yield_task, which is created only at the boot when the mode is
        // MQTT or MQTTS. After a change to MQTT at runtime seg_task processes the session (as MQTTS): the received messages,
        // PINGREQ and the acknowledgements of QoS 1 / 2.
        if (seg_mqtt_yield_task_handle == NULL) {
            process_mqtt_session();
        }
        break;

    case SOCK_CLOSE_WAIT:
        seg_close_begin(sock);
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        set_device_status(ST_OPEN);

        if (network_connection->fixed_local_port) {
            source_port = network_connection->local_port;
        } else {
            source_port = get_tcp_any_port();
        }

        PRT_SEG(" > MQTT CLIENT: client_any_port = %d\r\n", client_any_port);
        s = seg_sock_open(sock, Sn_MR_TCP, source_port, (SF_TCP_NODELAY | SF_IO_NONBLOCK), SEG_ENABLE);
        if (s == SEG_SOCK_DEFERRED) {
            break;
        }
        mbTCPSessionStart();    // Drop the incomplete Modbus frame of the previous session

        if (s == sock) {
            // Replace the command mode switch code GAP time (default: 500ms)
            if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                modeswitch_gap_time = serial_data_packing->packing_time;
            }

            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:MQTT_CLIENT_MODE:SOCKOPEN\r\n");
            }
            seg_connect_arm(tcp_option->reconnection);
        } else {
            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:MQTT_CLIENT_MODE:SOCKOPEN FAILED\r\n");
            }
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            break;
        }

        ret = mqtt_transport_init(sock, &g_mqtt_config, true, 0, g_recv_mqtt_buf,
                                  DATA_BUF_SIZE, &g_transport_interface, &g_network_context,
                                  mqtt_option->client_id, mqtt_option->user_name, mqtt_option->password, mqtt_option->keepalive, mqtt_subscribeMessageHandler);
        if (ret < 0) {
            PRT_SEG(" > SEG:MQTT_CLIENT_MODE:INITIALIZE FAILED\r\n");
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        }
        break;

    default:
        break;
    }
}

#ifdef __USE_S2E_OVER_TLS__
void proc_SEG_mqtts_client(uint8_t sock) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
    struct __serial_command *serial_command = (struct __serial_command *)&get_DevConfig_pointer()->serial_command;
    struct __mqtt_option *mqtt_option = (struct __mqtt_option *) & (get_DevConfig_pointer()->mqtt_option);

    uint16_t source_port;
    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    uint8_t serial_mode = get_serial_communation_protocol();
    uint8_t state;
    int s;
    int ret;

    if (seg_close_poll(sock)) {
        return;
    }
    state = getSn_SR(sock);
    if ((state == SOCK_INIT) || seg_conn.connecting) {
        switch (seg_connect_step(sock, state, "MQTTS_CLIENT_MODE", seg_connect_rcr_ms(), 1)) {
        case SEG_CONN_ESTABLISHED:
            seg_mqtt_client_connected(sock, 1);
            return;

        case SEG_CONN_CLOSED:
            break;

        default:
            return;
        }
        state = getSn_SR(sock);
    }

    switch (state) {
    case SOCK_ESTABLISHED:
        // Fatal error of the TLS session: The contexts are released only by this task
        if (wiz_tls_is_failed(&s2e_tlsContext) || mqtt_transport_is_failed(&g_mqtt_config)) {
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            break;
        }
        if (seg_conn.post_connect) {
            // Serial debug message printout
            if (serial_common->serial_debug_en) {
                getsockopt(sock, SO_DESTIP, &destip);
                getsockopt(sock, SO_DESTPORT, &destport);
                PRT_SEG(" > SEG:CONNECTED TO - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
            }

            if (serial_mode == SEG_SERIAL_PROTOCOL_NONE) {
                data_buffer_flush();
            }

            if (tcp_option->inactivity) {
                flag_inactivity = SEG_DISABLE;
                seg_inactivity_timer_start(tcp_option->inactivity);
            }

            if (tcp_option->keepalive_en) {
                seg_keepalive_timer_start(tcp_option->keepalive_wait_time);
            }
            seg_conn.post_connect = 0;
            set_device_status(ST_CONNECT);
        }
        // MQTT_ProcessLoop() is called by seg_mqtt_yield_task. The task is created only at the boot, when the mode is MQTT or MQTTS.
        if (seg_mqtt_yield_task_handle == NULL) {
            process_mqtt_session();
        }
        break;

    case SOCK_CLOSE_WAIT:
        seg_close_begin(sock);
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        if ((state == SOCK_CLOSED) && seg_tls_init_retry_wait()) {
            break;
        }
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        set_device_status(ST_OPEN);

        if (wiz_tls_init(&s2e_tlsContext, (int *)sock) > 0) {
            tls_init_retry_wait = SEG_DISABLE;

            if (network_connection->fixed_local_port) {
                source_port = network_connection->local_port;
            } else {
                source_port = get_tcp_any_port();
            }

            PRT_SEG(" > MQTTS_CLIENT_MODE:client_any_port = %d\r\n", client_any_port);
            s = seg_tls_sock_open(sock, source_port);
            if (s == SEG_SOCK_DEFERRED) {
                wiz_tls_deinit(&s2e_tlsContext);    // Initialized again in the next pass
                set_wiz_tls_init_state(DISABLE);
                break;
            }

            if (s == sock) {
                // Replace the command mode switch code GAP time (default: 500ms)
                if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                    modeswitch_gap_time = serial_data_packing->packing_time;
                }

                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:MQTTS_CLIENT_MODE:SOCKOPEN\r\n");
                }
                set_wiz_tls_init_state(ENABLE);
                seg_connect_arm(tcp_option->reconnection);

                ret = mqtt_transport_init(sock, &g_mqtt_config, true, 1, g_recv_mqtt_buf,
                                          DATA_BUF_SIZE, &g_transport_interface, &g_network_context,
                                          mqtt_option->client_id, mqtt_option->user_name, mqtt_option->password, mqtt_option->keepalive, mqtt_subscribeMessageHandler);
                if (ret < 0) {
                    process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
                    PRT_SEG(" > SEG:MQTTS_CLIENT_MODE:INITIALIZE FAILED\r\n");
                }
            } else {
                // e.g. SIPR is 0 while DHCP runs again: The contexts are not initialized again in every pass,
                // the MQTT transport is not initialized without the socket
                PRT_SEG("wiz_tls_socket() failed\r\n");
                seg_tls_retry_later();
                process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            }
        } else {
            seg_tls_init_failed("MQTTS_CLIENT_MODE");
        }
        break;

    default:
        break;
    }
}
#endif // __USE_S2E_OVER_TLS__

void proc_SEG_tcp_server(uint8_t sock) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_command *serial_command = (struct __serial_command *) & (get_DevConfig_pointer()->serial_command);
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);

    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    // Serial communication mode
    uint8_t serial_mode = get_serial_communation_protocol();

    // Socket state
    uint8_t state;
    int8_t s;
    uint16_t reg_val;

    if (seg_close_poll(sock)) {
        return;
    }
    state = getSn_SR(sock);
    switch (state) {
    case SOCK_INIT:
        break;

    case SOCK_LISTEN:
        break;

    case SOCK_ESTABLISHED:
        if (getSn_IR(sock) & Sn_IR_CON) {
            ///////////////////////////////////////////////////////////////////////////////////////////////////
            // S2E: TCP server mode initialize after connection established (only once)
            ///////////////////////////////////////////////////////////////////////////////////////////////////

            // Interrupt clear
            // setSn_IR(sock, Sn_IR_CON);
            // reg_val = (SIK_CONNECTED | SIK_DISCONNECTED | SIK_RECEIVED | SIK_TIMEOUT) & 0x00FF; // except SIK_SENT(send OK) interrupt
            reg_val = SIK_CONNECTED & 0x00FF; // except SIK_SENT(send OK) interrupt
            ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

            // Serial debug message printout
            if (serial_common->serial_debug_en) {
                getsockopt(sock, SO_DESTIP, &destip);
                getsockopt(sock, SO_DESTPORT, &destport);
                PRT_SEG(" > SEG:CONNECTED FROM - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
            }

            if (serial_mode == SEG_SERIAL_PROTOCOL_NONE) {
                data_buffer_flush();    // UART Ring buffer clear
            }

            if (tcp_option->inactivity) {
                flag_inactivity = SEG_DISABLE;
                seg_inactivity_timer_start(tcp_option->inactivity);
            }

            if (tcp_option->keepalive_en) {
                seg_keepalive_timer_start(tcp_option->keepalive_wait_time);
            }

            if (tcp_option->pw_connect_en) { // TCP server mode only (+ mixed_server)
                flag_auth_time = SEG_DISABLE;
                seg_auth_timer_start();
            }
            set_device_status(ST_CONNECT);
        }
        break;

    case SOCK_CLOSE_WAIT:
        if (!seg_close_wait_drain(sock, 0)) {
            seg_close_begin(sock);
        }
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        set_device_status(ST_OPEN);

        s = seg_sock_open(sock, Sn_MR_TCP, network_connection->local_port, SEG_SERVER_SOCK_FLAG, SEG_ENABLE);
        if (s == SEG_SOCK_DEFERRED) {
            break;
        }
        mbTCPSessionStart();    // Drop the incomplete Modbus frame of the previous session

        if (s == sock) {
            // Replace the command mode switch code GAP time (default: 500ms)
            if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                modeswitch_gap_time = serial_data_packing->packing_time;
            }

            // TCP Server listen
            seg_session_start();
            listen(sock);

            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:TCP_SERVER_MODE:SOCKOPEN\r\n");
            }
        } else {
            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:TCP_SERVER_MODE:SOCKOPEN FAILED\r\n");
            }
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
        }
        break;

    default:
        break;
    }
}

void proc_SEG_tcp_mixed(uint8_t sock) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
    struct __serial_command *serial_command = (struct __serial_command *)&get_DevConfig_pointer()->serial_command;
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);

    uint16_t source_port = 0;
    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    // Socket state
    uint8_t state;
    int8_t s;
    uint16_t reg_val;

    if (seg_close_poll(sock)) {
        return;
    }
    state = getSn_SR(sock);
    // TCP connect of the client: The timeout of the chip closes the socket, the backstop is used only when it doesn't
    if ((mixed_state == MIXED_CLIENT) && ((state == SOCK_INIT) || seg_conn.connecting)) {
        switch (seg_connect_step(sock, state, "TCP_MIXED_MODE", seg_connect_backstop_ms(), 0)) {
        case SEG_CONN_EXCEPTION:
#ifdef MIXED_CLIENT_LIMITED_CONNECT
            process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            seg_mixed_server_fallback();
#endif
            return;

        case SEG_CONN_FAILED:
            seg_mixed_attempt_failed();     // The CLOSED case opens the socket again: the client, or the server after the last attempt
            return;

        case SEG_CONN_CLOSED:
            seg_mixed_attempt_failed();
            break;

        case SEG_CONN_PEER_CLOSED:  // Accepted, then closed by the peer: An attempt (as before), the data is transferred, then closed
            mixed_retry_wait = SEG_ENABLE;  // Connected again after the interval, or the server after the last attempt
            seg_mixed_attempt_failed();
            break;

        case SEG_CONN_ESTABLISHED:
            break;

        default:
            return;
        }
        state = getSn_SR(sock);
    }

    switch (state) {
    case SOCK_INIT:
        break;

    case SOCK_LISTEN:
        break;

    case SOCK_ESTABLISHED:
        if (getSn_IR(sock) & Sn_IR_CON) {
            ///////////////////////////////////////////////////////////////////////////////////////////////////
            // S2E: TCP mixed (server or client) mode initialize after connection established (only once)
            ///////////////////////////////////////////////////////////////////////////////////////////////////
            reg_val = SIK_CONNECTED & 0x00FF;
            ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

            // Serial debug message printout
            if (serial_common->serial_debug_en) {
                getsockopt(sock, SO_DESTIP, &destip);
                getsockopt(sock, SO_DESTPORT, &destport);

                if (mixed_state == MIXED_SERVER) {
                    PRT_SEG(" > SEG:CONNECTED FROM - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
                } else {
                    PRT_SEG(" > SEG:CONNECTED TO - %d.%d.%d.%d : %d\r\n", destip[0], destip[1], destip[2], destip[3], destport);
                }
            }

            if (tcp_option->inactivity) {
                flag_inactivity = SEG_DISABLE;
                seg_inactivity_timer_start(tcp_option->inactivity);
            }

            if (tcp_option->keepalive_en) {
                seg_keepalive_timer_start(tcp_option->keepalive_wait_time);
            }

            set_device_status(ST_CONNECT);
            // Check the connection password auth timer
            if (mixed_state == MIXED_SERVER) {
                // Connection Password option: TCP server mode only (+ mixed_server)
                data_buffer_flush();
                flag_auth_time = SEG_DISABLE;
                if (tcp_option->pw_connect_en == SEG_ENABLE) {
                    seg_auth_timer_start();
                }
            } else {
                if (get_data_buffer_usedsize() || u2e_size) {
                    xSemaphoreGive(seg_u2e_sem);
                }
                mixed_state = MIXED_SERVER;
            }
            mixed_reconnection_count = 0;
        }
        break;

    case SOCK_CLOSE_WAIT:
        PRT_SEG("case SOCK_CLOSE_WAIT\r\n");
        if (!seg_close_wait_drain(sock, 0)) {
            seg_close_begin(sock);
        }
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        PRT_SEG("case SOCK_FIN_WAIT or SOCK_CLOSED\r\n");
        set_device_status(ST_OPEN);
        process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);

        flag_mixed_client = (mixed_state == MIXED_SERVER) ? SEG_DISABLE : SEG_ENABLE;
        if (mixed_state == MIXED_SERVER) { // MIXED_SERVER
            data_buffer_flush();

            s = seg_sock_open(sock, Sn_MR_TCP, network_connection->local_port, (SF_TCP_NODELAY | SF_IO_NONBLOCK), SEG_ENABLE);
            if (s == SEG_SOCK_DEFERRED) {
                break;
            }
            mbTCPSessionStart();    // Drop the incomplete Modbus frame of the previous session

            if (s == sock) {
                // Replace the command mode switch code GAP time (default: 500ms)
                if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                    modeswitch_gap_time = serial_data_packing->packing_time;
                }

                // TCP Server listen
                seg_session_start();
                listen(sock);

                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:TCP_MIXED_MODE:SERVER_SOCKOPEN\r\n");
                }
            } else {
                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:TCP_MIXED_MODE:SERVER_SOCKOPEN FAILED\r\n");
                }
                process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            }
        } else { // MIXED_CLIENT
            PRT_INFO(" > SEG:TCP_MIXED_MODE:CLIENT_SOCKCLOSED\r\n");
            flag_connect_msg = SEG_DISABLE;     // The previous session may be closed by the link loss
            flag_auth_notify = SEG_DISABLE;
            if (network_connection->fixed_local_port) {
                source_port = network_connection->local_port;
            } else {
                source_port = get_tcp_any_port();
            }

#ifdef _SEG_DEBUG_
            PRT_SEG(" > TCP CLIENT: any_port = %d\r\n", source_port);
#endif
            // The serial data is sent after the connection
            s = seg_sock_open(sock, Sn_MR_TCP, source_port, (SF_TCP_NODELAY | SF_IO_NONBLOCK), SEG_DISABLE);
            if (s == SEG_SOCK_DEFERRED) {
                break;
            }
            mbTCPSessionStart();    // Drop the incomplete Modbus frame of the previous session

            if (s == sock) {
                // Replace the command mode switch code GAP time (default: 500ms)
                if ((serial_command->serial_command == SEG_ENABLE) && serial_data_packing->packing_time) {
                    modeswitch_gap_time = serial_data_packing->packing_time;
                }

                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:TCP_MIXED_MODE:CLIENT_SOCKOPEN\r\n");
                }
                if (mixed_reconnection_count || mixed_retry_wait) {     // The first attempt is made at once
                    seg_connect_arm(tcp_option->reconnection);
                }
                mixed_retry_wait = SEG_DISABLE;
            } else {
                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:TCP_MIXED_MODE:CLIENT_SOCKOPEN FAILED\r\n");
                }
                process_socket_termination(sock, SOCK_TERMINATION_DELAY, FALSE);
            }
        }
        break;

    default:
        break;
    }
}

// The answer to the data written by the SPI master: The next command is accepted after it
static void seg_spi_u2e_finish(uint8_t ok) {
    u2e_size = 0;
    u2e_busy = SEG_DISABLE;
    spi_u2e_wait = SEG_DISABLE;
    if (ok) {
        spi_send_ack();
    } else {
        spi_send_nack();
    }
    seg_spi_write_released();   // L2: Before the resume
    spi_rx_resume();            // S2: The mask of the block, never the NVIC of a core
}

/**
    @brief TCP server: The sending was busy. The progress is the sent data (stall_active cleared) or the growth of the free size.
    @return 1: No progress for SEG_SEND_STALL_TIMEOUT_MS
*/
static uint8_t seg_send_stalled(uint8_t sock) {
    uint16_t fsr = getSn_TX_FSR(sock);
    TickType_t now = xTaskGetTickCount();

    if (!seg_conn.stall_active || (fsr > seg_conn.stall_fsr)) {
        seg_conn.stall_active = 1;
        seg_conn.stall_tick = now;
        seg_conn.stall_fsr = fsr;
        return 0;
    }
    seg_conn.stall_fsr = fsr;
    return ((now - seg_conn.stall_tick) >= pdMS_TO_TICKS(SEG_SEND_STALL_TIMEOUT_MS)) ? 1 : 0;
}

/**
    @brief Send the serial data to the peer. Called with seg_critical_sem, it never waits for the network.
    @return SEG_U2E_*: BUSY is retried by seg_u2e_task without the lock.
    The whole g_send_buf[0, u2e_size) is sent, the sent part is removed from its head.
    SPI: ACK when the whole data was sent, NACK when it was dropped. BUSY and IDLE are answered by seg_u2e_task.
*/
int uart_to_ether(uint8_t sock) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);
    struct __mqtt_option *mqtt_option = (struct __mqtt_option *) & (get_DevConfig_pointer()->mqtt_option);

    uint16_t len;
    int sent_len = 0;
    uint8_t working_mode = get_session_mode();
    uint8_t spi = get_uart_spi_if();
    uint8_t udp_dest_ip[4];
    uint8_t stream = SEG_ENABLE;    // TCP / UDP: SOCK_BUSY is possible. TLS / MQTT: The data is sent completely or the session failed.

    // The data must not be sent before the authentication, the serial data is kept in the ring buffer
    if (!seg_peer_authorized() || (flag_connect_msg == SEG_ENABLE) || (flag_mode_change == SEG_ENABLE)) {
        if (spi && (u2e_size > 0)) {
            seg_spi_u2e_finish(SEG_DISABLE);
        }
        return SEG_U2E_IDLE;
    }

    // UART ring buffer -> user's buffer. The data released before is sent as it is, without the packing condition.
    if (spi || u2e_busy) {
        len = (u2e_size > 0) ? u2e_size : 0;
    } else {
        len = get_serial_data();
    }
    if (len == 0) {
        u2e_busy = SEG_DISABLE;
        return SEG_U2E_IDLE;
    }

    if (!u2e_busy) {    // The first attempt of this data
        serial_input_time = 0;
        enable_serial_input_timer = 0;
        flag_serial_input_time_elapse = SEG_DISABLE;

        seg_inactivity_timer_reset();

        if ((serial_common->serial_debug_en == SEG_DEBUG_S2E) || (serial_common->serial_debug_en == SEG_DEBUG_ALL)) {
            debugSerial_dataTransfer(g_send_buf, len, SEG_DEBUG_S2E);
        }
    }

    if (working_mode == UDP_MODE) {
        // T-0608: The name of the remote host is not resolved (yet): The data is not sent to an old address, it is dropped
        if (!seg_remote_ip(udp_dest_ip)) {
            if (serial_common->serial_debug_en) {
                PRT_SEG(" > SEG:UDP_MODE:DATA DROPPED - Remote host name not resolved\r\n");
            }
            if (spi) {
                seg_spi_u2e_finish(SEG_DISABLE);
                return SEG_U2E_FAILED;
            }
            u2e_size = 0;   // Not sent later either (Q-02 A)
            u2e_busy = SEG_DISABLE;
            return SEG_U2E_IDLE;
        }
        if ((udp_dest_ip[0] == 0x00) &&
                (udp_dest_ip[1] == 0x00) &&
                (udp_dest_ip[2] == 0x00) &&
                (udp_dest_ip[3] == 0x00)) {
            if ((peerip[0] == 0x00) && (peerip[1] == 0x00) && (peerip[2] == 0x00) && (peerip[3] == 0x00)) {
                if (serial_common->serial_debug_en) {
                    PRT_SEG(" > SEG:UDP_MODE:DATA SEND FAILED - UDP Peer IP/Port required (0.0.0.0)\r\n");
                }
                // No destination: UART keeps the data as before, SPI answers at once
                if (spi) {
                    seg_spi_u2e_finish(SEG_DISABLE);
                    return SEG_U2E_FAILED;
                }
                return SEG_U2E_IDLE;
            } else {
                sent_len = (int)sendto(sock, g_send_buf, len, peerip, peerport);    // UDP 1:N mode
            }
        } else {
            sent_len = (int)sendto(sock, g_send_buf, len, udp_dest_ip, network_connection->remote_port);    // UDP 1:1 mode
        }
    } else if (network_connection->working_state == ST_CONNECT) {
        if (working_mode == MQTT_CLIENT_MODE || working_mode == MQTTS_CLIENT_MODE) {
            stream = SEG_DISABLE;
            sent_len = wizchip_mqtt_publish(&g_mqtt_config, mqtt_option->pub_topic, mqtt_option->qos, g_send_buf, len);
        }
#ifdef __USE_S2E_OVER_TLS__
        else if (working_mode == SSL_TCP_CLIENT_MODE) {
            stream = SEG_DISABLE;
            sent_len = wiz_tls_write(&s2e_tlsContext, g_send_buf, len);
        }
#endif
        else {
            sent_len = (int)send(sock, g_send_buf, len);
        }

        if (tcp_option->keepalive_en == ENABLE && flag_first_keepalive == DISABLE) {
            flag_first_keepalive = ENABLE;
            if (seg_keepalive_timer != NULL) {
                xTimerStart(seg_keepalive_timer, 0);
            }
        }
    } else {
        // Not connected: UART keeps the data as before, SPI waits within SEG_SPI_SEND_WAIT_MS (seg_u2e_task)
        u2e_busy = SEG_DISABLE;
        return spi ? SEG_U2E_BUSY : SEG_U2E_IDLE;
    }

    if (sent_len > 0) {
        seg_conn.stall_active = 0;
        if (sent_len < len) {   // The rest is sent next time, the head is never sent again
            memmove(g_send_buf, g_send_buf + sent_len, len - sent_len);
            u2e_size = len - sent_len;
            u2e_busy = SEG_ENABLE;
            return SEG_U2E_BUSY;
        }
        u2e_size = 0;
        u2e_busy = SEG_DISABLE;
        if (spi) {
            seg_spi_u2e_finish(SEG_ENABLE);
        }
        return SEG_U2E_SENT;
    }

    if ((sent_len == SOCK_BUSY) && stream) {
        u2e_busy = SEG_ENABLE;
        // TCP server (T-0704): The peer doesn't take the data, the session is closed instead of waiting without limit.
        // The other modes keep the data and retry as before.
        if ((working_mode == TCP_SERVER_MODE) && seg_send_stalled(sock)) {
            PRT_SEG(" > SEG:TCP_SERVER_MODE:SEND STALLED, the session is closed\r\n");
            request_socket_termination();
        } else {
            return SEG_U2E_BUSY;
        }
    }

    // The error of the socket or the session, or the stalled sending: The data is dropped
    u2e_size = 0;
    u2e_busy = SEG_DISABLE;
    seg_conn.stall_active = 0;
    if (spi) {
        seg_spi_u2e_finish(SEG_DISABLE);
    }
    return SEG_U2E_FAILED;
}

uint16_t get_serial_data(void) {
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);

    uint16_t i;
    uint16_t len;
    int32_t ch;

    // The buffer is full: The data has to be sent without waiting for the packing condition
    if (u2e_size >= DATA_BUF_SIZE) {
        return u2e_size;
    }

    len = get_data_buffer_usedsize();

    if ((len + u2e_size) >= DATA_BUF_SIZE) { // Avoiding u2e buffer (g_send_buf) overflow
        // serial data length value update for avoiding u2e buffer overflow
        len = DATA_BUF_SIZE - u2e_size;
    }

    if ((!serial_data_packing->packing_time) &&
            (!serial_data_packing->packing_size) &&
            (!serial_data_packing->packing_delimiter[0])) { // No Data Packing tiem / size / delimiters.
        // ## 20150427 bugfix: Incorrect serial data storing (UART ring buffer to g_send_buf)
        for (i = 0; i < len; i++) {
            // The ring buffer can be flushed by the UART interrupt
            if ((ch = data_buffer_getc_nonblk()) == RET_NOK) {
                break;
            }
            g_send_buf[u2e_size++] = (uint8_t)ch;
        }

        return u2e_size;
    } else {
        /* Checking Data packing options */
        for (i = 0; i < len; i++) {
            if ((ch = data_buffer_getc_nonblk()) == RET_NOK) {
                break;
            }
            g_send_buf[u2e_size++] = (uint8_t)ch;

            // Packing delimiter: character option
            if ((serial_data_packing->packing_delimiter[0] != 0x00) &&
                    (serial_data_packing->packing_delimiter[0] == g_send_buf[u2e_size - 1])) {
                return u2e_size;
            }

            // Packing delimiter: size option
            if ((serial_data_packing->packing_size != 0) && (serial_data_packing->packing_size == u2e_size)) {
                return u2e_size;
            }
        }

        // No more data can be stored
        if (u2e_size >= DATA_BUF_SIZE) {
            return u2e_size;
        }
    }

    // Packing delimiter: time option
    if ((serial_data_packing->packing_time != 0) && (u2e_size != 0) && (flag_serial_input_time_elapse)) {
        if (get_data_buffer_usedsize() == 0) {
            flag_serial_input_time_elapse = SEG_DISABLE;    // ##
        }

        return u2e_size;
    }

    return 0;
}

#ifdef __USE_S2E_OVER_TLS__
/**
    @brief Receive the data of the TLS session.
    @return The number of the bytes, 0: No data. The session with the fatal error is closed by seg_task.
*/
static int seg_tls_recv(uint8_t sock, uint8_t *buf, uint16_t size) {
    uint16_t reg_val = SIK_RECEIVED & 0x00FF;
    int ret;

    while (1) {
        // Clear the interrupt before reading: The data received in the meantime is notified again
        ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);
        ret = wiz_tls_read(&s2e_tlsContext, buf, size);
        if (ret > 0) {
            e2u_progress++;
            return ret;
        }
        if (ret < 0) {
            xSemaphoreGive(seg_sem);
            return 0;
        }
        // The record without the application data, or the record was not received completely
        if (getSn_RX_RSR(sock) == 0) {
            return 0;
        }
        vTaskDelay(1);
    }
}
#endif

// The working mode of the current session. It is read before flag_mode_change is checked,
// because request_working_mode() sets the flag before the mode is changed.
static uint8_t get_session_mode(void) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    return *(volatile uint8_t *)&network_connection->working_mode;
}

// The data of the previous session can be read until the socket is opened again, its result must not remain
static void seg_session_start(void) {
    taskENTER_CRITICAL();
    seg_session_cnt++;
    flag_connect_pw_auth = SEG_DISABLE;
    flag_auth_notify = SEG_DISABLE;
    flag_connect_msg = SEG_DISABLE;
    taskEXIT_CRITICAL();
}

/**
    @brief Connection password authentication by the data received in this session
    @param session The value of seg_session_cnt before the data was received
    @param len The length of the data in g_recv_buf, it is not transferred to the serial
    @return SEG_ENABLE: Authenticated / SEG_DISABLE: Failed, seg_task closes the connection
*/
static uint8_t process_connect_pw_auth(uint8_t sock, uint32_t session, uint16_t len) {
    uint8_t ret = SEG_DISABLE;
    uint8_t closed;

    (void)sock;
    if ((len > 0) && (check_connect_pw_auth(g_recv_buf, len) == SEG_ENABLE)) {
        ret = SEG_ENABLE;
    }
    if (len > 0) {
        memset(g_recv_buf, 0x00, len);  // The password must not remain
    }

    // The result must not be applied to the next session
    taskENTER_CRITICAL();
    closed = (session != seg_session_cnt);
    if (!closed) {
        flag_connect_pw_auth = ret;
        flag_auth_notify = ret;
    }
    taskEXIT_CRITICAL();
    if (closed) {
        return SEG_DISABLE;
    }

    if (seg_auth_timer != NULL) {
        xTimerStop(seg_auth_timer, 0);
    }
    if (ret == SEG_ENABLE) {
        xSemaphoreGive(seg_sem);    // The connection message is sent by seg_task
    } else {
        request_socket_termination();   // This task must not wait for the peer (T-0704)
    }
    return ret;
}

// TCP server / mixed (server side): The first data of the peer is the connection password
static uint8_t seg_pw_auth_needed(uint8_t working_mode) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);

    if (!((working_mode == TCP_SERVER_MODE) || ((working_mode == TCP_MIXED_MODE) && (mixed_state == MIXED_SERVER)))) {
        return SEG_DISABLE;
    }
    return (tcp_option->pw_connect_en == SEG_ENABLE) && (flag_connect_pw_auth == SEG_DISABLE);
}

static void seg_udp_peer_print(void) {
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);

    if (memcmp(peerip_tmp, peerip, 4) !=  0) {
        memcpy(peerip_tmp, peerip, 4);
        if (serial_common->serial_debug_en) {
            PRT_SEG(" > UDP Peer IP/Port: %d.%d.%d.%d : %d\r\n", peerip[0], peerip[1], peerip[2], peerip[3], peerport);
        }
    }
}

/**
    @brief Read the data of the session (TCP / UDP) into g_recv_buf.
    With seg_rx_lock the socket is not closed or opened during the read. RSR is read just before the read and the read never
    exceeds it. The interrupt is cleared before the read, so the data received after it is notified again.
    @return The length, 0: No data, or the session ended
*/
static int seg_sock_read(uint8_t sock, uint8_t working_mode, uint32_t session) {
    uint16_t reg_val = SIK_RECEIVED & 0x00FF;
    uint16_t len;
    int32_t ret = 0;

    if (!seg_rx_lock(SEG_RX_LOCK_WAIT_MS)) {
        xSemaphoreGive(seg_e2u_sem);    // Read by the next call
        return 0;
    }
    if (session == seg_session_cnt) {
        ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);
        len = getSn_RX_RSR(sock);
        if (len > DATA_BUF_SIZE) {
            len = DATA_BUF_SIZE;    // avoiding buffer overflow
        }
        if (len > 0) {
            if (working_mode == UDP_MODE) {
                ret = recvfrom(sock, g_recv_buf, len, peerip, &peerport);
            } else {
                ret = recv(sock, g_recv_buf, len);
            }
        }
        if (session != seg_session_cnt) {
            ret = 0;    // The session ended during the read: The data is not used
        }
    }
    seg_rx_unlock();
    return (ret > 0) ? (int)ret : 0;
}

// The rest of the data in the socket is read by the next call: Its interrupt was cleared before this read
static void seg_e2u_next(uint8_t sock) {
    if (getSn_RX_RSR(sock) > 0) {
        xSemaphoreGive(seg_e2u_sem);
    }
}

/**
    @brief Transfer the data in g_recv_buf (e2u_size) to the serial.
    @return 1: Transferred, e2u_size is 0 / 0: Held back by the flow control, transferred by a later call
*/
static uint8_t seg_e2u_uart_output(void) {
    struct __serial_option *serial_option = (struct __serial_option *) & (get_DevConfig_pointer()->serial_option);
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);
    uint16_t i;

    if ((e2u_size <= 0) || (e2u_size > DATA_BUF_SIZE)) {
        e2u_size = 0;
        return 1;
    }
    if (serial_option->flow_control == flow_rts_cts) {
#ifdef __USE_GPIO_HARDWARE_FLOWCONTROL__
        if (get_uart_cts_pin() != UART_CTS_LOW) {
            return 0;    // DATA0 (RS-232) only
        }
#else
        ; // check the CTS reg
#endif
    }
    if ((serial_option->dsr_en == SEG_ENABLE) && (get_flowcontrol_dsr_pin() == IO_HIGH)) {  // DTR / DSR handshake (flow control)
        return 0;
    }
    //////////////////////////////////////////////////////////////////////
#ifdef __USE_UART_485_422__
    if ((serial_option->uart_interface == UART_IF_RS422) ||
            (serial_option->uart_interface == UART_IF_RS485)) {
        if ((serial_common->serial_debug_en == SEG_DEBUG_E2S) || (serial_common->serial_debug_en == SEG_DEBUG_ALL)) {
            debugSerial_dataTransfer(g_recv_buf, e2u_size, SEG_DEBUG_E2S);
        }

        uart_rs485_enable();
        for (i = 0; i < e2u_size; i++) {
            platform_uart_putc(g_recv_buf[i]);
            e2u_progress++;
        }
        uart_rs485_disable();

        e2u_size = 0;
        return 1;
    }
#endif
    //////////////////////////////////////////////////////////////////////
    if ((serial_option->flow_control == flow_xon_xoff) && (isXON != SEG_ENABLE)) {
        return 0;
    }
    if ((serial_common->serial_debug_en == SEG_DEBUG_E2S) || (serial_common->serial_debug_en == SEG_DEBUG_ALL)) {
        debugSerial_dataTransfer(g_recv_buf, e2u_size, SEG_DEBUG_E2S);
    }

    for (i = 0; i < e2u_size; i++) {
        platform_uart_putc(g_recv_buf[i]);
        e2u_progress++;
    }
    e2u_size = 0;
    return 1;
}

/**
    @brief Ethernet -> serial (UART) for the session and the mode read by the caller (the session, then the mode, then
    the flag: request_working_mode() sets the flag before the mode is changed).
    The data held back by the flow control is never overwritten: Nothing is read until it was transferred.
*/
static void seg_ether_to_uart(uint8_t sock, uint32_t session, uint8_t working_mode) {
    int len;

    if ((flag_mode_change == SEG_ENABLE) || (session != seg_session_cnt)) {   // The session is closed by seg_task
        return;
    }
    if ((e2u_size != 0) && !seg_e2u_uart_output()) {
        return;
    }

#ifdef __USE_S2E_OVER_TLS__
    if (working_mode == SSL_TCP_CLIENT_MODE) {
        while ((len = seg_tls_recv(sock, g_recv_buf, DATA_BUF_SIZE)) > 0) {
            e2u_size = len;
            seg_inactivity_timer_reset();
            if (!seg_e2u_uart_output()) {
                break;      // Not transferred by the flow control
            }
        }
        return;
    }
#endif
    if ((working_mode == MQTT_CLIENT_MODE) || (working_mode == MQTTS_CLIENT_MODE)) {
        return;     // The message is given by process_mqtt_session()
    }

    // H/W Socket buffer -> User's buffer: One chunk for one call
    len = seg_sock_read(sock, working_mode, session);
    if (len <= 0) {
        return;
    }
    seg_inactivity_timer_reset();
    if (working_mode == UDP_MODE) {
        seg_udp_peer_print();
    }
    if (seg_pw_auth_needed(working_mode)) {
        if (process_connect_pw_auth(sock, session, len) == SEG_ENABLE) {
            seg_e2u_next(sock);
        }
        return;
    }
    e2u_size = len;
    if (seg_e2u_uart_output()) {
        seg_e2u_next(sock);
    }
}

// Ethernet -> serial (UART), called by seg_recv_task
void ether_to_uart(uint8_t sock) {
    uint32_t session = seg_session_cnt;
    uint8_t working_mode = get_session_mode();

    seg_ether_to_uart(sock, session, working_mode);
}

// The data in g_recv_buf is given to the SPI master: It is read after the interrupt pin, then seg_e2u_consumed() is called
static void seg_spi_stage(uint16_t len) {
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);
    uint32_t period_ms;
    uint8_t header[4];

    if ((len == 0) || (len > DATA_BUF_SIZE)) {
        return;
    }
    if ((serial_common->serial_debug_en == SEG_DEBUG_E2S) || (serial_common->serial_debug_en == SEG_DEBUG_ALL)) {
        debugSerial_dataTransfer(g_recv_buf, len, SEG_DEBUG_E2S);
    }
    period_ms = 5 + (len * 5) / 1024;
    if (period_ms > 10) {
        period_ms = 10;
    }

    header[0] = SPI_SLAVE_WRITE_LEN_CMD;
    header[1] = (uint8_t)(len & 0xFF);
    header[2] = (uint8_t)(len >> 8);
    header[3] = SPI_DUMMY;
    memcpy(get_data_buffer_ptr(), header, 4);
    memcpy(get_data_buffer_ptr() + 4, g_recv_buf, len);
    taskENTER_CRITICAL();   // With the drop and the read of spi_data_transfer_task: INT is low only with the staged data
    spi_stage_tick = xTaskGetTickCount();
    spi_stage_ms = period_ms;
    e2u_size = len;     // After the copy and the time: The master may read it from now
    GPIO_Output_Reset(DATA0_SPI_INT_PIN);
    taskEXIT_CRITICAL();
    xTimerChangePeriod(spi_reset_timer, pdMS_TO_TICKS(period_ms), 0);
    xTimerStart(spi_reset_timer, 0);
}

/**
    @brief Ethernet -> serial (SPI slave). One chunk is given to the master at a time, the next one after its read.
    A TLS record larger than the buffer is given in several parts.
*/
void ether_to_spi(uint8_t sock) {
    uint32_t session = seg_session_cnt;
    uint8_t working_mode = get_session_mode();
    int len;

    if (flag_mode_change == SEG_ENABLE) {   // The session is closed by seg_task
        return;
    }
    if (e2u_size != 0) {
        return;     // The data waits for the master, seg_e2u_consumed() calls again
    }
    // A transfer of the tasks (e.g. a write waits for its answer), the master can't read: The socket is not read, the end of
    // the transfer requests the read (spi_rx_resume() -> seg_spi_e2u_retrigger(), Q1)
    if (spi_xfer_owned()) {
        return;
    }

#ifdef __USE_S2E_OVER_TLS__
    if (working_mode == SSL_TCP_CLIENT_MODE) {
        len = seg_tls_recv(sock, g_recv_buf, DATA_BUF_SIZE);
        if (len > 0) {
            seg_spi_stage(len);
        }
        return;
    }
#endif
    if ((working_mode == MQTT_CLIENT_MODE) || (working_mode == MQTTS_CLIENT_MODE)) {
        return;     // The message is staged by process_mqtt_session()
    }

    len = seg_sock_read(sock, working_mode, session);
    if (len <= 0) {
        return;
    }
    if (working_mode == UDP_MODE) {
        seg_udp_peer_print();
    }
    if (seg_pw_auth_needed(working_mode)) {
        if (process_connect_pw_auth(sock, session, len) == SEG_ENABLE) {
            seg_e2u_next(sock);
        }
        return;
    }
    e2u_progress++;
    seg_spi_stage(len);
}

uint16_t get_tcp_any_port(void) {
    if (client_any_port) {
        if (client_any_port < 0xffff) {
            client_any_port++;
        } else {
            client_any_port = 0;
        }
    }

    if (client_any_port == 0) {
        // todo: gen random seed (srand + random value)
        client_any_port = (rand() % 10000) + 35000; // 35000 ~ 44999
    }

    return client_any_port;
}


uint8_t get_serial_communation_protocol(void) {
    struct __serial_option *serial_option = (struct __serial_option *) & (get_DevConfig_pointer()->serial_option);

    // SEG_SERIAL_PROTOCOL_NONE
    // SEG_SERIAL_MODBUS_RTU
    // SEG_SERIAL_MODBUS_ASCII

    return serial_option->protocol;
}


void send_keepalive_packet_manual(uint8_t sock) {
    setsockopt(sock, SO_KEEPALIVESEND, 0);
}


// Request the socket termination to seg_task: The stack of the timer task is too small to close the TLS session,
// and the callers with the SEGCP lock must not wait for seg_critical_sem.
void request_socket_termination(void) {
    taskENTER_CRITICAL();
    flag_session_terminate = SEG_ENABLE;
    seg_request_cnt++;
    taskEXIT_CRITICAL();
    xSemaphoreGive(seg_sem);
}

// Change the working mode. The session of the previous mode is closed by seg_task, it is not used with the new mode.
void request_working_mode(uint8_t working_mode) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    taskENTER_CRITICAL();
    flag_mode_change = SEG_ENABLE;
    flag_session_terminate = SEG_ENABLE;
    seg_request_cnt++;
    network_connection->working_mode = working_mode;
    taskEXIT_CRITICAL();
    xSemaphoreGive(seg_sem);
}

/**
    @brief Close the TLS / MQTT session and the socket. The peer is never waited for without limit (T-0704):
    DISCON is issued directly (also for the blocking sockets in the reboot path), then the socket is closed within 'timeout'.
    TCP server (seg_task): The socket is closed by the peer, or by seg_close_poll() after SEG_DISCON_TIMEOUT_MS.
    @param mutex FALSE: The caller has seg_critical_sem / TRUE: seg_critical_sem is taken by this function, or the
                 termination is requested to seg_task when it isn't available within SEG_TERM_LOCK_WAIT_MS /
                 SOCK_TERMINATION_REBOOT: seg_critical_sem is not used, the waiting time for the session is limited
*/
uint8_t process_socket_termination(uint8_t sock, uint32_t timeout, uint8_t mutex) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    uint8_t sock_status;
    TickType_t tickStart;

    // The state must not be changed by the other tasks until the end of the termination
    if (mutex == TRUE) {
        if (xSemaphoreTake(seg_critical_sem, pdMS_TO_TICKS(SEG_TERM_LOCK_WAIT_MS)) != pdTRUE) {
            request_socket_termination();   // The caller doesn't wait for the session: closed by seg_task (B-6)
            return sock;
        }
    }
    sock_status = getSn_SR(sock);

    timers_stop();
    taskENTER_CRITICAL();
    seg_session_cnt++;
    if (!(network_connection->working_mode == TCP_MIXED_MODE && mixed_state == MIXED_CLIENT)) {
        reset_SEG_timeflags();
    }
    taskEXIT_CRITICAL();

    if (wiz_session_lock((mutex == SOCK_TERMINATION_REBOOT) ? pdMS_TO_TICKS(SOCK_TERMINATION_REBOOT_WAIT) : portMAX_DELAY)) {
        mqtt_transport_stop(&g_mqtt_config);
        if (sock == SEG_DATA0_SOCK) {
            flag_mqtt_recv = SEG_DISABLE;   // The message held back belongs to the ended session (R5)
            mqtt_spi_len = 0;
        }
#ifdef __USE_S2E_OVER_TLS__
        wiz_tls_session_close(&s2e_tlsContext);
#endif
        wiz_session_unlock();
    }

    if (sock_status == SOCK_CLOSED) {
        if (sock == SEG_DATA0_SOCK) {
            seg_conn_reset();
        }
        if (mutex == TRUE) {
            xSemaphoreGive(seg_critical_sem);
        }
        return sock;
    }
    // TCP only. The working mode may be changed already by the requester of the termination.
    // The reboot in UDP mode doesn't wait for the peer of the blocking sockets.
    if (((sock_status == SOCK_ESTABLISHED) || (sock_status == SOCK_CLOSE_WAIT)) &&
            !((mutex == SOCK_TERMINATION_REBOOT) && (network_connection->working_mode == UDP_MODE))) {
        if ((mutex == FALSE) && seg_graceful_close(sock)) {
            seg_close_begin(sock);
            xSemaphoreGive(seg_sem);
            return sock;
        }
        seg_sock_discon(sock);
        tickStart = xTaskGetTickCount();
        while ((getSn_SR(sock) != SOCK_CLOSED) && ((xTaskGetTickCount() - tickStart) < pdMS_TO_TICKS(timeout))) {
            vTaskDelay(1);
        }
    }

    seg_sock_close(sock);
    if (mutex == TRUE) {
        xSemaphoreGive(seg_critical_sem);
    }
    xSemaphoreGive(seg_sem);
    return sock;
}

uint8_t check_connect_pw_auth(uint8_t * buf, uint16_t len) {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);

    uint8_t ret = SEG_DISABLE;
    uint8_t pwbuf[11] = {0,};

    if (len >= sizeof(pwbuf)) {
        len = sizeof(pwbuf) - 1;
    }

    memcpy(pwbuf, buf, len);
    // The same result as (len == strnlen(pw_connect)) && !memcmp(pw_connect, pwbuf, len), in a constant time
    if (secure_pw_equal(pwbuf, len, tcp_option->pw_connect, sizeof(tcp_option->pw_connect))) {
        ret = SEG_ENABLE; // Connection password auth success
    }
    secure_zero(pwbuf, sizeof(pwbuf));  // The copy of the password must not remain on the stack

#ifdef _SEG_DEBUG_
    PRT_SEG(" >> Auth %s\r\n", ret ? "success" : "failed");
#endif

    return ret;
}


void init_trigger_modeswitch(uint8_t mode) {
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    if (mode == DEVICE_AT_MODE) {
        opmode = DEVICE_AT_MODE;
        set_device_status(ST_ATMODE);

        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:AT Mode\r\n");
            platform_uart_puts((uint8_t *)"SEG:AT Mode\r\n", strlen("SEG:AT Mode\r\n"));
        }
    } else { // DEVICE_GW_MODE
        opmode = DEVICE_GW_MODE;
        set_device_status(ST_OPEN);

        if (network_connection->working_mode == TCP_MIXED_MODE) {
            mixed_state = MIXED_SERVER;
        }
        mixed_retry_wait = SEG_DISABLE;

        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:GW Mode\r\n");
            platform_uart_puts((uint8_t *)"SEG:GW Mode\r\n", strlen("SEG:GW Mode\r\n"));
        }
    }

    // SPI: The write of the master which waits for its answer is answered by seg_u2e_task (ACK / NACK), it is not dropped here
    if (!get_uart_spi_if()) {
        u2e_size = 0;
    }
    data_buffer_flush();
    reset_SEG_timeflags();
    //xTimerReset(seg_inactivity_timer, 0);
}

uint8_t check_modeswitch_trigger(uint8_t ch) {
    struct __serial_command *serial_command = (struct __serial_command *) & (get_DevConfig_pointer()->serial_command);

    uint8_t modeswitch_failed = SEG_DISABLE;
    uint8_t ret = 0;

    if (opmode != DEVICE_GW_MODE) {
        return 0;
    }
    if (serial_command->serial_command == SEG_DISABLE) {
        return 0;
    }

    switch (triggercode_idx) {
    case 0:
        if ((ch == serial_command->serial_trigger[triggercode_idx]) && (modeswitch_time >= modeswitch_gap_time)) { // comparison succeed
            ch_tmp[triggercode_idx] = ch;
            triggercode_idx++;
            enable_modeswitch_timer = SEG_ENABLE;
        }
        break;

    case 1:
    case 2:
        if ((ch == serial_command->serial_trigger[triggercode_idx]) && (modeswitch_time <= modeswitch_gap_time)) { // comparison succeed
            ch_tmp[triggercode_idx] = ch;
            triggercode_idx++;
        } else { // comparison failed: invalid trigger code
            modeswitch_failed = SEG_ENABLE;
        }
        break;
    case 3:
        if (modeswitch_time < modeswitch_gap_time) { // comparison failed: end gap
            modeswitch_failed = SEG_ENABLE;
        }
        break;
    }

    if (modeswitch_failed == SEG_ENABLE) {
        restore_serial_data(triggercode_idx);
    }

    modeswitch_time = 0; // reset the inter-gap time count for each trigger code recognition (Allowable interval)
    ret = triggercode_idx;

    return ret;
}

// when serial command mode trigger code comparison failed
void restore_serial_data(uint8_t idx) {
    uint8_t i;

    for (i = 0; i < idx; i++) {
        put_byte_to_data_buffer(ch_tmp[i]);
        ch_tmp[i] = 0x00;
    }

    enable_modeswitch_timer = SEG_DISABLE;
    triggercode_idx = 0;
}

uint8_t check_serial_store_permitted(uint8_t ch) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    struct __serial_option *serial_option = (struct __serial_option *) & (get_DevConfig_pointer()->serial_option);

    uint8_t ret = SEG_DISABLE; // SEG_DISABLE: Doesn't put the serial data in a ring buffer

    switch (network_connection->working_state) {
    case ST_OPEN:
        if (network_connection->working_mode != TCP_MIXED_MODE) {
            return ret;
        }
    case ST_CONNECT:
    case ST_UDP:
    case ST_ATMODE:
        ret = SEG_ENABLE;
        break;
    default:
        break;
    }

    // Software flow control: Check the XON/XOFF start/stop commands
    // [Peer] -> [WIZnet Device]
    if ((ret == SEG_ENABLE) && (serial_option->flow_control == flow_xon_xoff)) {
        if (ch == UART_XON) {
            isXON = SEG_ENABLE;
            ret = SEG_DISABLE;
        } else if (ch == UART_XOFF) {
            isXON = SEG_DISABLE;
            ret = SEG_DISABLE;
        }
    }
    return ret;
}

void reset_SEG_timeflags(void) {
    // Timer disable
    enable_serial_input_timer = SEG_DISABLE;

    // Flag clear
    flag_serial_input_time_elapse = SEG_DISABLE;
    flag_send_keepalive = SEG_DISABLE;
    flag_first_keepalive = SEG_DISABLE;
    flag_auth_time = SEG_DISABLE;
    flag_connect_pw_auth = SEG_DISABLE; // TCP_SERVER_MODE only (+ MIXED_SERVER)
    flag_connect_msg = SEG_DISABLE;
    flag_auth_notify = SEG_DISABLE;
    flag_inactivity = SEG_DISABLE;

    // Timer value clea
    serial_input_time = 0;
}

void init_time_delimiter_timer(void) {
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);

    if (opmode == DEVICE_GW_MODE) {
        if (serial_data_packing->packing_time != 0) {
            if (enable_serial_input_timer == SEG_DISABLE) {
                enable_serial_input_timer = SEG_ENABLE;
            }
            serial_input_time = 0;
        }
    }
}

/*  The destination of the client modes and of the UDP 1:1 mode (T-0608): DNS: the address resolved for the current domain
    name and DNS server, else remote_ip. A copy: The setting may be changed meanwhile.
    return 0: The name is not resolved (yet), no address must be used */
static uint8_t seg_remote_ip(uint8_t * ip) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    if (network_connection->dns_use == SEG_ENABLE) {
        return dns_resolver_get(ip);
    }
    memcpy(ip, network_connection->remote_ip, 4);
    return 1;
}

uint8_t check_tcp_connect_exception(uint8_t * target_ip) {
    struct __network_option *network_option = (struct __network_option *)&get_DevConfig_pointer()->network_option;
    struct __serial_common *serial_common = (struct __serial_common *)&get_DevConfig_pointer()->serial_common;

    uint8_t srcip[4] = {0, };
    uint8_t ret = OFF;

    getSIPR(srcip);

    // DNS: not resolved (yet) for the current name and DNS server
    if (!seg_remote_ip(target_ip)) {
        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:CONNECTION FAILED - Remote host name not resolved\r\n");
        }
        ret = ON;
    }
    // if dhcp failed (0.0.0.0), this case do not connect to peer
    else if ((srcip[0] == 0x00) && (srcip[1] == 0x00) && (srcip[2] == 0x00) && (srcip[3] == 0x00)) {
        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:CONNECTION FAILED - Invalid IP address: Zero IP\r\n");
        }
        ret = ON;
    }
    // Destination zero IP
    else if ((target_ip[0] == 0x00) &&
             (target_ip[1] == 0x00) &&
             (target_ip[2] == 0x00) &&
             (target_ip[3] == 0x00)) {
        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:CONNECTION FAILED - Invalid Destination IP address: Zero IP\r\n");
        }
        ret = ON;
    }
    // Duplicate IP address
    else if ((srcip[0] == target_ip[0]) &&
             (srcip[1] == target_ip[1]) &&
             (srcip[2] == target_ip[2]) &&
             (srcip[3] == target_ip[3])) {
        if (serial_common->serial_debug_en) {
            PRT_SEG(" > SEG:CONNECTION FAILED - Duplicate IP address\r\n");
        }
        ret = ON;
    } else if ((srcip[0] == 192) && (srcip[1] == 168)) { // local IP address == Class C private IP
        // Static IP address obtained
        if ((network_option->dhcp_use == SEG_DISABLE) && ((target_ip[0] == 192) &&
                (target_ip[1] == 168))) {
            if (srcip[2] != target_ip[2]) { // Class C Private IP network mismatch
                if (serial_common->serial_debug_en)
                    PRT_SEG(" > SEG:CONNECTION FAILED - Invalid IP address range (%d.%d.[%d].%d)\r\n",
                            target_ip[0],
                            target_ip[1],
                            target_ip[2],
                            target_ip[3]);
                ret = ON;
            }
        }
    }

    return ret;
}

int wizchip_mqtt_publish(mqtt_config_t *mqtt_config, uint8_t *pub_topic, uint8_t qos, uint8_t *pub_data, uint32_t pub_data_len) {
    //    PRT_SEG("MQTT PUB Len = %d\r\n", pub_data_len);
    //    PRT_SEG("MQTT PUB Data = %.*s\r\n", pub_data_len, pub_data);

    if (mqtt_transport_publish(mqtt_config, pub_topic, pub_data, pub_data_len, qos)) {
        return -1;
    }
    return pub_data_len;
}

// Called in MQTT_ProcessLoop() with the session lock: The data is transferred to the serial after the lock was released.
// MQTT_ProcessLoop() is called only when the previous message was transferred (process_mqtt_session()).
void mqtt_subscribeMessageHandler(uint8_t *data, uint32_t data_len) {
    if (data_len > DATA_BUF_SIZE) {
        data_len = DATA_BUF_SIZE;
    }
    memcpy(g_recv_buf, data, data_len);
    if (get_uart_spi_if()) {
        mqtt_spi_len = (uint16_t)data_len;  // SPI: e2u_size is set when the data is staged for the master
    } else {
        e2u_size = data_len;
    }
    flag_mqtt_recv = SEG_ENABLE;
}

uint16_t debugSerial_dataTransfer(uint8_t * buf, uint16_t size, teDEBUGTYPE type) {
    uint16_t bytecnt = 0;

    if (getDeviceUptime_day() > 0) {
        printf(" [%ldd/%02d:%02d:%02d]", getDeviceUptime_day(), getDeviceUptime_hour(), getDeviceUptime_min(), getDeviceUptime_sec());
    } else {
        printf(" [%02d:%02d:%02d]", getDeviceUptime_hour(), getDeviceUptime_min(), getDeviceUptime_sec());
    }

    if ((type == SEG_DEBUG_S2E) || (type == SEG_DEBUG_E2S)) {
        printf("[%s][%04d] ", (type == SEG_DEBUG_S2E) ? "S2E" : "E2S", size);
        for (bytecnt = 0; bytecnt < size; bytecnt++) {
            printf("%02X ", buf[bytecnt]);
        }
        printf("\r\n");
    }

    return bytecnt;
}


void send_sid(uint8_t sock, uint8_t link_message) {
    DevConfig *dev_config = get_DevConfig_pointer();

    uint8_t buf[45] = {0, };
    uint8_t len = 0;

    switch (link_message) {
    case SEG_LINK_MSG_NONE:
        break;

    case SEG_LINK_MSG_DEVNAME:
        len = snprintf((char *)buf, sizeof(buf), "%s", dev_config->device_common.device_name);
        break;

    case SEG_LINK_MSG_MAC:
        len = snprintf((char *)buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
                       dev_config->network_common.mac[0],
                       dev_config->network_common.mac[1],
                       dev_config->network_common.mac[2],
                       dev_config->network_common.mac[3],
                       dev_config->network_common.mac[4],
                       dev_config->network_common.mac[5]);
        break;

    case SEG_LINK_MSG_IP:
        len = snprintf((char *)buf, sizeof(buf), "%d.%d.%d.%d",
                       dev_config->network_common.local_ip[0],
                       dev_config->network_common.local_ip[1],
                       dev_config->network_common.local_ip[2],
                       dev_config->network_common.local_ip[3]);
        break;

    case SEG_LINK_MSG_DEVID:
        len = snprintf((char *)buf, sizeof(buf), "%s-%02X%02X%02X%02X%02X%02X",
                       dev_config->device_common.device_name,
                       dev_config->network_common.mac[0],
                       dev_config->network_common.mac[1],
                       dev_config->network_common.mac[2],
                       dev_config->network_common.mac[3],
                       dev_config->network_common.mac[4],
                       dev_config->network_common.mac[5]);
        break;


    case SEG_LINK_MSG_DEVALIAS:
        len = snprintf((char *)buf, sizeof(buf), "%s", dev_config->device_option.device_alias);
        break;

    case SEG_LINK_MSG_DEVGROUP:
        len = snprintf((char *)buf, sizeof(buf), "%s", dev_config->device_option.device_group);
        break;

    default:
        break;
    }

    if (len > 0) {
        send(sock, buf, len);
    }
}

// This function have to call every 1 millisecond by Timer IRQ handler routine.
void seg_timer_msec(void) {
    struct __serial_data_packing *serial_data_packing = (struct __serial_data_packing *) & (get_DevConfig_pointer()->serial_data_packing);
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    signed portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;

    // Serial data packing time delimiter timer
    if (enable_serial_input_timer) {
        if (serial_input_time < serial_data_packing->packing_time) {
            serial_input_time++;
        } else {
            serial_input_time = 0;
            enable_serial_input_timer = 0;
            flag_serial_input_time_elapse = SEG_ENABLE;

            switch (network_connection->working_mode) {
            case TCP_CLIENT_MODE:
            case TCP_SERVER_MODE:
            case TCP_MIXED_MODE:
            case SSL_TCP_CLIENT_MODE:
            case UDP_MODE:
            case MQTT_CLIENT_MODE:
            case MQTTS_CLIENT_MODE:
                xSemaphoreGiveFromISR(seg_u2e_sem, &xHigherPriorityTaskWoken);
                portEND_SWITCHING_ISR(xHigherPriorityTaskWoken);
                break;
            }

        }
    }

    // Mode switch timer: Time count routine (msec) (GW mode <-> Serial command mode, for s/w mode switch trigger code)
    if (modeswitch_time < modeswitch_gap_time) {
        modeswitch_time++;
    }

    if ((enable_modeswitch_timer) && (modeswitch_time >= modeswitch_gap_time)) {
        // result of command mode trigger code comparison
        if (triggercode_idx == 3) {
            sw_modeswitch_at_mode_on = SEG_ENABLE;  // success}
            xSemaphoreGiveFromISR(segcp_uart_sem, &xHigherPriorityTaskWoken);
            portEND_SWITCHING_ISR(xHigherPriorityTaskWoken);
        } else {
            restore_serial_data(triggercode_idx);    // failed
        }

        triggercode_idx = 0;
        enable_modeswitch_timer = SEG_DISABLE;
    }
}

void seg_task(void *argument)  {
    uint32_t requests;

    while (1) {
        if (get_net_status() == NET_LINK_DISCONNECTED) {
            PRT_SEGCP("get_net_status() != NET_LINK_DISCONNECTED\r\n");
            xSemaphoreTake(net_seg_sem, portMAX_DELAY);
        }
        xSemaphoreTake(seg_critical_sem, portMAX_DELAY);
        if (flag_session_terminate == SEG_ENABLE) {
            // The flags stay set during the termination (the readers stop, the mode change closes at once).
            // They are cleared only for the requests made before it: A request during the termination is processed next.
            taskENTER_CRITICAL();
            requests = seg_request_cnt;
            taskEXIT_CRITICAL();
#ifdef __USE_S2E_OVER_TLS__
            if (flag_mode_change == SEG_ENABLE) {
                tls_init_retry_wait = SEG_DISABLE;  // The new working mode doesn't wait for the TLS retry of the previous one
            }
#endif
            if (flag_mode_change == SEG_ENABLE) {
                mixed_retry_wait = SEG_DISABLE;
            }
            process_socket_termination(SEG_DATA0_SOCK, SOCK_TERMINATION_DELAY, FALSE);
            // The next socket is opened with the working mode changed before
            taskENTER_CRITICAL();
            if (requests == seg_request_cnt) {
                flag_session_terminate = SEG_DISABLE;
                flag_mode_change = SEG_DISABLE;
            }
            taskEXIT_CRITICAL();
        }
        do_seg(SEG_DATA0_SOCK);
        xSemaphoreGive(seg_critical_sem);
        xSemaphoreTake(seg_sem, pdMS_TO_TICKS(10));
        //vTaskDelay(pdMS_TO_TICKS(10)); // wait for 10ms
    }
}

// SPI: The data of the master which can't be sent now is answered with NACK (F-01), called with seg_critical_sem
static void seg_spi_u2e_drop(void) {
    if (get_uart_spi_if() && (u2e_size > 0)) {
        seg_spi_u2e_finish(SEG_DISABLE);
    }
}

// SPI: The data of the master waits for the answer at most SEG_SPI_SEND_WAIT_MS, then it gets NACK. Returns the result for the retry.
static int seg_u2e_spi_wait(int result) {
    TickType_t now = xTaskGetTickCount();

    if (!get_uart_spi_if()) {
        return result;
    }
    if (u2e_size <= 0) {
        spi_u2e_wait = SEG_DISABLE;     // Answered already
        return result;
    }
    if (!spi_u2e_wait) {
        spi_u2e_wait = SEG_ENABLE;
        spi_u2e_tick = now;
    }
    if ((now - spi_u2e_tick) >= pdMS_TO_TICKS(SEG_SPI_SEND_WAIT_MS)) {
        PRT_SEG(" > SEG:SPI DATA NOT SENT, NACK\r\n");
        seg_spi_u2e_finish(SEG_DISABLE);
        return SEG_U2E_FAILED;
    }
    return SEG_U2E_BUSY;
}

void seg_u2e_task(void *argument)  {
    uint8_t serial_mode = get_serial_communation_protocol();
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    int result;

    PRT_SEG("Running Task\r\n");
    while (1) {
        if (get_net_status() == NET_LINK_DISCONNECTED) {
            PRT_SEGCP("get_net_status() != NET_LINK_DISCONNECTED\r\n");
            /*  The master doesn't wait until the link is up (F-01). SPI: a write accepted while the link is down is
                answered (NACK, the interrupt resumed) within SEG_SPI_SEND_WAIT_MS as well, not only the one before
                the wait (final review c4). UART waits as before. */
            do {
                xSemaphoreTake(seg_critical_sem, portMAX_DELAY);
                seg_spi_u2e_drop();
                xSemaphoreGive(seg_critical_sem);
            } while (xSemaphoreTake(net_seg_u2e_sem, get_uart_spi_if() ? pdMS_TO_TICKS(SEG_SPI_SEND_WAIT_MS / 2) : portMAX_DELAY) != pdTRUE);
        }

        xSemaphoreTake(seg_u2e_sem, portMAX_DELAY);
        //PRT_SEG("xSemaphoreTake(seg_u2e_sem, portMAX_DELAY)\r\n");

        // Modbus has no SPI path: The data of the master is answered with NACK
        if ((serial_mode != SEG_SERIAL_PROTOCOL_NONE) && get_uart_spi_if()) {
            xSemaphoreTake(seg_critical_sem, portMAX_DELAY);
            seg_spi_u2e_drop();
            xSemaphoreGive(seg_critical_sem);
        }

        switch (serial_mode) {
        case SEG_SERIAL_PROTOCOL_NONE :
            result = SEG_U2E_IDLE;
            xSemaphoreTake(seg_critical_sem, portMAX_DELAY);
            if (get_data_buffer_usedsize() || u2e_size) {
                /*  Not while a connected server session is still closing (seg_close_begin() reports ST_OPEN at the FIN
                    already): seg_task finishes the close as MIXED_SERVER and drops the serial data of that session, it
                    must not reach the remote host of the next client session (final review c2). The close of a session
                    that never was connected (a peer closing before the next pass) doesn't hold the data back. */
                if ((network_connection->working_mode == TCP_MIXED_MODE) && (mixed_state == MIXED_SERVER) && (ST_OPEN == get_device_status()) &&
                        !seg_conn.closing_connected) {
                    // The client connection is opened by seg_task. UART: The data is sent after the connection (the mixed mode gives seg_u2e_sem).
                    mixed_state = MIXED_CLIENT;
                    process_socket_termination(SEG_DATA0_SOCK, SOCK_TERMINATION_DELAY, FALSE);
                    xSemaphoreGive(seg_sem);
                } else if ((ST_CONNECT == get_device_status()) || network_connection->working_mode == UDP_MODE) {
                    result = uart_to_ether(SEG_DATA0_SOCK);
                }
                result = seg_u2e_spi_wait(result);
            }
            xSemaphoreGive(seg_critical_sem);
            // The busy sending is retried without the lock, the new serial data is not needed for it
            if (result == SEG_U2E_BUSY) {
                vTaskDelay(pdMS_TO_TICKS(SEG_U2E_RETRY_MS));
                xSemaphoreGive(seg_u2e_sem);
            }
            break;

        case SEG_SERIAL_MODBUS_RTU :
            RTU_Uart_RX();
            if (mb_state_rtu_finish == TRUE) {
                mb_state_rtu_finish = FALSE;
                // Not a valid response: mbRTURetransmit() sends the last request again, at most MB_RETRY_MAX times
                if (mbRTUtoTCP(SEG_DATA0_SOCK) == FALSE) {
                    PRT_INFO("RTU invalid frame\r\n");
                    mbRTURetransmit();
                }
            }
            break;

        case SEG_SERIAL_MODBUS_ASCII :
            ASCII_Uart_RX();
            if (mb_state_ascii_finish == TRUE) {
                mb_state_ascii_finish = FALSE;
                mbASCIItoTCP(SEG_DATA0_SOCK);
            }
            break;
        }
#ifdef __USE_WATCHDOG__
        device_wdt_reset();
#endif
    }
}

void seg_recv_task(void *argument)  {
    uint8_t serial_mode = get_serial_communation_protocol();
    uint8_t working_mode;

    while (1) {
        xSemaphoreTake(seg_e2u_sem, portMAX_DELAY);
        switch (serial_mode) {
        case SEG_SERIAL_PROTOCOL_NONE :
            working_mode = get_session_mode();
            if ((working_mode == MQTT_CLIENT_MODE) || (working_mode == MQTTS_CLIENT_MODE)) {
                break;  // The messages are transferred by process_mqtt_session(), one task uses the data
            }
            if (get_uart_spi_if()) {
                ether_to_spi(SEG_DATA0_SOCK);
            } else {
                ether_to_uart(SEG_DATA0_SOCK);
            }
            break;

        case SEG_SERIAL_MODBUS_RTU :
            mbTCPtoRTU(SEG_DATA0_SOCK);
            break;

        case SEG_SERIAL_MODBUS_ASCII :
            mbTCPtoASCII(SEG_DATA0_SOCK);
            break;
        }
#ifdef __USE_WATCHDOG__
        device_wdt_reset();
#endif
    }
}

// The timers are created before the tasks, they can be used by any task without the order of the creation
void seg_timers_init(void) {
    seg_inactivity_timer = xTimerCreate("seg_inactivity_timer", pdMS_TO_TICKS(1000), pdFALSE, 0, inactivity_timer_callback);
    seg_keepalive_timer = xTimerCreate("seg_keepalive_timer", pdMS_TO_TICKS(1000), pdFALSE, 0, keepalive_timer_callback);
    seg_auth_timer = xTimerCreate("seg_auth_timer", pdMS_TO_TICKS(MAX_CONNECTION_AUTH_TIME), pdFALSE, 0, auth_timer_callback);
}

static void seg_inactivity_timer_start(uint16_t inactivity) {
    if (seg_inactivity_timer != NULL) {
        xTimerChangePeriod(seg_inactivity_timer, pdMS_TO_TICKS(inactivity * 1000), 0);  // The timer is started too
    }
}

// The timer is restarted only when it was started by the connection
static void seg_inactivity_timer_reset(void) {
    if ((seg_inactivity_timer != NULL) && (xTimerIsTimerActive(seg_inactivity_timer) == pdTRUE)) {
        xTimerReset(seg_inactivity_timer, 0);
    }
}

static void seg_keepalive_timer_start(uint16_t keepalive_wait_time) {
    static uint8_t first_connection = SEG_ENABLE;

    // The period 0 is not allowed
    if ((seg_keepalive_timer == NULL) || (keepalive_wait_time == 0)) {
        return;
    }
    if (xTimerIsTimerActive(seg_keepalive_timer) == pdTRUE) {
        xTimerStop(seg_keepalive_timer, 0);
    }
    xTimerChangePeriod(seg_keepalive_timer, pdMS_TO_TICKS(keepalive_wait_time), 0);

    // The timer of the first connection is started by the first data
    if (first_connection == SEG_ENABLE) {
        first_connection = SEG_DISABLE;
        xTimerStop(seg_keepalive_timer, 0);
    }
}

static void seg_auth_timer_start(void) {
    if (seg_auth_timer != NULL) {
        xTimerStart(seg_auth_timer, 0);
    }
}

void timers_stop(void) {
    if (seg_inactivity_timer != NULL) {
        xTimerStop(seg_inactivity_timer, 0);
    }

    if (seg_keepalive_timer != NULL) {
        xTimerStop(seg_keepalive_timer, 0);
    }

    if (seg_auth_timer != NULL) {
        xTimerStop(seg_auth_timer, 0);
    }
}

void keepalive_timer_callback(TimerHandle_t xTimer) {
    flag_send_keepalive = SEG_ENABLE;
    xSemaphoreGive(seg_timer_sem);
}

void inactivity_timer_callback(TimerHandle_t xTimer) {
    flag_inactivity = SEG_ENABLE;
    xSemaphoreGive(seg_timer_sem);
}

void auth_timer_callback(TimerHandle_t xTimer) {
    flag_auth_time = SEG_ENABLE;
    xSemaphoreGive(seg_timer_sem);
}

void seg_timer_task(void *argument)  {
    struct __tcp_option *tcp_option = (struct __tcp_option *) & (get_DevConfig_pointer()->tcp_option);

    while (1) {
        xSemaphoreTake(seg_timer_sem, portMAX_DELAY);
        if ((flag_inactivity == SEG_ENABLE)) {
#ifdef _SEG_DEBUG_
            PRT_SEG(" > INACTIVITY TIMER: TIMEOUT\r\n");
#endif
            flag_inactivity = SEG_DISABLE;
            request_socket_termination();
        }

        if (flag_send_keepalive == SEG_ENABLE) {
            //#ifdef _SEG_DEBUG_
            //            PRT_SEG(" >> send_keepalive_packet\r\n");
            //#endif
            flag_send_keepalive = SEG_DISABLE;
            send_keepalive_packet_manual(SEG_DATA0_SOCK); // <-> send_keepalive_packet_auto()
            if (seg_keepalive_timer != NULL) {
                if ((tcp_option->keepalive_retry_time != 0) && (xTimerGetPeriod(seg_keepalive_timer) != pdMS_TO_TICKS(tcp_option->keepalive_retry_time))) {
                    xTimerChangePeriod(seg_keepalive_timer, pdMS_TO_TICKS(tcp_option->keepalive_retry_time), 0);
                }
                xTimerStart(seg_keepalive_timer, 0);
            }
        }

        // Check the connection password auth timer
        if (tcp_option->pw_connect_en == SEG_ENABLE) {
            if ((flag_auth_time == SEG_ENABLE) && (flag_connect_pw_auth == SEG_DISABLE)) {
                flag_auth_time = SEG_DISABLE;

#ifdef _SEG_DEBUG_
                PRT_SEG(" > CONNECTION PW: AUTH TIMEOUT\r\n");
#endif
                request_socket_termination();
            }
        }
    }
}

/*  Process the MQTT session, the received message is transferred without the session lock.
    The next message is received only when the previous one was transferred: The callback writes g_recv_buf.
    seg_mqtt_yield_task remains after the working mode was changed at runtime: Nothing is done in the other modes,
    their data belongs to seg_recv_task. */
static void process_mqtt_session(void) {
    // The session, then the mode, then the flag (as ether_to_uart())
    uint32_t session = seg_session_cnt;
    uint8_t working_mode = get_session_mode();

    if (((working_mode != MQTT_CLIENT_MODE) && (working_mode != MQTTS_CLIENT_MODE)) || (flag_mode_change == SEG_ENABLE)) {
        return;
    }
    if ((e2u_size == 0) && (flag_mqtt_recv == SEG_DISABLE)) {  // SPI: The message waits to be staged
        mqtt_transport_yield(&g_mqtt_config);   // At most one message is received by one call
    }
    // The session may end or the mode may change during the yield: The message is not given to another session
    if ((session != seg_session_cnt) || (get_session_mode() != working_mode) || (flag_mode_change == SEG_ENABLE)) {
        return;
    }
    if (get_uart_spi_if()) {
        // SPI: Not during a transfer of the tasks (e.g. a write waits for its answer, the master can't read meanwhile)
        if ((flag_mqtt_recv == SEG_ENABLE) && (e2u_size == 0) && !spi_xfer_owned()) {
            flag_mqtt_recv = SEG_DISABLE;
            seg_spi_stage(mqtt_spi_len);
        }
    } else if ((flag_mqtt_recv == SEG_ENABLE) || (e2u_size != 0)) {
        flag_mqtt_recv = SEG_DISABLE;
        seg_ether_to_uart(SEG_DATA0_SOCK, session, working_mode);  // Held back by the flow control: Transferred by the next call
    }
}

void seg_mqtt_yield_task(void *argument)  {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    while (1) {
        if (network_connection->working_state == ST_CONNECT) {
            process_mqtt_session();
        }
        vTaskDelay(1);
    }
}