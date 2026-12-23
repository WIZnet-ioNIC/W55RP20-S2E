#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>

#include "port_common.h"
#include "common.h"
#include "WIZnet_board.h"

#include "wizchip_conf.h"
#include "w5x00_spi.h"
#include "socket.h"
#include "ConfigData.h"
#include "storageHandler.h"
#include "deviceHandler.h"
#include "SSLInterface.h"

#include "seg.h"
#include "segcp.h"
#include "util.h"
#include "bufferHandler.h"
#include "uartHandler.h"
#include "spiHandler.h"
#include "gpioHandler.h"
#include "timerHandler.h"
#include "netHandler.h"


/* Private define ------------------------------------------------------------*/

#define BEGIN_CERT "-----BEGIN CERTIFICATE-----"
#define END_CERT "-----END CERTIFICATE-----"

// The private key (PK) is a PEM key with one of these labels: PKCS#1 RSA, SEC1 EC, PKCS#8 (not encrypted), tbPKEYLABEL.
// check_pkey() parses and checks the key, the labels only find where the key ends.
#define PEM_BEGIN       "-----BEGIN "
#define PEM_END         "-----END "
#define PEM_DASHES      "-----"
#define PEM_PKEY_TAIL   "PRIVATE KEY"   // The end of every private key label, also of the labels which are not accepted (ENCRYPTED, ...)
// The END lines of the accepted labels, in the order of tbPKEYLABEL: the end of the PK command line (serial). The Boot has the same table.
static const char * const tbPKEYEND[] = {"-----END RSA PRIVATE KEY-----", "-----END EC PRIVATE KEY-----", "-----END PRIVATE KEY-----"};
static const char * const tbCERTEND[] = {END_CERT};

/* Private functions ---------------------------------------------------------*/
uint16_t uart_get_commandline(uint8_t* buf, uint16_t maxSize);
static uint16_t proc_SEGCP_tcp_request(uint8_t* segcp_req, uint8_t* segcp_rep, uint16_t len);
static void send_SEGCP_tcp(uint8_t * buf, uint16_t len);

/* Private variables ---------------------------------------------------------*/
uint8_t gSEGCPREQ[CONFIG_BUF_SIZE];
uint8_t gSEGCPREP[CONFIG_BUF_SIZE];
uint8_t tpar[SEGCP_PARAM_MAX * 2];  //for parsing config data

// The serial / SPI command is received without the lock, it must not share the buffers with the network
uint8_t gSEGCPSERIALREQ[CONFIG_BUF_SIZE];
static uint8_t gSEGCPSERIALREP[CONFIG_BUF_SIZE];

// Only one SEGCP request is processed at a time (gSEGCPREQ, gSEGCPREP, tpar and DevConfig)
static SemaphoreHandle_t segcp_mutex = NULL;

static uint8_t SEGCP_UART = SEG_DATA0_UART; // default: SEG_DATA0_UART

uint8_t * strDEVSTATUS[]  = {"BOOT", "OPEN", "CONNECT", "UPGRADE", "ATMODE", "UDP", 0};

// [K!]: Hidden command, Erase the MAC address and configuration data
#if (DEVICE_UART_CNT > 1)
uint8_t * tbSEGCPCMD[] = {"MC", "VR", "MN", "IM", "OP", "DD", "CP", "PO", "DG", "KA",
                          "KI", "KE", "RI", "LI", "SM", "GW", "DS", "PI", "PP", "DX",
                          "DP", "DI", "DW", "DH", "LP", "RP", "RH", "BR", "DB", "PR",
                          "SB", "FL", "IT", "PT", "PS", "PD", "TE", "SS", "NP", "SP",
                          "LG", "ER", "FW", "MA", "PW", "SV", "EX", "RT", "UN", "ST",
                          "FR", "EC", "K!", "UE", "GA", "GB", "GC", "GD", "CA", "CB",
                          "CC", "CD", "SC", "S0", "S1", "RX", "FS", "FC", "FP", "FD",
                          "FH", "UI", "QS", "QO", "QH", "QP", "QL", "RV", "RA", "RS",
                          "RE", "RR", "EN", "EI", "EB", "ED", "EP", "ES", "EF", "E0",
                          "E1", "NT", "NS", "ND", "CR", "NR", "AB", "TR", "BU", "LF",
                          "AE", "AP", "MB", "SE", "CE", "CT", "N0", "N1", "N2", "AL",
                          "GR", "AM", "QF", "MM", "CS", "CM", "C0", "C1", "C2", "C3",
                          0
                         };
#else

uint8_t * tbSEGCPCMD[] = {"MC", "VR", "MN", "IM", "OP", "CP", "DG", "KA", "KI", "KE",
                          "RI", "LI", "SM", "GW", "DS", "DH", "LP", "RP", "RH", "BR",
                          "DB", "PR", "SB", "FL", "PO", "IT", "PT", "PS", "PD", "TE",
                          "SS", "NP", "SP", "MA", "PW", "SV", "EX", "RT", "UN", "ST",
                          "FR", "EC", "GA", "GB", "GC", "GD", "CA", "CB", "CC", "CD",
                          "SC", "S0", "S1", "RX", "UI", "TR", "QU", "QP", "QC", "QK",
                          "PU", "U0", "U1", "U2", "QO", "RC", "CE", "OC", "LC", "PK",
                          "UF", "FW", "SO", "SD", "DD", "SE", 0
                         };

#endif
uint8_t * tbSEGCPERR[] = {"ERNULL", "ERNOTAVAIL", "ERNOPARAM", "ERIGNORED", "ERNOCOMMAND", "ERINVALIDPARAM", "ERNOPRIVILEGE"};

// Keep-alive timer values for TCP unicast search function
uint8_t enable_configtool_keepalive_timer = SEGCP_DISABLE;
volatile uint16_t configtool_keepalive_time = 0;
uint8_t flag_send_configtool_keepalive = SEGCP_DISABLE;

extern uint8_t sw_modeswitch_at_mode_on;
extern uint8_t flag_process_dhcp_success;

extern xSemaphoreHandle net_segcp_udp_sem;
extern xSemaphoreHandle net_segcp_tcp_sem;
extern xSemaphoreHandle segcp_udp_sem;
extern xSemaphoreHandle segcp_tcp_sem;
extern xSemaphoreHandle segcp_uart_sem;

#define SEGCP_CERT_RECV_TIMEOUT_MS      2000
#define SEGCP_CERT_MARGIN               3       // CR LF + null terminator
#define SEGCP_ROOTCA_CNT_MAX            4       // OC: The certificates of the Root CA data at most (ROOTCA_BUF_SIZE limits the size)
#define SEGCP_CERT_IDLE_MS              500     // Serial OC: The data ends when no byte follows an END CERTIFICATE line for this time
#define SEGCP_SPI_HDR_LEN               4       // SPI slave: the header of the AT response (B1 length length FF)
#define SEGCP_TCP_SEND_TIMEOUT_MS       3000

void segcp_lock_init(void) {
    if (segcp_mutex == NULL) {
        segcp_mutex = xSemaphoreCreateRecursiveMutex();
    }
}

/**
    @brief Lock the SEGCP buffers and the configuration data. Lock order: SEGCP lock -> seg_critical_sem -> session lock
    @return 1: Locked / 0: Failed
*/
int segcp_lock(uint32_t wait_ticks) {
    if (segcp_mutex == NULL) {
        return 0;
    }
    return (xSemaphoreTakeRecursive(segcp_mutex, wait_ticks) == pdTRUE) ? 1 : 0;
}

void segcp_unlock(void) {
    xSemaphoreGiveRecursive(segcp_mutex);
}

void do_segcp_udp(void) {
    uint16_t segcp_ret = 0;

    if (!segcp_lock(portMAX_DELAY)) {
        return;
    }
    segcp_ret = proc_SEGCP_udp(gSEGCPREQ, gSEGCPREP);
    segcp_unlock();
    segcp_ret_handler(segcp_ret);
}

void do_segcp_tcp(void) {
    uint16_t segcp_ret = 0;

    segcp_ret |= proc_SEGCP_tcp(gSEGCPREQ, gSEGCPREP);
    segcp_ret_handler(segcp_ret);
}

void do_segcp_serial(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint16_t segcp_ret = 0;

    // Process the serial AT command mode

    segcp_ret = proc_SEGCP_serial(gSEGCPSERIALREQ, gSEGCPSERIALREP);
    if (segcp_ret & SEGCP_RET_ERR)
        if (dev_config->serial_common.serial_debug_en) {
            PRT_ERR(" > SEGCP:ERROR:%04X\r\n", segcp_ret);
        }
    segcp_ret_handler(segcp_ret);
}

void segcp_ret_handler(uint16_t segcp_ret) {
    DevConfig *dev_config = get_DevConfig_pointer();

    uint8_t ret = 0;
    teDEVSTATUS status_bak;

    if (segcp_ret && ((segcp_ret & SEGCP_RET_ERR) != SEGCP_RET_ERR)) { // Command parsing success
        if (segcp_ret & SEGCP_RET_SWITCH) {
            if (opmode == DEVICE_GW_MODE) {
                init_trigger_modeswitch(DEVICE_AT_MODE);    // DEVICE_GW_MODE -> DEVICE_AT_MODE
            } else {
                init_trigger_modeswitch(DEVICE_GW_MODE);    // DEVICE_AT_MODE -> DEVICE_GW_MODE
            }
        }

        if (segcp_ret & (SEGCP_RET_FACTORY | SEGCP_RET_SAVE | SEGCP_RET_ERASE_EEPROM)) {
            segcp_lock(portMAX_DELAY);
            if (segcp_ret & SEGCP_RET_FACTORY) {
                if (device_set_factory_default() < 0) {
                    PRT_ERR(" > SEGCP:FACTORY_RESET:FAILED\r\n");
                }
            } else if (segcp_ret & SEGCP_RET_SAVE) {
                PRT_SEGCP("segcp_ret & SEGCP_RET_SAVE\r\n");
                if (save_DevConfig_to_storage() < 0) {
                    PRT_ERR(" > SEGCP:SAVE:FAILED\r\n");
                }
            } else if (segcp_ret & SEGCP_RET_ERASE_EEPROM) {
                PRT_SEGCP("segcp_ret & SEGCP_RET_ERASE_EEPROM\r\n");
                erase_storage(STORAGE_MAC);
                erase_storage(STORAGE_CONFIG);
            }
            segcp_unlock();
        }
        if (segcp_ret & SEGCP_RET_FWUP) {   // The other requests are processed during the update, the lock is not held
            status_bak = (teDEVSTATUS)get_device_status();
            set_device_status(ST_UPGRADE);

            if ((segcp_ret & SEGCP_RET_FWUP_BANK) == segcp_ret) {
                ret = device_bank_update(); // BANK Firmware update by Configuration tool
            } else {
                ret = DEVICE_FWUP_RET_FAILED;
            }

            if (ret == DEVICE_FWUP_RET_SUCCESS) {
                status_bak = (teDEVSTATUS)get_device_status();
                set_device_status(ST_OPEN);

                segcp_lock(portMAX_DELAY);
                if (save_DevConfig_to_storage() < 0) {
                    PRT_ERR(" > SEGCP:UPDATE:SAVE_FAILED\r\n");
                }
                segcp_unlock();

                device_reboot();
            } else {
                // Clear the firmware update flags and size
                dev_config->firmware_update.fwup_size = 0;
                dev_config->firmware_update.fwup_flag = SEGCP_DISABLE;
                dev_config->firmware_update.fwup_server_flag = SEGCP_DISABLE;
                dev_config->firmware_update.fwup_copy_flag = SEGCP_DISABLE;
                // The session was closed by the request of the update, the new status may be set by seg_task
                if (get_device_status() == ST_UPGRADE) {
                    if ((status_bak == ST_CONNECT) && (getSn_SR(SOCK_DATA) != SOCK_ESTABLISHED)) {
                        status_bak = ST_OPEN;
                    }
                    set_device_status(status_bak);
                }
                // Socket 3 was closed by device_bank_update() (or never used by it): It may belong to DHCP / DNS now

                if (dev_config->serial_common.serial_debug_en) {
                    printf(" > SEGCP:UPDATE:FAILED\r\n");
                }
            }
        }

        if (segcp_ret & SEGCP_RET_REBOOT) {
            PRT_SEGCP("segcp_ret & SEGCP_RET_REBOOT\r\n");
            if (opmode == DEVICE_AT_MODE)
                if (dev_config->serial_common.serial_debug_en) {
                    platform_uart_puts((uint8_t *)"REBOOT\r\n", 8);
                }
            device_reboot();
        }
    }
}

void set_segcp_uart(uint8_t uartNum) {
    SEGCP_UART = uartNum;
}


uint8_t get_segcp_uart(void) {
    return SEGCP_UART;
}


/**
    @brief Parse one SEGCP token.
    @param pmsg The token, pmsg[msg_len] has to be a readable null terminator
    @param msg_len The number of valid bytes from pmsg to the end of the request
    @param param The buffer for the parameter
    @param param_size The size of the parameter buffer
    @return The command number, SEGCP_UNKNOWN or SEGCP_PARAM_TOOLONG
*/
uint8_t parse_SEGCP(uint8_t * pmsg, size_t msg_len, uint8_t * param, size_t param_size) {
    uint8_t** pcmd;
    uint8_t cmdnum = 0;
    size_t i;
    size_t len;

    *param = 0;

    if (msg_len < SEGCP_CMD_MAX) {
        return SEGCP_UNKNOWN;
    }

    for (pcmd = tbSEGCPCMD; *pcmd != 0; pcmd++) {
        if (!strncmp((char *)pmsg, *pcmd, strlen(*pcmd))) {
            break;
        }
    }

    if (*pcmd == 0) {
        PRT_SEGCP("[UNKNOWN]:%s\r\n", pmsg);
        return SEGCP_UNKNOWN;
    }

    cmdnum = (uint8_t)(pcmd - tbSEGCPCMD);

    if (cmdnum == (uint8_t)SEGCP_MA) {
        if ((msg_len >= SEGCP_MA_LEN) && (param_size >= 6) && (pmsg[8] == '\r') && (pmsg[9] == '\n')) {
            memcpy(param, (uint8_t*)&pmsg[2], 6);
        } else {
            return SEGCP_UNKNOWN;
        }
    } else if (cmdnum == (uint8_t)SEGCP_PW) {
        // The password has to be terminated by CR LF within the request and the field size.
        for (i = 0; ; i++) {
            if (((SEGCP_CMD_MAX + i + 1) >= msg_len) || (pmsg[SEGCP_CMD_MAX + i] == 0)) {
                return SEGCP_UNKNOWN;
            }
            if (pmsg[SEGCP_CMD_MAX + i] == '\r') {
                break;
            }
            if ((i >= SEGCP_PW_MAX) || ((i + 1) >= param_size)) {
                return SEGCP_UNKNOWN;
            }
        }

        if (pmsg[SEGCP_CMD_MAX + i + 1] != '\n') {
            return SEGCP_UNKNOWN;
        }
        memcpy(param, &pmsg[SEGCP_CMD_MAX], i);
        param[i] = 0;
    }

    else if ((cmdnum == (uint8_t)SEGCP_OC) || (cmdnum == (uint8_t)SEGCP_LC) || \
             (cmdnum == (uint8_t)SEGCP_PK)) { //|| (cmdnum == (uint8_t)SEGCP_UP))
        PRT_SEGCP("cmd == %s\r\n", tbSEGCPCMD[cmdnum]);
        // The data follows the command, proc_SEGCP() restores the delimiter which strtok_r() removed behind the token.
        // The parameter is one byte, not empty (a set command) and terminated: proc_SEGCP() takes its length.
        if (param_size < 2) {
            return SEGCP_PARAM_TOOLONG;
        }
        param[0] = 1;
        param[1] = 0;
        return cmdnum;
    } else {
        len = strnlen((char *)&pmsg[SEGCP_CMD_MAX], msg_len - SEGCP_CMD_MAX);
        if (!seg_copy_field(param, param_size, &pmsg[SEGCP_CMD_MAX], len)) {
            return SEGCP_PARAM_TOOLONG;
        }
    }
    return cmdnum;
}

/**
    @brief Set a string field of the DevConfig. SEGCP_NULL clears the field.
    @return 0: Success / SEGCP_RET_ERR_INVALIDPARAM: The string doesn't fit, the field is not changed
*/
static uint16_t set_SEGCP_string(void * field, size_t field_size, const uint8_t * param, size_t param_len) {
    if (param[0] == SEGCP_NULL) {
        *(uint8_t *)field = 0;
    } else if (!seg_copy_field(field, field_size, param, param_len)) {
        return SEGCP_RET_ERR_INVALIDPARAM;
    }
    return 0;
}

#ifdef __USE_S2E_OVER_TLS__
/**
    @brief Receive the rest of the certificate. The certificate can be divided into several datagrams.
    @param buf The buffer, len bytes are already stored
    @param cap The number of the bytes which can be stored
    @return The length of the data, -1: Failed
*/
static int recv_SEGCP_cert(uint8_t * buf, size_t len, size_t cap, const uint8_t * peer_ip, uint16_t peer_port) {
    TickType_t start = xTaskGetTickCount();
    uint8_t scratch[32];
    uint8_t ip[4] = {0, };
    uint8_t * dst;
    uint16_t port = 0;
    uint16_t remain;
    uint16_t size;
    int32_t rlen;
    uint8_t oversize;
    int ret = -1;

    while (getSn_RX_RSR(SEGCP_UDP_SOCK) > 0) {
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(SEGCP_CERT_RECV_TIMEOUT_MS)) {
            goto recv_out;
        }

        // One call reads at most one datagram, the size is limited by the space of the buffer
        dst = (len < cap) ? (buf + len) : scratch;
        size = (len < cap) ? (uint16_t)(cap - len) : (uint16_t)sizeof(scratch);
        rlen = recvfrom(SEGCP_UDP_SOCK, dst, size, ip, &port);
        if (rlen < 0) {
            goto recv_out;
        }

        // Drop the rest of the datagram, the next call has to start from the next datagram
        remain = 0;
        oversize = 0;
        getsockopt(SEGCP_UDP_SOCK, SO_REMAINSIZE, (void *)&remain);
        while (remain > 0) {
            uint8_t tmp_ip[4];
            uint16_t tmp_port;

            oversize = 1;
            if (recvfrom(SEGCP_UDP_SOCK, scratch, (remain > sizeof(scratch)) ? sizeof(scratch) : remain, tmp_ip, &tmp_port) <= 0) {
                goto recv_out;
            }
            getsockopt(SEGCP_UDP_SOCK, SO_REMAINSIZE, (void *)&remain);
        }

        // Only the requester can send the certificate
        if (memcmp(ip, peer_ip, sizeof(ip)) || (port != peer_port)) {
            memset(dst, 0x00, (size_t)rlen);
            continue;
        }
        if (oversize || ((dst == scratch) && (rlen > 0))) {
            goto recv_out;
        }
        len += (size_t)rlen;
    }
    ret = (int)len;

recv_out:
    // The data dropped into scratch (the rest of a datagram, a datagram read while the buffer is full) can be a part of
    // a certificate or a key, it must not remain on the stack
    secure_zero(scratch, sizeof(scratch));
    return ret;
}

static const char * const tbPKEYLABEL[] = {"RSA PRIVATE KEY", "EC PRIVATE KEY", "PRIVATE KEY"};
#define PKEY_LABEL_CNT  (sizeof(tbPKEYLABEL) / sizeof(tbPKEYLABEL[0]))

/**
    @brief Find the first PEM line of a private key label, e.g. "-----BEGIN EC PRIVATE KEY-----"
    @param buf The data, null terminated
    @param prefix PEM_BEGIN or PEM_END
    @param label The label of the line found (not null terminated)
    @param label_len The length of the label
    @param strict 0: The lines with the prefix which are not complete are skipped. 1: Every line with the prefix up to the
           one found has to be complete (the dashes, then a space, CR or LF as pem.c of Mbed TLS reads it), NULL is
           returned at the first one which isn't (a block cut in its BEGIN line is not skipped).
    @return The line, NULL: Not found
*/
static char * find_pem_pkey_line(char * buf, const char * prefix, const char ** label, size_t * label_len, int strict) {
    const size_t prefix_len = strlen(prefix);
    const size_t dash_len = strlen(PEM_DASHES);
    const size_t tail_len = strlen(PEM_PKEY_TAIL);
    char * p = buf;
    char * l;
    char * q;

    while ((p = strstr(p, prefix)) != NULL) {
        // The label ends at the dashes on the same line
        l = p + prefix_len;
        q = l;
        while ((*q != '\0') && (*q != '-') && (*q != '\r') && (*q != '\n')) {
            q++;
        }
        if (strncmp(q, PEM_DASHES, dash_len) ||
                (strict && (q[dash_len] != ' ') && (q[dash_len] != '\r') && (q[dash_len] != '\n'))) {
            if (strict) {
                return NULL;
            }
        } else if (((size_t)(q - l) >= tail_len) && !memcmp(q - tail_len, PEM_PKEY_TAIL, tail_len)) {
            *label = l;
            *label_len = (size_t)(q - l);
            return p;
        }
        p = l;
    }
    return NULL;
}

/**
    @brief Find the end of the private key. The first private key block has to be complete and of an accepted label:
           the BEGIN lines up to the first one of a private key label are complete, this first BEGIN line and the first
           END line of a private key label have the same accepted label, and there is no other BEGIN line between them.
           Other data in front of the block (e.g. EC PARAMETERS, a certificate) is kept as before, check_pkey() parses
           the key.
    @param mark_len The length of the END line
    @return The END line, NULL: Not accepted
*/
static char * find_pkey_end(char * buf, size_t * mark_len) {
    const char * begin_label;
    const char * end_label;
    size_t begin_len;
    size_t end_len;
    size_t i;
    char * begin;
    char * end;
    char * next;

    begin = find_pem_pkey_line(buf, PEM_BEGIN, &begin_label, &begin_len, 1);
    end = find_pem_pkey_line(buf, PEM_END, &end_label, &end_len, 0);
    if ((begin == NULL) || (end == NULL) || (end < begin)) {
        return NULL;
    }
    if ((begin_len != end_len) || memcmp(begin_label, end_label, begin_len)) {
        return NULL;
    }
    // A repeated, nested or cut block: another BEGIN line before the END line
    next = strstr(begin + strlen(PEM_BEGIN), PEM_BEGIN);
    if ((next != NULL) && (next < end)) {
        return NULL;
    }
    for (i = 0; i < PKEY_LABEL_CNT; i++) {
        if ((begin_len == strlen(tbPKEYLABEL[i])) && !memcmp(begin_label, tbPKEYLABEL[i], begin_len)) {
            *mark_len = strlen(PEM_END) + end_len + strlen(PEM_DASHES);
            return end;
        }
    }
    return NULL;
}

/**
    @brief Find the end of the Root CA certificates (OC): 1 .. SEGCP_ROOTCA_CNT_MAX complete certificate blocks, e.g. the RSA
           and the ECC root of a cloud service. Every PEM BEGIN / END line is a CERTIFICATE line, the BEGIN and END lines
           alternate from a BEGIN line, every BEGIN line ends as pem.c of Mbed TLS reads it (a space, CR, then LF): no other
           PEM data, no cut block. A BEGIN line behind the first block starts a line or follows the END line before, e.g. a
           command sent behind the data ("LC-----BEGIN CERTIFICATE-----") is no Root CA. The text in front of and between the
           blocks is kept, the text behind the last block is not stored (as before). check_ca() has to parse every block.
    @param cert_cnt The number of the certificates
    @return The END line of the last certificate, NULL: Not accepted
*/
static char * find_rootca_end(char * buf, int * cert_cnt) {
    char * p = buf;
    char * begin;
    char * end;
    char * last = NULL;
    int in_block = 0;
    int cnt = 0;

    while (1) {
        begin = strstr(p, PEM_BEGIN);
        end = strstr(p, PEM_END);
        if ((begin == NULL) && (end == NULL)) {
            break;
        }
        if ((begin != NULL) && ((end == NULL) || (begin < end))) {
            if (in_block || strncmp(begin, BEGIN_CERT, strlen(BEGIN_CERT)) || ((cnt > 0) && (begin != p) && (begin[-1] != '\n'))
                    || (++cnt > SEGCP_ROOTCA_CNT_MAX)) {
                return NULL;
            }
            p = begin + strlen(BEGIN_CERT);
            if (*p == ' ') {
                p++;
            }
            if (*p == '\r') {
                p++;
            }
            if (*p != '\n') {
                return NULL;
            }
            in_block = 1;
        } else {
            if (!in_block || strncmp(end, END_CERT, strlen(END_CERT))) {
                return NULL;
            }
            last = end;
            p = end + strlen(END_CERT);
            in_block = 0;
        }
    }
    if (in_block || (last == NULL)) {
        return NULL;
    }
    *cert_cnt = cnt;
    return last;
}

/**
    @brief Receive, check and store the certificate or the private key (PEM). OC: one or more Root CA certificates.
    @param data The data received with the command, it is cleared
    @param peer_port The UDP port of the requester, 0: There is no additional datagram
    @return 0: Success / SEGCP_RET_ERR_INVALIDPARAM
*/
static uint16_t proc_SEGCP_cert(teSEGCPCMDNUM cmdnum, uint8_t * data, size_t data_len, const uint8_t * peer_ip, uint16_t peer_port) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint16_t ret = SEGCP_RET_ERR_INVALIDPARAM;
    size_t mark_len;
    teDATASTORAGE storage;
    size_t buf_size;
    size_t pem_len;
    int cert_cnt = 1;   // The certificates which check_ca() has to parse: LC the first one, OC every one
    int len;
    uint8_t * buf;
    char * end;

    switch (cmdnum) {
    case SEGCP_OC:
        buf_size = ROOTCA_BUF_SIZE;
        storage = STORAGE_ROOTCA;
        break;
    case SEGCP_LC:
        buf_size = CLICA_BUF_SIZE;
        storage = STORAGE_CLICA;
        break;
    case SEGCP_PK:
        buf_size = PKEY_BUF_SIZE;
        storage = STORAGE_PKEY;
        break;
    default:
        return ret;
    }

    buf = pvPortMalloc(buf_size);
    if (buf == NULL) {
        PRT_SEGCP("SEGCP_CERT:ERROR:Memory allocation\r\n");
        memset(data, 0x00, data_len);
        return ret;
    }
    memset(buf, 0x00, buf_size);

    if (data_len > buf_size - SEGCP_CERT_MARGIN) {
        goto cert_out;
    }
    memcpy(buf, data, data_len);

    len = (int)data_len;
    if ((peer_ip != NULL) && (peer_port != 0)) {
        len = recv_SEGCP_cert(buf, data_len, buf_size - SEGCP_CERT_MARGIN, peer_ip, peer_port);
        if (len < 0) {
            goto cert_out;
        }
    }
    buf[len] = 0;

    if (cmdnum == SEGCP_PK) {
        end = find_pkey_end((char *)buf, &mark_len);
    } else if (cmdnum == SEGCP_OC) {
        end = find_rootca_end((char *)buf, &cert_cnt);
        mark_len = strlen(END_CERT);
    } else {
        end = strstr((char *)buf, END_CERT);
        mark_len = strlen(END_CERT);
    }
    if (end == NULL) {
        goto cert_out;
    }

    // Terminated by the line feed, SEGCP_CERT_MARGIN is reserved for this
    end += mark_len;
    if (*end == '\n') {
        end++;
    } else if ((*end == '\r') && (*(end + 1) == '\n')) {
        end += 2;
    } else {
        *end++ = '\r';
        *end++ = '\n';
    }
    pem_len = (size_t)(end - (char *)buf);
    buf[pem_len] = 0;

    if (cmdnum == SEGCP_PK) {
        if (check_pkey(buf, pem_len) < 0) {
            goto cert_out;
        }
    } else if (check_ca(buf, pem_len) != cert_cnt) {
        goto cert_out;
    }

    // The length is updated only when the certificate was checked and stored.
    // The whole sector is erased and written at once, the rest of it is 0xFF: No separate erase, no tail of the previous data.
    if (write_storage(storage, 0, buf, (uint16_t)(pem_len + 1)) < 0) {
        goto cert_out;
    }
    if (cmdnum == SEGCP_OC) {
        dev_config->ssl_option.rootca_len = pem_len;
    } else if (cmdnum == SEGCP_LC) {
        dev_config->ssl_option.clica_len = pem_len;
    } else {
        dev_config->ssl_option.pkey_len = pem_len;
    }
    // The sector has the new data: The length in RAM is kept to match it, the next save of the settings stores it.
    // The failure is answered, the requester sends the data again.
    if (save_DevConfig_to_storage() < 0) {
        PRT_ERR(" > SEGCP:CERT:SAVE_FAILED\r\n");
        goto cert_out;
    }
    ret = 0;

cert_out:
    // The buffers may have the private key
    memset(buf, 0x00, buf_size);
    vPortFree(buf);
    memset(data, 0x00, data_len);
    return ret;
}
#endif

/**
    @brief strtok_r() with SEGCP_DELIMETER, which also gives the delimiter that it replaces by the null terminator behind
           the token: The certificate commands take the rest of the request as it was received.
    @param cut The delimiter replaced (CR or LF), 0: None, the token ends at the end of the request
*/
static uint8_t * segcp_token(uint8_t * str, char ** save, char * cut) {
    char * p = (str != NULL) ? (char *)str : *save;

    *cut = 0;
    if (p != NULL) {
        p += strspn(p, SEGCP_DELIMETER);
        *cut = p[strcspn(p, SEGCP_DELIMETER)];
    }
    return (uint8_t *)strtok_r((char *)str, SEGCP_DELIMETER, save);
}

/**
    @brief Process the SEGCP request. The response never exceeds rep_size and always ends at a CR LF boundary.
    @param segcp_req The request, segcp_req[req_len] has to be a null terminator
    @param req_len The length of the request
    @param segcp_rep The response buffer
    @param rep_size The size of the response buffer
    @param peer_ip The IP address of the requester, NULL for the serial command mode
    @param peer_port The UDP port of the requester, 0 for the other modes
*/
uint16_t proc_SEGCP(uint8_t* segcp_req, size_t req_len, uint8_t* segcp_rep, size_t rep_size, uint8_t segcp_privilege, const uint8_t* peer_ip, uint16_t peer_port) {
    DevConfig *dev_config = get_DevConfig_pointer();

    //uint8_t  i = 0;
    uint16_t ret = 0;
    uint8_t  err_idx = 0;
    uint8_t  cmdnum = 0;
    uint8_t* treq;
    char*    tok_ptr = NULL;
    char     tok_cut = 0;

    char * trep = segcp_rep;
    const uint8_t * req_end = segcp_req + req_len;
    const char * rep_end = (char *)segcp_rep + rep_size - SEGCP_REP_ERR_SIZE; // The tail is reserved for the error string
    uint8_t  rep_full = 0;
    size_t   val_max = 0;
    int      val_len = 0;
    size_t   param_len = 0;

#ifdef __USE_USERS_GPIO__
    uint8_t  io_num = 0;
    uint8_t  io_type = 0;
    uint8_t  io_dir = 0;
#endif

    uint8_t  tmp_byte = 0;
    uint16_t tmp_int = 0;
    uint32_t tmp_long = 0;

    uint8_t tmp_ip[4];
    uint8_t param[SEGCP_PARAM_MAX * 2];

    //PRT_SEGCP("SEGCP_REQ : %s\r\n",segcp_req);
    memset(segcp_rep, 0, rep_size);
    treq = segcp_token(segcp_req, &tok_ptr, &tok_cut);

    while (treq) {
        //PRT_SEGCP("SEGCP_REQ_TOK : %s\r\n",treq);
        if ((size_t)(rep_end - trep) < SEGCP_REP_TOKEN_MIN) {
            cmdnum = SEGCP_UNKNOWN;
            ret |= SEGCP_RET_ERR_INVALIDPARAM;
            rep_full = 1;
        } else if ((cmdnum = parse_SEGCP(treq, (size_t)(req_end - treq), param, sizeof(param))) == SEGCP_PARAM_TOOLONG) {
            ret |= SEGCP_RET_ERR_INVALIDPARAM;
        } else if (cmdnum != SEGCP_UNKNOWN) {
            param_len = strlen((const char *)param);

            if (*param == 0) {
                memcpy(trep, tbSEGCPCMD[cmdnum], SEGCP_CMD_MAX);
                trep += SEGCP_CMD_MAX;
                *trep = 0;

                // Space for the value, CR LF is excluded
                val_len = 0;
                val_max = (size_t)(rep_end - trep) - strlen(SEGCP_DELIMETER);

                switch ((teSEGCPCMDNUM)cmdnum) {
                case SEGCP_MC: val_len = snprintf(trep, val_max, "%02X:%02X:%02X:%02X:%02X:%02X",
                                                      dev_config->network_common.mac[0], dev_config->network_common.mac[1], dev_config->network_common.mac[2],
                                                      dev_config->network_common.mac[3], dev_config->network_common.mac[4], dev_config->network_common.mac[5]);
                    break;
                case SEGCP_VR:
                    if (strcmp(STR_VERSION_STATUS, "Stable") == 0) {
                        val_len = snprintf(trep, val_max, "%d.%d.%d", dev_config->device_common.fw_ver[0],
                                           dev_config->device_common.fw_ver[1],
                                           dev_config->device_common.fw_ver[2]); // Standard stable version
                    } else if (strcmp(STR_VERSION_STATUS, "Develop") == 0) {
                        // Develop version
                        val_len = snprintf(trep, val_max, "%d.%d.%ddev", dev_config->device_common.fw_ver[0],
                                           dev_config->device_common.fw_ver[1],
                                           dev_config->device_common.fw_ver[2]);
                    } else {
                        // Custom version
                        val_len = snprintf(trep, val_max, "%d.%d.%d%s", dev_config->device_common.fw_ver[0],
                                           dev_config->device_common.fw_ver[1],
                                           dev_config->device_common.fw_ver[2], STR_VERSION_STATUS);
                    }
                    break;
                case SEGCP_MN: val_len = snprintf(trep, val_max, "%s", dev_config->device_common.device_name);
                    break;
                case SEGCP_IM: val_len = snprintf(trep, val_max, "%d", dev_config->network_option.dhcp_use);	// 0:STATIC, 1:DHCP (PPPoE X)
                    break;
                case SEGCP_OP: val_len = snprintf(trep, val_max, "%d", dev_config->network_connection.working_mode); // opmode
                    break;
                case SEGCP_CP: val_len = snprintf(trep, val_max, "%d", dev_config->tcp_option.pw_connect_en);
                    break;
                case SEGCP_DG: val_len = snprintf(trep, val_max, "%d", dev_config->serial_common.serial_debug_en);
                    break;
                case SEGCP_KA: val_len = snprintf(trep, val_max, "%d", dev_config->tcp_option.keepalive_en);
                    break;
                case SEGCP_KI: val_len = snprintf(trep, val_max, "%d", dev_config->tcp_option.keepalive_wait_time);
                    break;
                case SEGCP_KE: val_len = snprintf(trep, val_max, "%d", dev_config->tcp_option.keepalive_retry_time);
                    break;
                case SEGCP_RI: val_len = snprintf(trep, val_max, "%d", dev_config->tcp_option.reconnection);
                    break;
                case SEGCP_LI:
                    if (dev_config->network_option.dhcp_use && !flag_process_dhcp_success) {  //if dhcp doesn't be finished, send all 0
                        val_len = snprintf(trep, val_max, "0.0.0.0");
                    } else {
                        val_len = snprintf(trep, val_max, "%d.%d.%d.%d", dev_config->network_common.local_ip[0], dev_config->network_common.local_ip[1],
                                           dev_config->network_common.local_ip[2], dev_config->network_common.local_ip[3]);
                    }
                    break;
                case SEGCP_SM:
                    if (dev_config->network_option.dhcp_use && !flag_process_dhcp_success) {  //if dhcp doesn't be finished, send all 0
                        val_len = snprintf(trep, val_max, "0.0.0.0");
                    } else {
                        val_len = snprintf(trep, val_max, "%d.%d.%d.%d", dev_config->network_common.subnet[0], dev_config->network_common.subnet[1],
                                           dev_config->network_common.subnet[2], dev_config->network_common.subnet[3]);
                    }
                    break;
                case SEGCP_GW:
                    if (dev_config->network_option.dhcp_use && !flag_process_dhcp_success) {  //if dhcp doesn't be finished, send all 0
                        val_len = snprintf(trep, val_max, "0.0.0.0");
                    } else {
                        val_len = snprintf(trep, val_max, "%d.%d.%d.%d", dev_config->network_common.gateway[0], dev_config->network_common.gateway[1],
                                           dev_config->network_common.gateway[2], dev_config->network_common.gateway[3]);
                    }
                    break;
                case SEGCP_DS:
                    if (dev_config->network_option.dhcp_use && !flag_process_dhcp_success) {  //if dhcp doesn't be finished, send all 0
                        val_len = snprintf(trep, val_max, "0.0.0.0");
                    } else {
                        val_len = snprintf(trep, val_max, "%d.%d.%d.%d", dev_config->network_option.dns_server_ip[0], dev_config->network_option.dns_server_ip[1],
                                           dev_config->network_option.dns_server_ip[2], dev_config->network_option.dns_server_ip[3]);
                    }
                    break;

                case SEGCP_DH:
                    if (dev_config->device_common.device_name[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else
                        //val_len = snprintf(trep, val_max, "%s-%02X%02X%02X", dev_config->module_name, dev_config->network_info_common.mac[3], dev_config->network_info_common.mac[4], dev_config->network_info_common.mac[5]);
                        val_len = snprintf(trep, val_max, "%s-%02X%02X%02X%02X%02X%02X", dev_config->device_common.device_name,
                                           dev_config->network_common.mac[0],
                                           dev_config->network_common.mac[1],
                                           dev_config->network_common.mac[2],
                                           dev_config->network_common.mac[3],
                                           dev_config->network_common.mac[4],
                                           dev_config->network_common.mac[5]);
                    break;
                case SEGCP_LP: val_len = snprintf(trep, val_max, "%d", dev_config->network_connection.local_port);
                    break;
                case SEGCP_RP: val_len = snprintf(trep, val_max, "%d", dev_config->network_connection.remote_port);
                    break;
                case SEGCP_RH:
                    if (dev_config->network_connection.dns_use == SEGCP_DISABLE) {
                        val_len = snprintf(trep, val_max, "%d.%d.%d.%d", dev_config->network_connection.remote_ip[0],
                                           dev_config->network_connection.remote_ip[1],
                                           dev_config->network_connection.remote_ip[2],
                                           dev_config->network_connection.remote_ip[3]);
                    } else {
                        if (dev_config->network_connection.dns_domain_name[0] == 0) {
                            val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                        } else {
                            val_len = snprintf(trep, val_max, "%s", dev_config->network_connection.dns_domain_name);
                        }
                    }
                    break;
                case SEGCP_BR: val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.baud_rate);
                    break;
                case SEGCP_DB: val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.data_bits);
                    break;
                case SEGCP_PR: val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.parity);
                    break;
                case SEGCP_SB: val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.stop_bits);
                    break;
                case SEGCP_FL: val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.flow_control);
                    break;
                case SEGCP_PO: val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.protocol);
                    break;
                case SEGCP_IT: val_len = snprintf(trep, val_max, "%d", dev_config->tcp_option.inactivity);
                    break;
                case SEGCP_PT: val_len = snprintf(trep, val_max, "%d", dev_config->serial_data_packing.packing_time);
                    break;
                case SEGCP_PS: val_len = snprintf(trep, val_max, "%d", dev_config->serial_data_packing.packing_size);
                    break;
                case SEGCP_PD: val_len = snprintf(trep, val_max, "%02X", dev_config->serial_data_packing.packing_delimiter[0]);
                    break;
                case SEGCP_TE: val_len = snprintf(trep, val_max, "%d", dev_config->serial_command.serial_command);
                    break;
                case SEGCP_SS: val_len = snprintf(trep, val_max, "%02X%02X%02X", dev_config->serial_command.serial_trigger[0],
                                                      dev_config->serial_command.serial_trigger[1],
                                                      dev_config->serial_command.serial_trigger[2]);
                    break;
                case SEGCP_NP:
                    if (dev_config->tcp_option.pw_connect[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->tcp_option.pw_connect);
                    }
                    break;
                case SEGCP_SP:
                    if (dev_config->config_common.pw_search[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->config_common.pw_search);
                    }
                    break;
                case SEGCP_MA:
                case SEGCP_PW: ret |= SEGCP_RET_ERR_NOTAVAIL;
                    break;
#ifdef __USE_USERS_GPIO__
                // GET GPIOs Status / Value
                case SEGCP_GA:
                case SEGCP_GB:
                    io_num = (teSEGCPCMDNUM)cmdnum - SEGCP_GA;
                    if (get_user_io_val(USER_IO_SEL[io_num], &tmp_int) != 0) {
                        val_len = snprintf(trep, val_max, "%d", tmp_int);
                    } else {
                        ret |= SEGCP_RET_ERR_NOTAVAIL;
                    }
                    break;

                // GET GPIOs settings; Type and Direction
                case SEGCP_CA:
                case SEGCP_CB:
                    io_num = (teSEGCPCMDNUM)cmdnum - SEGCP_CA;
                    io_type = get_user_io_type(USER_IO_SEL[io_num]);
                    io_dir = get_user_io_direction(USER_IO_SEL[io_num]);
                    val_len = snprintf(trep, val_max, "%d", (((io_type & 0x01) << 1) | io_dir));
                    break;
#endif

                // GET Status pin's setting and status
                case SEGCP_SC: // mode select
                    val_len = snprintf(trep, val_max, "%d%d", dev_config->serial_option.dtr_en, dev_config->serial_option.dsr_en);
                    break;
                case SEGCP_S0:
                    val_len = snprintf(trep, val_max, "%d", get_connection_status_io(STATUS_PHYLINK_PIN)); // STATUS_PHYLINK_PIN (in) == DTR_PIN (out)
                    break;
                case SEGCP_S1:
#if (DEVICE_BOARD_NAME == PLATYPUS_S2E)
                    val_len = snprintf(trep, val_max, "%d", !get_connection_status_io(STATUS_TCPCONNECT_PIN)); // STATUS_TCPCONNECT_PIN (in) == DSR_PIN (in)
#else
                    val_len = snprintf(trep, val_max, "%d", get_connection_status_io(STATUS_TCPCONNECT_PIN)); // STATUS_TCPCONNECT_PIN (in) == DSR_PIN (in)
#endif
                    break;
                case SEGCP_RX:
                    data_buffer_flush();
                    val_len = snprintf(trep, val_max, "%s", "FLUSH");
                    break;
                case SEGCP_SV:
                    if (segcp_privilege & (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE)) {
                        ret |= SEGCP_RET_SAVE;
                    } else {
                        ret |= SEGCP_RET_ERR_NOPRIVILEGE;
                    }
                    break;
                case SEGCP_EX:
                    if (segcp_privilege & (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE)) {
                        ret |= SEGCP_RET_SWITCH;
                    } else {
                        ret |= SEGCP_RET_ERR_NOPRIVILEGE;
                    }
                    break;
                case SEGCP_RT:
                    if (segcp_privilege & (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE)) {
                        ret |= SEGCP_RET_REBOOT;
                    } else {
                        ret |= SEGCP_RET_ERR_NOPRIVILEGE;
                    }
                    break;
                case SEGCP_UN:
                    val_len = snprintf(trep, val_max, "%s", uart_if_table[dev_config->serial_option.uart_interface]);
                    break;
                case SEGCP_UI:
                    val_len = snprintf(trep, val_max, "%d", dev_config->serial_option.uart_interface);
                    break;
                case SEGCP_ST:
                    val_len = snprintf(trep, val_max, "%s", strDEVSTATUS[dev_config->network_connection.working_state]);
                    break;
                case SEGCP_FR:
                    if (segcp_privilege & (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE)) {
                        // #20161110 Hidden option, Local port number [1] + FR cmd => K! (EEPROM Erase)
                        if (dev_config->network_connection.local_port == 1) {
                            ret |= SEGCP_RET_ERASE_EEPROM | SEGCP_RET_REBOOT;    // EEPROM Erase
                        } else {
                            ret |= SEGCP_RET_FACTORY | SEGCP_RET_REBOOT;    // Factory Reset
                        }
                    } else {
                        ret |= SEGCP_RET_ERR_NOPRIVILEGE;
                    }
                    break;
                case SEGCP_EC:
                    val_len = snprintf(trep, val_max, "%d", dev_config->serial_command.serial_command_echo);
                    break;
                case SEGCP_TR:
                    val_len = snprintf(trep, val_max, "%d", dev_config->network_option.tcp_rcr_val);
                    break;
                case SEGCP_RC: // root ca option
                    val_len = snprintf(trep, val_max, "%d", dev_config->ssl_option.root_ca_option);
                    break;

                case SEGCP_CE: // client cert en/dis
                    val_len = snprintf(trep, val_max, "%d", dev_config->ssl_option.client_cert_enable);
                    break;

                case SEGCP_SO: // SSL Recv Timeout
                    val_len = snprintf(trep, val_max, "%d", dev_config->ssl_option.recv_timeout);
                    break;


                case SEGCP_QU: // mqtt username
                    if (dev_config->mqtt_option.user_name[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.user_name);
                    }
                    break;

                case SEGCP_QP: // mqtt password
                    if (dev_config->mqtt_option.password[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.password);
                    }
                    break;

                case SEGCP_QC: // mqtt client id
                    if (dev_config->mqtt_option.client_id[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.client_id);
                    }
                    break;

                case SEGCP_QK: // mqtt keepalive
                    val_len = snprintf(trep, val_max, "%d", dev_config->mqtt_option.keepalive);
                    break;

                case SEGCP_PU: // mqtt publish topic
                    if (dev_config->mqtt_option.pub_topic[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.pub_topic);
                    }
                    break;

                case SEGCP_U0: // mqtt subscribe topic
                    if (dev_config->mqtt_option.sub_topic_0[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.sub_topic_0);
                    }
                    //val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.sub_topic);
                    break;

                case SEGCP_U1: // mqtt subscribe topic
                    if (dev_config->mqtt_option.sub_topic_1[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.sub_topic_1);
                    }
                    //val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.sub_topic);
                    break;

                case SEGCP_U2: // mqtt subscribe topic
                    if (dev_config->mqtt_option.sub_topic_2[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.sub_topic_2);
                    }
                    //val_len = snprintf(trep, val_max, "%s", dev_config->mqtt_option.sub_topic);
                    break;

                case SEGCP_QO: // mqtt qos level
                    val_len = snprintf(trep, val_max, "%d", dev_config->mqtt_option.qos);
                    break;

                case SEGCP_UF: // fw bank copy flag
                    val_len = snprintf(trep, val_max, "%d", dev_config->firmware_update.fwup_copy_flag);
                    break;

                case SEGCP_SD: // device connect serial data
                    if (dev_config->device_option.device_serial_connect_data[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->device_option.device_serial_connect_data);
                    }
                    break;

                case SEGCP_DD: // device disconnect serial data
                    if (dev_config->device_option.device_serial_disconnect_data[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->device_option.device_serial_disconnect_data);
                    }
                    break;

                case SEGCP_SE: // device connect eth data
                    if (dev_config->device_option.device_eth_connect_data[0] == 0) {
                        val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    } else {
                        val_len = snprintf(trep, val_max, "%s", dev_config->device_option.device_eth_connect_data);
                    }
                    break;

                default:
                    //ret |= SEGCP_RET_ERR_NOCOMMAND;
                    //sprintf(trep,"%s", strDEVSTATUS[dev_config->network_connection[0].working_state]);
                    val_len = snprintf(trep, val_max, "%c", SEGCP_NULL);
                    break;
                }

                // The value was truncated: Discard this token and stop the processing
                if ((val_len < 0) || ((size_t)val_len >= val_max)) {
                    ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    rep_full = 1;
                }

                if (ret & (SEGCP_RET_ERR | SEGCP_RET_REBOOT | SEGCP_RET_SWITCH | SEGCP_RET_SAVE))
                    //if(ret & (SEGCP_RET_REBOOT | SEGCP_RET_SWITCH | SEGCP_RET_SAVE))
                {
                    trep -= SEGCP_CMD_MAX;
                    *trep = 0;
                } else {
                    strcat(trep, SEGCP_DELIMETER);
                    trep += strlen(trep);
                }
            } else if (segcp_privilege & (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE)) {
                switch ((teSEGCPCMDNUM)cmdnum) {
                case SEGCP_MC:
                    if ((dev_config->network_common.mac[0] == MAC_OUI0) && (dev_config->network_common.mac[1] == MAC_OUI1) && (dev_config->network_common.mac[2] == MAC_OUI2)) {
                        ret |= SEGCP_RET_ERR_IGNORED;
                    } else if (!is_macaddr(param, ".:-", dev_config->network_common.mac)) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;
                case SEGCP_VR:
                case SEGCP_MN:
                    ret |= SEGCP_RET_ERR_IGNORED;
                    break;
                case SEGCP_IM:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > SEGCP_DHCP) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->network_option.dhcp_use = tmp_byte;
                    }
                    break;
                case SEGCP_OP:
                    tmp_byte = is_hex(*param);
#ifdef __USE_S2E_OVER_TLS__
                    if (param_len != 1 || tmp_byte > MQTTS_CLIENT_MODE)
#else
                    if (param_len != 1 || tmp_byte == SSL_TCP_CLIENT_MODE || tmp_byte >= MQTTS_CLIENT_MODE)
#endif
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    else {
                        // The session is closed by seg_task, the SEGCP lock must not wait for it
                        if (dev_config->network_connection.working_mode == tmp_byte) {
                            request_socket_termination();
                        } else {
                            request_working_mode(tmp_byte);
                        }
                    }
                    break;

                case SEGCP_CP:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > SEGCP_ENABLE) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->tcp_option.pw_connect_en = tmp_byte;
                    }
                    break;
                case SEGCP_DG:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > SEG_DEBUG_ALL) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_common.serial_debug_en = tmp_byte;
                    }
                    break;
                case SEGCP_KA:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > SEGCP_ENABLE) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->tcp_option.keepalive_en = tmp_byte;
                    }
                    break;
                case SEGCP_KI:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->tcp_option.keepalive_wait_time = (uint16_t) tmp_long;
                    }
                    break;
                case SEGCP_KE:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->tcp_option.keepalive_retry_time = (uint16_t) tmp_long;
                    }
                    break;
                case SEGCP_RI:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->tcp_option.reconnection = (uint16_t) tmp_long;
                    }
                    break;
                case SEGCP_LI:
                    if (is_ipaddr(param, tmp_ip)) {
                        dev_config->network_common.local_ip[0] = tmp_ip[0];
                        dev_config->network_common.local_ip[1] = tmp_ip[1];
                        dev_config->network_common.local_ip[2] = tmp_ip[2];
                        dev_config->network_common.local_ip[3] = tmp_ip[3];
                    } else {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;
                case SEGCP_SM:
                    if (is_ipaddr(param, tmp_ip)) {
                        dev_config->network_common.subnet[0] = tmp_ip[0];
                        dev_config->network_common.subnet[1] = tmp_ip[1];
                        dev_config->network_common.subnet[2] = tmp_ip[2];
                        dev_config->network_common.subnet[3] = tmp_ip[3];
                    } else {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;
                case SEGCP_GW:
                    if (is_ipaddr(param, tmp_ip)) {
                        dev_config->network_common.gateway[0] = tmp_ip[0];
                        dev_config->network_common.gateway[1] = tmp_ip[1];
                        dev_config->network_common.gateway[2] = tmp_ip[2];
                        dev_config->network_common.gateway[3] = tmp_ip[3];
                    } else {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;
                case SEGCP_DS:
                    if (is_ipaddr(param, tmp_ip)) {
                        dev_config->network_option.dns_server_ip[0] = tmp_ip[0];
                        dev_config->network_option.dns_server_ip[1] = tmp_ip[1];
                        dev_config->network_option.dns_server_ip[2] = tmp_ip[2];
                        dev_config->network_option.dns_server_ip[3] = tmp_ip[3];
                    } else {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;

                case SEGCP_DH:
                    if (param_len > sizeof(dev_config->device_common.device_name) -1) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        if (param[0] == SEGCP_NULL) {
                            dev_config->device_common.device_name[0] = 0;
                        } else {
                            sprintf(dev_config->device_common.device_name, "%s", param);
                        }
                    }
                    break;
                case SEGCP_LP:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->network_connection.local_port = (uint16_t)tmp_long;
                    }
                    break;
                case SEGCP_RP:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->network_connection.remote_port = (uint16_t)tmp_long;
                    }
                    break;
                case SEGCP_RH:
                    if (is_ipaddr(param, tmp_ip)) {
                        dev_config->network_connection.dns_use = SEGCP_DISABLE;
                        dev_config->network_connection.remote_ip[0] = tmp_ip[0];
                        dev_config->network_connection.remote_ip[1] = tmp_ip[1];
                        dev_config->network_connection.remote_ip[2] = tmp_ip[2];
                        dev_config->network_connection.remote_ip[3] = tmp_ip[3];
                        seg_copy_field(dev_config->network_connection.dns_domain_name, sizeof(dev_config->network_connection.dns_domain_name), param, param_len);
                    } else if (param[0] == SEGCP_NULL) {
                        dev_config->network_connection.dns_use = SEGCP_ENABLE;
                        dev_config->network_connection.dns_domain_name[0] = 0;
                    } else if (is_domain_name(param, param_len) &&
                               seg_copy_field(dev_config->network_connection.dns_domain_name, sizeof(dev_config->network_connection.dns_domain_name), param, param_len)) {
                        dev_config->network_connection.dns_use = SEGCP_ENABLE;
                    } else {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }

                    break;
                case SEGCP_BR:
                    tmp_int = atoi(param);
#if (DEVICE_BOARD_NAME == W232N)
                    if (param_len > 2 || tmp_int > baud_230400) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
#else
                    if (param_len > 2 || tmp_int >= baud_max) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
#endif
                    else {
                        dev_config->serial_option.baud_rate = (uint8_t)tmp_int;
                    }
                    break;
                case SEGCP_DB:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > word_len8) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_option.data_bits = tmp_byte;
                    }
                    break;
                case SEGCP_PR:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > parity_even) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_option.parity = tmp_byte;
                    }
                    break;
                case SEGCP_SB:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > stop_bit2) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_option.stop_bits = tmp_byte;
                    }
                    break;
                case SEGCP_FL:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > flow_reverserts) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        if ((dev_config->serial_option.uart_interface == UART_IF_RS422) ||
                                (dev_config->serial_option.uart_interface == UART_IF_RS485)) {
                            if ((tmp_byte != flow_rtsonly) && (tmp_byte != flow_reverserts)) {
                                dev_config->serial_option.flow_control = flow_none;
                            } else {
                                dev_config->serial_option.flow_control = tmp_byte;
                            }
                        } else {
                            dev_config->serial_option.flow_control = tmp_byte;
                        }
                    }
                    break;
                case SEGCP_PO:
                    tmp_int = atoi(param);
                    if (param_len > 2 || tmp_int > modbus_ascii) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_option.protocol = tmp_int;
                    }
                    break;
                case SEGCP_IT:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->tcp_option.inactivity = (uint16_t)tmp_long;
                    }
                    break;
                case SEGCP_PT:
                    tmp_long = atol(param);
                    if (tmp_long > 0xFFFF) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_data_packing.packing_time = (uint16_t)tmp_long;
                    }
                    break;
                case SEGCP_PS:
                    tmp_int = atoi(param);
                    if (param_len > 4 || tmp_int > (SEG_DATA_BUF_SIZE / 2)) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_data_packing.packing_size = (uint16_t)tmp_int;
                    }
                    break;
                case SEGCP_PD:
                    if (param_len != 2 || !is_hexstr(param)) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        str_to_hex(param, &tmp_byte, sizeof(tmp_byte));
                        dev_config->serial_data_packing.packing_delimiter[0] = tmp_byte;

                        if (dev_config->serial_data_packing.packing_delimiter[0] == 0x00) {
                            dev_config->serial_data_packing.packing_delimiter_length = 0;
                        } else {
                            dev_config->serial_data_packing.packing_delimiter_length = 1;
                        }
                    }
                    break;
                case SEGCP_TE:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > SEGCP_ENABLE) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_command.serial_command = tmp_byte;
                    }
                    break;
                case SEGCP_SS:
                    if (param_len != 6 || !is_hexstr(param) || !str_to_hex(param, dev_config->serial_command.serial_trigger, sizeof(dev_config->serial_command.serial_trigger))) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;
                case SEGCP_NP:
                    if (param_len > sizeof(dev_config->tcp_option.pw_connect) -1) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        if (param[0] == SEGCP_NULL) {
                            dev_config->tcp_option.pw_connect[0] = 0;
                        } else {
                            sprintf(dev_config->tcp_option.pw_connect, "%s", param);
                        }
                    }
                    break;
                case SEGCP_SP:
                    if (param_len > sizeof(dev_config->config_common.pw_search) -1) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        if (param[0] == SEGCP_NULL) {
                            dev_config->config_common.pw_search[0] = 0;
                        } else {
                            sprintf(dev_config->config_common.pw_search, "%s", param);
                        }
                    }
                    break;

                // SET status pin mode selector
                case SEGCP_SC:
                    if ((param_len != 2) || !str_to_hex(param, &tmp_byte, sizeof(tmp_byte))) { // Invalid parameters
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        break;
                    }

                    tmp_int = (tmp_byte & 0xF0) >> 4;   // [0] PHY link / [1] DTR
                    tmp_byte = (tmp_byte & 0x0F);       // [0] TCP connection / [1] DSR

                    if ((tmp_byte > IO_HIGH) || (tmp_int > IO_HIGH)) { // Invalid parameters
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_option.dtr_en = (uint8_t)tmp_int;
                        dev_config->serial_option.dsr_en = tmp_byte;

                        // Set the DTR pin to high when the DTR signal enabled (== PHY link status disabled)
                        if (dev_config->serial_option.dtr_en == SEGCP_ENABLE) {
                            set_flowcontrol_dtr_pin(ON);
                        }
                    }
                    break;
                case SEGCP_S0:
                case SEGCP_S1:
                    ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    break;

                case SEGCP_RX:
                    ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    break;

                case SEGCP_EC:
                    tmp_byte = is_hex(*param);
                    if (param_len != 1 || tmp_byte > SEGCP_ENABLE) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->serial_command.serial_command_echo = tmp_byte;
                    }
                    break;

                case SEGCP_TR: // TCP Retransmission retry count
                    tmp_int = atoi(param);
                    if ((param_len > 3) || (tmp_int < 1) || (tmp_int > 0xFF)) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->network_option.tcp_rcr_val = (uint8_t)tmp_int;
                    }
                    break;

                case SEGCP_RC: // root ca option
                    tmp_byte = atoi(param);
                    if (tmp_byte > 2) { //0: Verify_none / 1: Verify_option / 2: Verify_require
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        break;
                    }
                    dev_config->ssl_option.root_ca_option = tmp_byte;
                    break;

                case SEGCP_CE: // client cert en/dis
                    tmp_byte = atoi(param);
                    if (tmp_byte > 1) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        break;
                    }
                    dev_config->ssl_option.client_cert_enable = tmp_byte;
                    break;

                case SEGCP_SO: // SSL Recv Timeout
                    tmp_int = atoi(param);
                    if (tmp_int > SSL_RECV_MAX_TIMEOUT) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        dev_config->ssl_option.recv_timeout = tmp_int;
                    }
                    break;

                case SEGCP_QU: // mqtt username
                    ret |= set_SEGCP_string(dev_config->mqtt_option.user_name, sizeof(dev_config->mqtt_option.user_name), param, param_len);
                    break;

                case SEGCP_QP: // mqtt password
                    ret |= set_SEGCP_string(dev_config->mqtt_option.password, sizeof(dev_config->mqtt_option.password), param, param_len);
                    break;

                case SEGCP_QC: // mqtt client id
                    ret |= set_SEGCP_string(dev_config->mqtt_option.client_id, sizeof(dev_config->mqtt_option.client_id), param, param_len);
                    break;

                case SEGCP_QK: // mqtt keepalive
                    dev_config->mqtt_option.keepalive = atoi(param);
                    break;

                case SEGCP_PU: // mqtt publish topic
                    ret |= set_SEGCP_string(dev_config->mqtt_option.pub_topic, sizeof(dev_config->mqtt_option.pub_topic), param, param_len);
                    break;

                case SEGCP_U0: // mqtt subscribe topic
                    ret |= set_SEGCP_string(dev_config->mqtt_option.sub_topic_0, sizeof(dev_config->mqtt_option.sub_topic_0), param, param_len);
                    break;

                case SEGCP_U1: // mqtt subscribe topic
                    ret |= set_SEGCP_string(dev_config->mqtt_option.sub_topic_1, sizeof(dev_config->mqtt_option.sub_topic_1), param, param_len);
                    break;

                case SEGCP_U2: // mqtt subscribe topic
                    ret |= set_SEGCP_string(dev_config->mqtt_option.sub_topic_2, sizeof(dev_config->mqtt_option.sub_topic_2), param, param_len);
                    break;

                case SEGCP_QO: // mqtt qos level
                    tmp_byte = atoi(param);
                    if (tmp_byte > 2) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        break;
                    }
                    dev_config->mqtt_option.qos = tmp_byte;
                    break;
                case SEGCP_UF: // Current Bank
                    tmp_int = atoi(param);
                    if (tmp_int > 1) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        break;
                    }
                    if (tmp_int == 1) {
                        // The bank copy is allowed only when bank 1 has a complete image.
                        if (device_fwup_image_check() < 0) {
                            ret |= SEGCP_RET_ERR_INVALIDPARAM;
                            break;
                        }
                        dev_config->firmware_update.fwup_copy_flag = SEGCP_ENABLE;
                    } else if (0 == device_bank_check(tmp_int)) {
                        dev_config->firmware_update.fwup_copy_flag = SEGCP_DISABLE;
                    }
                    break;

#ifdef __USE_S2E_OVER_TLS__
                case SEGCP_OC: // rootca
                case SEGCP_LC: // client_cert
                case SEGCP_PK: // pkey
                    // The data is the rest of the request as it was received: The delimiter which strtok_r() replaced by
                    // the null terminator behind the token is restored.
                    if (tok_cut != 0) {
                        treq[strlen((char *)treq)] = (uint8_t)tok_cut;
                    }
                    if (!(ret & SEGCP_RET_ERR)) {
                        ret |= proc_SEGCP_cert((teSEGCPCMDNUM)cmdnum, treq + SEGCP_CMD_MAX,
                                               strnlen((char *)treq + SEGCP_CMD_MAX, (size_t)(req_end - treq) - SEGCP_CMD_MAX), peer_ip, peer_port);
                    }
                    if (!(ret & SEGCP_RET_ERR)) {
                        memcpy(trep, tbSEGCPCMD[cmdnum], SEGCP_CMD_MAX);
                        trep += SEGCP_CMD_MAX;
                        strcat(trep, SEGCP_DELIMETER);
                    }
                    rep_full = 1;   // The rest of the request is the certificate, it must not be parsed as commands
                    break;
#endif // __USE_S2E_OVER_TLS__

                case SEGCP_FW: // f/w update
                    tmp_long = atol(param);

                    if (tmp_long > (uint32_t)FLASH_APP_BANK_SIZE) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        PRT_SEGCP("SEGCP_FW:ERROR:TOOBIG\r\n");
                    } else {
                        val_len = snprintf(trep, (size_t)(rep_end - trep), "FW%d.%d.%d.%d:%d\r\n", dev_config->network_common.local_ip[0],
                                           dev_config->network_common.local_ip[1],
                                           dev_config->network_common.local_ip[2],
                                           dev_config->network_common.local_ip[3],
                                           (uint16_t)DEVICE_FWUP_PORT);
                        if ((val_len < 0) || (val_len >= (rep_end - trep))) {
                            // The update is not started when the response can't be delivered.
                            *trep = 0;
                            ret |= SEGCP_RET_ERR_INVALIDPARAM;
                            rep_full = 1;
                            break;
                        }

                        if (set_fwup_request(tmp_long, peer_ip) < 0) {
                            *trep = 0;
                            ret |= SEGCP_RET_ERR_INVALIDPARAM;
                            break;
                        }
                        dev_config->firmware_update.fwup_flag = SEGCP_ENABLE;
                        ret |= SEGCP_RET_FWUP_BANK;

                        request_socket_termination();   // Processed by seg_task, the SEGCP lock must not wait for it
                        PRT_SEGCP("SEGCP_FW:OK\r\n");
                    }
                    break;

                case SEGCP_SD: // device serial connect data
                    ret |= set_SEGCP_string(dev_config->device_option.device_serial_connect_data, sizeof(dev_config->device_option.device_serial_connect_data), param, param_len);
                    break;

                case SEGCP_DD: // device serial disconnect data
                    ret |= set_SEGCP_string(dev_config->device_option.device_serial_disconnect_data, sizeof(dev_config->device_option.device_serial_disconnect_data), param, param_len);
                    break;

                case SEGCP_SE: // device eth connect data
                    ret |= set_SEGCP_string(dev_config->device_option.device_eth_connect_data, sizeof(dev_config->device_option.device_eth_connect_data), param, param_len);
                    break;

#ifdef __USE_USERS_GPIO__
                // SET GPIOs Status / Value (Digital output only)
                case SEGCP_GA:
                case SEGCP_GB:
                    io_num = (teSEGCPCMDNUM)cmdnum - SEGCP_GA;
                    tmp_int = is_hex(*param);
                    if (param_len != 1 || tmp_int > IO_HIGH) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else if (set_user_io_val(USER_IO_SEL[io_num], &tmp_int) == 0) {
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    }
                    break;

                // SET GPIOs settings; Type and Direction ('Analog output' mode is not allowed)
                case SEGCP_CA:
                case SEGCP_CB:
                    io_num = (teSEGCPCMDNUM)cmdnum - SEGCP_CA;
                    tmp_int = atoi(param);

                    io_type = (uint8_t)(tmp_int >> 1);
                    io_dir = (uint8_t)(tmp_int & 0x01);

                    if ((param_len > 2) || (io_type > IO_ANALOG_IN) || (io_dir > IO_OUTPUT)) { // Invalid parameters
                        ret |= SEGCP_RET_ERR_INVALIDPARAM;
                    } else {
                        if ((io_type == IO_ANALOG_IN) && (io_dir == IO_OUTPUT)) { // This case not allowed. (Analog output)
                            ret |= SEGCP_RET_ERR_INVALIDPARAM;
                        } else {
                            // IO type and Direction settings
                            set_user_io_type(USER_IO_SEL[io_num], io_type);
                            set_user_io_direction(USER_IO_SEL[io_num], io_dir);
                            init_user_io(USER_IO_SEL[io_num]);
                        }
                    }
                    break;
#endif
                case SEGCP_UN:
                case SEGCP_ST:
                case SEGCP_MA:
                case SEGCP_EX:
                case SEGCP_SV:
                case SEGCP_RT:
                case SEGCP_FR:
                case SEGCP_PW:
                case SEGCP_UI:
                    ret |= SEGCP_RET_ERR_NOTAVAIL;
                    break;
                default:
                    //ret |= SEGCP_RET_ERR_NOCOMMAND;
                    break;
                }
            } else {
                ret |= SEGCP_RET_ERR_NOPRIVILEGE;
            }
        } else {
            ret |= SEGCP_RET_ERR_NOCOMMAND;
        }

        // Process the serial command mode
        if (opmode == DEVICE_AT_MODE || get_uart_spi_if()) {
            if (ret & SEGCP_RET_ERR) {
                if (strlen((char *)treq) > SEGCP_CMD_MAX) {
                    treq[SEGCP_CMD_MAX] = 0;
                }
                // ret has the other bits too (e.g., SEGCP_RET_ERASE_EEPROM), or several errors
                err_idx = SEGCP_ERR_INDEX(ret);
                snprintf(trep, (size_t)((char *)segcp_rep + rep_size - trep), "%s:%s\r\n", tbSEGCPERR[err_idx],
                         ((cmdnum != SEGCP_UNKNOWN) && (cmdnum != SEGCP_PARAM_TOOLONG)) ? tbSEGCPCMD[cmdnum] : treq);
#ifdef DBG_LEVEL_SEGCP
                PRT_SEGCP("ERROR : %s\r\n", trep);
#endif
                data_buffer_flush();
                // The rest of the request is not processed: It is cleared, it may have the data of a certificate
                memset(treq, 0x00, (size_t)(req_end - treq));
                return ret;
            }
        }
        if (rep_full) {
            break;
        }
        treq = segcp_token(NULL, &tok_ptr, &tok_cut);
    }

#ifdef DBG_LEVEL_SEGCP
    PRT_SEGCP("END of [proc_SEGCP] function - RET[0x%.4x]\r\n", ret);
#endif

    return ret;
}

uint16_t proc_SEGCP_udp(uint8_t* segcp_req, uint8_t* segcp_rep) {
    DevConfig *dev_config = get_DevConfig_pointer();

    uint16_t ret = 0;
    uint16_t len = 0;
    int32_t rlen;
    size_t pw_len;

    uint8_t destip[4] = {0, };
    uint16_t destport = 0;

    uint8_t* treq;
    uint8_t* trep;
    uint8_t segcp_privilege = SEGCP_PRIVILEGE_CLR;

    switch (getSn_SR(SEGCP_UDP_SOCK)) {
    case SOCK_UDP:
        //xSemaphoreTake(segcp_udp_sem, portMAX_DELAY);
        getsockopt(SEGCP_UDP_SOCK, SO_RECVBUF, (void *)&len);
        if (len > 0) {
            treq = segcp_req;
            trep = segcp_rep;
            if (len > CONFIG_BUF_SIZE - 1) {
                len = CONFIG_BUF_SIZE - 1;    // avoiding buffer overflow
            }
            rlen = recvfrom(SEGCP_UDP_SOCK, treq, len, destip, &destport);
            if (rlen <= 0) {
                break;
            }
            //reg_val = (SIK_RECEIVED) & 0x00FF;
            //ctlsocket(SEGCP_UDP_SOCK, CS_CLR_INTERRUPT, (void *)&reg_val);

            treq[rlen] = 0;

            // The command is checked before the parsing: Only 'MA' is allowed in front of the authentication.
            if ((rlen >= SEGCP_MA_LEN) && !memcmp(treq, "MA", SEGCP_CMD_MAX) &&
                    (SEGCP_MA == parse_SEGCP(treq, (size_t)rlen, tpar, sizeof(tpar)))) {
                if (!memcmp(tpar, "\xFF\xFF\xFF\xFF\xFF\xFF", 6)) {
                    segcp_privilege |= (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_READ);
                } else if (!memcmp(tpar, dev_config->network_common.mac, sizeof(dev_config->network_common.mac))) {
                    segcp_privilege |= (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE);
                } else {
                    // A request to another device (the tool sends to the broadcast address), it may have a private key
                    memset(segcp_req, 0x00, (size_t)rlen);
                    break;
                }

                if (segcp_privilege & SEGCP_PRIVILEGE_SET) {
                    sprintf(trep, "%s%c%c%c%c%c%c\r\n", tbSEGCPCMD[SEGCP_MA],
                            dev_config->network_common.mac[0],
                            dev_config->network_common.mac[1],
                            dev_config->network_common.mac[2],
                            dev_config->network_common.mac[3],
                            dev_config->network_common.mac[4],
                            dev_config->network_common.mac[5]);

                    treq += SEGCP_MA_LEN;
                    trep += SEGCP_MA_LEN;
                    rlen -= SEGCP_MA_LEN;

                    if ((rlen >= SEGCP_PW_LEN_MIN) && !memcmp(treq, "PW", SEGCP_CMD_MAX) &&
                            (SEGCP_PW == parse_SEGCP(treq, (size_t)rlen, tpar, sizeof(tpar)))) {
                        if ((tpar[0] == SEGCP_NULL && dev_config->config_common.pw_search[0] == 0) ||
                                secure_pw_equal(tpar, strlen((char *)tpar), dev_config->config_common.pw_search, sizeof(dev_config->config_common.pw_search))) {
                            pw_len = strlen(tpar) + SEGCP_PW_LEN_MIN;
                            memcpy(trep, treq, pw_len); // "PWxxxx\r\n"
                            treq += pw_len;
                            trep += pw_len;
                            rlen -= pw_len;
                            ret = proc_SEGCP(treq, (size_t)rlen, trep, CONFIG_BUF_SIZE - (size_t)(trep - segcp_rep), segcp_privilege, destip, destport);

                            sendto(SEGCP_UDP_SOCK, segcp_rep, SEGCP_MA_LEN + pw_len + strlen(trep), "\xFF\xFF\xFF\xFF", destport);

                            //PRT_SEGCP("tpar_len = %d, trep_len = %d\r\n", strlen(tpar), strlen(trep));

                            //PRT_SEGCP("tpar = %s, trep = %s\r\n", tpar, trep);
                            //PRT_SEGCP("send to len = %d\r\n", 14+strlen(tpar)+strlen(trep));
                            PRT_SEGCP(">> response len: %d\r\n", SEGCP_MA_LEN + pw_len + strlen(trep));
                        }
                    }
                    // The request is cleared, processed or rejected (a wrong password), it may have a private key
                    memset(treq, 0x00, (size_t)rlen);
                } else {
                    return 0;
                }
            } else {
                // Not a request, e.g. the rest of a certificate which was not received with its command: It is cleared
                memset(segcp_req, 0x00, (size_t)rlen);
                return 0;
            }
        }
        //            reg_val = (SIK_RECEIVED) & 0x00FF;
        //            ctlsocket(SEGCP_UDP_SOCK, CS_CLR_INTERRUPT, (void *)&reg_val);
        break;
    case SOCK_CLOSED:
        socket(SEGCP_UDP_SOCK, Sn_MR_UDP, DEVICE_SEGCP_PORT, 0x00);
        break;
    }
    return ret;
}

uint16_t proc_SEGCP_tcp(uint8_t* segcp_req, uint8_t* segcp_rep) {
    uint16_t ret = 0;
    uint16_t len = 0;
    uint16_t reg_val;

    switch (getSn_SR(SEGCP_TCP_SOCK)) {
    case SOCK_INIT:
        break;

    case SOCK_LISTEN:
        break;

    case SOCK_ESTABLISHED:
        if (getSn_IR(SEGCP_TCP_SOCK) & Sn_IR_CON) {
            // TCP unicast search: Keep-alive timer enable
            enable_configtool_keepalive_timer = ENABLE;
            configtool_keepalive_time = 0;
            reg_val = SIK_CONNECTED & 0x00FF; // except SIK_SENT(send OK) interrupt
            ctlsocket(SEGCP_TCP_SOCK, CS_CLR_INTERRUPT, (void *)&reg_val);
        }

        if (flag_send_configtool_keepalive == SEGCP_ENABLE) { // default: 15sec
            flag_send_configtool_keepalive = SEGCP_DISABLE;    // flag clear
        }

        getsockopt(SEGCP_TCP_SOCK, SO_RECVBUF, (void *)&len);
        if (len > 0) {
            if (!segcp_lock(portMAX_DELAY)) {
                break;
            }
            ret = proc_SEGCP_tcp_request(segcp_req, segcp_rep, len);
            segcp_unlock();
        }
        break;

    case SOCK_CLOSE_WAIT:
        PRT_SEGCP("case SOCK_CLOSE_WAIT:\r\n");
        disconnect(SEGCP_TCP_SOCK);

    case SOCK_CLOSED:
    case SOCK_FIN_WAIT:
        PRT_SEGCP("case SOCK_CLOSED:\r\n");
        close(SEGCP_TCP_SOCK);

        if (socket(SEGCP_TCP_SOCK, Sn_MR_TCP, DEVICE_SEGCP_PORT, SF_TCP_NODELAY) == SEGCP_TCP_SOCK) {
            //Keep-alive timer keep disabled until TCP connection established.
            enable_configtool_keepalive_timer = DISABLE;
            listen(SEGCP_TCP_SOCK);
        }
        break;
    }
    return ret;
}

// Process one request of the TCP connection, the SEGCP lock is held
static uint16_t proc_SEGCP_tcp_request(uint8_t* segcp_req, uint8_t* segcp_rep, uint16_t len) {
    DevConfig *dev_config = get_DevConfig_pointer();

    uint16_t ret = 0;
    int32_t rlen;
    size_t pw_len;

    uint8_t peer_ip[4] = {0, };
    uint8_t * treq = segcp_req;
    uint8_t * trep = segcp_rep;
    uint8_t segcp_privilege = SEGCP_PRIVILEGE_CLR;

    if (len > CONFIG_BUF_SIZE) {
        len = CONFIG_BUF_SIZE;    // avoiding buffer overflow
    }
    rlen = recv(SEGCP_TCP_SOCK, treq, len);
    if (rlen <= 0) {
        return 0;
    }
    rlen -= 1;
    treq[rlen] = 0x00;

    // The command is checked before the parsing: Only 'MA' is allowed in front of the authentication.
    if ((rlen >= SEGCP_MA_LEN) && !memcmp(treq, "MA", SEGCP_CMD_MAX) &&
            (SEGCP_MA == parse_SEGCP(treq, (size_t)rlen, tpar, sizeof(tpar)))) {
        if (!memcmp(tpar, "\xFF\xFF\xFF\xFF\xFF\xFF", 6)) {
            segcp_privilege |= (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_READ);
        } else if (!memcmp(tpar, dev_config->network_common.mac, sizeof(dev_config->network_common.mac))) {
            segcp_privilege |= (SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE);
        } else {
            // A request to another device, it may have a private key
            memset(segcp_req, 0x00, (size_t)rlen);
            return 0;
        }

        if (segcp_privilege & SEGCP_PRIVILEGE_SET) {
            sprintf(trep, "%s%c%c%c%c%c%c\r\n", tbSEGCPCMD[SEGCP_MA],
                    dev_config->network_common.mac[0],
                    dev_config->network_common.mac[1],
                    dev_config->network_common.mac[2],
                    dev_config->network_common.mac[3],
                    dev_config->network_common.mac[4],
                    dev_config->network_common.mac[5]);

            treq += SEGCP_MA_LEN;
            trep += SEGCP_MA_LEN;
            rlen -= SEGCP_MA_LEN;

            if ((rlen >= SEGCP_PW_LEN_MIN) && !memcmp(treq, "PW", SEGCP_CMD_MAX) &&
                    (SEGCP_PW == parse_SEGCP(treq, (size_t)rlen, tpar, sizeof(tpar)))) {
                if ((tpar[0] == SEGCP_NULL && dev_config->config_common.pw_search[0] == 0) ||
                        secure_pw_equal(tpar, strlen((char *)tpar), dev_config->config_common.pw_search, sizeof(dev_config->config_common.pw_search))) {
                    pw_len = strlen(tpar) + SEGCP_PW_LEN_MIN;
                    memcpy(trep, treq, pw_len); // "PWxxxx\r\n"
                    treq += pw_len;
                    trep += pw_len;
                    rlen -= pw_len;
                    getSn_DIPR(SEGCP_TCP_SOCK, peer_ip);
                    ret = proc_SEGCP(treq, (size_t)rlen, trep, CONFIG_BUF_SIZE - (size_t)(trep - segcp_rep), segcp_privilege, peer_ip, 0);
                    send_SEGCP_tcp(segcp_rep, (uint16_t)(SEGCP_MA_LEN + pw_len + strlen(trep)));
                }
            }
            // The request is cleared, processed or rejected (a wrong password), it may have a private key
            memset(treq, 0x00, (size_t)rlen);
        } else {
            return 0;
        }
    } else {
        // Not a request (no authentication in front of it): It is cleared, it may have a private key
        memset(segcp_req, 0x00, (size_t)rlen);
        return 0;
    }
    return ret;
}

// The blocking send() waits for the peer without limit, the waiting time has to be limited because the SEGCP lock is held
static void send_SEGCP_tcp(uint8_t * buf, uint16_t len) {
    TickType_t start = xTaskGetTickCount();
    uint16_t sent = 0;
    uint16_t size;
    int32_t ret;

    while (sent < len) {
        size = len - sent;
        if (size > getSn_TxMAX(SEGCP_TCP_SOCK)) {
            size = getSn_TxMAX(SEGCP_TCP_SOCK);
        }
        if (getSn_TX_FSR(SEGCP_TCP_SOCK) >= size) {
            ret = send(SEGCP_TCP_SOCK, buf + sent, size);
            if (ret < 0) {
                return;
            }
            sent += (uint16_t)ret;
            if (ret > 0) {
                continue;
            }
        }
        if (getSn_SR(SEGCP_TCP_SOCK) != SOCK_ESTABLISHED) {
            return;
        }
        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(SEGCP_TCP_SEND_TIMEOUT_MS)) {
            close(SEGCP_TCP_SOCK);
            return;
        }
        vTaskDelay(1);
    }
}

/**
    @brief Copy the response of the serial command to the debug UART. The values of the passwords (SP, NP, QP)
           are masked in this copy only, the response itself is not changed.
    @param rep The response, a null terminated sequence of the lines terminated by CR LF
*/
static void print_SEGCP_debug(const uint8_t * rep) {
    const char * line = (const char *)rep;
    size_t len;

    while (*line) {
        // The length of the line without CR LF
        for (len = 0; (line[len] != 0) && !((line[len] == '\r') && (line[len + 1] == '\n')); len++) {
        }
        if ((len >= SEGCP_CMD_MAX) &&
                (!memcmp(line, tbSEGCPCMD[SEGCP_SP], SEGCP_CMD_MAX) || !memcmp(line, tbSEGCPCMD[SEGCP_NP], SEGCP_CMD_MAX) ||
                 !memcmp(line, tbSEGCPCMD[SEGCP_QP], SEGCP_CMD_MAX))) {
            printf("%.*s****", SEGCP_CMD_MAX, line);
        } else {
            printf("%.*s", (int)len, line);
        }
        if (line[len] != 0) {
            printf("%s", SEGCP_DELIMETER);
            len += 2;   // CR LF
        }
        line += len;
    }
}

uint16_t proc_SEGCP_serial(uint8_t * segcp_req, uint8_t * segcp_rep) {
    DevConfig *dev_config = get_DevConfig_pointer();

    uint16_t len = 0;
    uint16_t ret = 0;
    uint8_t segcp_privilege;

    if (get_uart_spi_if()) {
        segcp_privilege = SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE;
        len = strnlen((char *)segcp_req, CONFIG_BUF_SIZE - 1);
        segcp_req[len] = 0;
        if (!segcp_lock(portMAX_DELAY)) {
            return 0;
        }
        /*  The response is made after the 4 bytes of the SPI header and sent from this buffer (final review c5): the
            data buffer may hold Ethernet data staged for the master (seg_spi_stage(), also on the other core while
            this transfer is owned), it is not overwritten. */
        ret = proc_SEGCP(segcp_req, len, segcp_rep + SEGCP_SPI_HDR_LEN, CONFIG_BUF_SIZE - SEGCP_SPI_HDR_LEN, segcp_privilege, NULL, 0);
        segcp_unlock();
        if (segcp_rep[SEGCP_SPI_HDR_LEN]) {
            len = strlen((char *)segcp_rep + SEGCP_SPI_HDR_LEN);
            segcp_rep[0] = SPI_SLAVE_WRITE_LEN_CMD;
            memcpy(&segcp_rep[1], &len, 2);
            segcp_rep[3] = SPI_DUMMY;

            if (dev_config->serial_common.serial_debug_en) {
                print_SEGCP_debug(segcp_rep + SEGCP_SPI_HDR_LEN);
            }

            GPIO_Output_Reset(DATA0_SPI_INT_PIN);
            vTaskEnterCritical();
            platform_spi_write(segcp_rep, len + SEGCP_SPI_HDR_LEN);
            vTaskExitCritical();
            spi_int_idle_resume();  // INT high before the resume unless Ethernet data is staged (L1), not over the data staged after it
        } else { //AT Command Set
            spi_send_ack();
            spi_int_idle_resume();
        }
    } else {
        if (get_data_buffer_usedsize()) {
            len = uart_get_commandline(segcp_req, CONFIG_BUF_SIZE);
            if (len != 0) {
                segcp_privilege = SEGCP_PRIVILEGE_SET | SEGCP_PRIVILEGE_WRITE;
                if (len > CONFIG_BUF_SIZE - 1) {
                    len = CONFIG_BUF_SIZE - 1;
                }
                segcp_req[len] = 0;
                if (!segcp_lock(portMAX_DELAY)) {
                    return 0;
                }
                ret = proc_SEGCP(segcp_req, len, segcp_rep, CONFIG_BUF_SIZE, segcp_privilege, NULL, 0);
                segcp_unlock();
                if (segcp_rep[0]) {
                    if (dev_config->serial_common.serial_debug_en) {
                        print_SEGCP_debug(segcp_rep);
                    }
                    platform_uart_puts(segcp_rep, strlen((char *)segcp_rep));
                }
            }
        }
    }
    return ret;
}

// Wait for the next byte of the command
static uint8_t uart_get_command_byte(void) {
    int32_t ch;

    while ((ch = data_buffer_getc_nonblk()) == RET_NOK) {
        vTaskDelay(1);
    }
    return (uint8_t)ch;
}

/**
    @brief OC: Receive the data behind an END CERTIFICATE line (more Root CA certificates) up to a pause of
           SEGCP_CERT_IDLE_MS. The bytes which don't fit are received and dropped, the command is then cut to its name and
           rejected (CR and LF are only dropped, as the line end of the last certificate was before): the rest of a too long
           certificate data is not taken as commands. A line without the pause ends after maxSize bytes dropped (the rest
           of the received data is flushed).
    @param n The number of the bytes in buf
    @return The number of the bytes in buf
*/
static uint16_t uart_get_cert_tail(uint8_t * buf, uint16_t n, uint16_t maxSize) {
    TickType_t last = xTaskGetTickCount();
    int32_t ch;
    uint8_t over = 0;
    uint16_t drop = 0;

    while ((xTaskGetTickCount() - last) < pdMS_TO_TICKS(SEGCP_CERT_IDLE_MS)) {
        ch = data_buffer_getc_nonblk();
        if (ch == RET_NOK) {
            vTaskDelay(1);
            continue;
        }
        last = xTaskGetTickCount();
        if (n < maxSize - 1) {
            buf[n++] = (uint8_t)ch;
        } else {
            if ((ch != '\r') && (ch != '\n')) {
                over = 1;
            }
            if (++drop >= maxSize) {
                data_buffer_flush();
                break;
            }
        }
    }
    if (over) {
        memset(buf + SEGCP_CMD_MAX, 0x00, maxSize - SEGCP_CMD_MAX);
        n = SEGCP_CMD_MAX;
    }
    return n;
}

// The bytes received so far end with one of the marks
static int ends_with_mark(const uint8_t * buf, uint16_t n, const char * const * marks, size_t cnt) {
    size_t i;
    size_t len;

    for (i = 0; i < cnt; i++) {
        len = strlen(marks[i]);
        if ((n >= len) && !memcmp(buf + n - len, marks[i], len)) {
            return 1;
        }
    }
    return 0;
}

uint16_t uart_get_commandline(uint8_t* buf, uint16_t maxSize) {
    DevConfig *dev_config = get_DevConfig_pointer();

    uint16_t n = 0;     // The number of the bytes in buf, the last byte of buf is reserved for the null terminator
    uint16_t len = get_data_buffer_usedsize();
    const char * const * end_marks = NULL;
    size_t mark_cnt = 0;

    if (len >= 4) { // Minimum of command: 4-bytes, e.g., MC\r\n (MC$0d$0a)
        memset(buf, 0, maxSize);
        while (n < maxSize - 1) {
            buf[n++] = uart_get_command_byte();
            if (buf[n - 1] == 0x0a) {
                break;    // [0x0a]: end of command (Line feed)
            }
        }

        if ((!(memcmp(buf, "OC", SEGCP_CMD_MAX))) || (!(memcmp(buf, "LC", SEGCP_CMD_MAX)))) {
            end_marks = tbCERTEND;
            mark_cnt = sizeof(tbCERTEND) / sizeof(tbCERTEND[0]);
        } else if (!(memcmp(buf, "PK", SEGCP_CMD_MAX))) {
            end_marks = tbPKEYEND;
            mark_cnt = sizeof(tbPKEYEND) / sizeof(tbPKEYEND[0]);
        }

        if (end_marks != NULL) {
            while (n < maxSize - 1) {
                buf[n++] = uart_get_command_byte();
                // Only the bytes received so far are checked
                if (ends_with_mark(buf, n, end_marks, mark_cnt)) {
                    if (!memcmp(buf, "OC", SEGCP_CMD_MAX)) {
                        n = uart_get_cert_tail(buf, n, maxSize);
                    } else {
                        vTaskDelay(10);
                        data_buffer_flush();
                    }
                    break;
                }
            }
        }
        buf[n] = 0x00; // end of string
        PRT_SEGCP("command len = %d\r\n", n);
        if (dev_config->serial_command.serial_command_echo == SEGCP_ENABLE) {
            platform_uart_puts(buf, n - 1);
        }
    } else {
        return 0;
    }
    return (uint16_t)strlen(buf);
}

// Function for Timer
void segcp_timer_msec(void) {
    if (enable_configtool_keepalive_timer) {
        if (configtool_keepalive_time < 0xFFFF) {
            configtool_keepalive_time++;
        } else {
            configtool_keepalive_time = 0;
        }

        if (configtool_keepalive_time >= CONFIGTOOL_KEEPALIVE_TIME_MS) {
            flag_send_configtool_keepalive = SEGCP_ENABLE;
            configtool_keepalive_time = 0;
        }
    }
}

void segcp_udp_task(void *argument) {

    while (1) {
        if (get_net_status() == NET_LINK_DISCONNECTED) {
            PRT_SEGCP("get_net_status() != NET_LINK_DISCONNECTED\r\n");
            xSemaphoreTake(net_segcp_udp_sem, portMAX_DELAY);
            PRT_SEGCP("xSemaphoreTake(net_segcp_sem, portMAX_DELAY)\r\n");
        }
        //xSemaphoreTake(recv_segcp_sem, portMAX_DELAY);
        //PRT_SEGCP("start do_segcp_udp\r\n");
        do_segcp_udp();
        vTaskDelay(200);
    }
}

void segcp_tcp_task(void *argument) {

    while (1) {
        if (get_net_status() == NET_LINK_DISCONNECTED) {
            PRT_SEGCP("get_net_status() != NET_LINK_DISCONNECTED\r\n");
            xSemaphoreTake(net_segcp_tcp_sem, portMAX_DELAY);
            PRT_SEGCP("xSemaphoreTake(net_segcp_sem, portMAX_DELAY)\r\n");
        }
        //xSemaphoreTake(recv_segcp_sem, portMAX_DELAY);
        //PRT_SEGCP("start do_segcp_tcp\r\n");
        do_segcp_tcp();
        vTaskDelay(200);
    }
}


void segcp_serial_task(void *argument) {

    while (1) {
        xSemaphoreTake(segcp_uart_sem, portMAX_DELAY);

        // Serial AT command mode enabled, initial settings
        if ((opmode == DEVICE_GW_MODE) && (sw_modeswitch_at_mode_on == SEG_ENABLE)) {
            // Mode switch
            init_trigger_modeswitch(DEVICE_AT_MODE);

            // Socket disconnect (TCP only) / close: Done by seg_task, this task doesn't wait for seg_critical_sem
            request_socket_termination();

            // Mode switch flag disabled
            sw_modeswitch_at_mode_on = SEG_DISABLE;
        } else {
            do_segcp_serial();
        }
        //vTaskDelay(10);
    }
}

