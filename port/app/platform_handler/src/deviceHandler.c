
#include <string.h>
#include <stdlib.h>
#include "common.h"
#include "ConfigData.h"
#include "wizchip_conf.h"

#include "socket.h"
#include "seg.h"
#include "segcp.h"
#include "flashHandler.h"
#include "storageHandler.h"
#include "gpioHandler.h"
#include "deviceHandler.h"
#include "uartHandler.h"
#include "timerHandler.h"
#include "netHandler.h"
#include "util.h"

#include "dns.h"
#include "dhcp.h"

int32_t get_firmware_from_network(uint8_t sock, uint8_t * buf);
uint16_t get_firmware_from_server(uint8_t sock, uint8_t * server_ip, uint8_t * buf);

void reset_fw_update_timer(void);
uint16_t get_any_port(void);

uint8_t reset_flag = 0;
static uint16_t any_port = 0;

uint8_t g_send_buf[DATA_BUF_SIZE];
uint8_t g_recv_mqtt_buf[DATA_BUF_SIZE];
uint8_t g_recv_buf[DATA_BUF_SIZE];

extern TimerHandle_t reset_timer;

#define FACTORY_ERASE_RETRY_MAX     3

// The sector is erased only when every byte reads back as 0xFF
static int is_flash_sector_erased(uint32_t addr) {
    const volatile uint8_t *p = (const volatile uint8_t *)(XIP_BASE + addr);
    uint32_t i;

    for (i = 0; i < FLASH_SECTOR_SIZE; i++) {
        if (p[i] != 0xFF) {
            return 0;
        }
    }
    return 1;
}

/**
    @brief Erase the Root CA, the client certificate and the private key (user factory reset only, T-0507).
           A failed erase is tried again a limited number of times, it is never reported as success.
    @return FLASH_RET_OK: All three sectors are erased / FLASH_RET_ERR: At least one sector was not erased
*/
static int erase_credential_storage(void) {
    static const teDATASTORAGE stype[] = {STORAGE_ROOTCA, STORAGE_CLICA, STORAGE_PKEY};
    static const uint32_t addr[] = {FLASH_ROOTCA_ADDR, FLASH_CLICA_ADDR, FLASH_PRIKEY_ADDR};
    int ret = FLASH_RET_OK;
    uint8_t i, retry;

    for (i = 0; i < (sizeof(stype) / sizeof(stype[0])); i++) {
        for (retry = 0; retry < FACTORY_ERASE_RETRY_MAX; retry++) {
            if ((erase_storage(stype[i]) == FLASH_RET_OK) && is_flash_sector_erased(addr[i])) {
                break;
            }
        }
        if (retry >= FACTORY_ERASE_RETRY_MAX) {
            PRT_ERR(" > FACTORY_RESET: Failed to erase the credential sector %d\r\n", i);
            ret = FLASH_RET_ERR;
        }
    }
    return ret;
}

/**
    @brief Factory reset requested by the user (SEGCP FR, web, button). The automatic reset by the size of the stored
           settings doesn't use this function: The certificates, the key and their lengths are kept there.
    @return FLASH_RET_OK: Done / FLASH_RET_ERR: A credential sector was not erased or the settings were not saved
*/
int device_set_factory_default(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    int ret;

    // Erased before the settings are saved: A power loss in between leaves the old lengths with erased sectors (TLS fails),
    // never a key in the flash which the saved settings show as removed
    ret = erase_credential_storage();

    // A-2: The working mode is overwritten: Requested as a change before and after, so the readers stop at once and
    // seg_task closes the session of the previous mode (a TLS session is never read as plain data until the reboot)
    request_working_mode(dev_config->network_connection.working_mode);
    set_DevConfig_to_factory_value();
    request_working_mode(dev_config->network_connection.working_mode);

    // Cleared even when the erase failed: The previous credentials must not be used any more
    dev_config->ssl_option.rootca_len = 0;
    dev_config->ssl_option.clica_len = 0;
    dev_config->ssl_option.pkey_len = 0;

    // The pending bank copy and the size of the previous image are not kept (Q-12).
    // device_fwup_finish() sets the size and the flag in the critical section too, the pair is never mixed.
    taskENTER_CRITICAL();
    memset(&dev_config->firmware_update, 0x00, sizeof(dev_config->firmware_update));
    taskEXIT_CRITICAL();

    if (save_DevConfig_to_storage() != FLASH_RET_OK) {
        PRT_ERR(" > FACTORY_RESET: Failed to save the settings\r\n");
        ret = FLASH_RET_ERR;
    }
    return ret;
}


void device_socket_termination(void) {
    uint8_t i;
    for (i = 0; i < _WIZCHIP_SOCK_NUM_; i++) {
        process_socket_termination(i, SOCK_TERMINATION_DELAY, SOCK_TERMINATION_REBOOT);
    }
}

void device_reboot(void) {
    device_socket_termination();
    device_raw_reboot();
    while (1);
}

void device_raw_reboot(void) {
    //NVIC_SystemReset();
    reset_flag = 1;
    watchdog_reboot(0, SRAM_END, 10);
    while (1);
}

void device_wdt_reset(void) {
    if (get_reset_flag() == 0) {
        watchdog_update();
    }
}

void reset_timer_callback(TimerHandle_t xTimer) {
    PRT_INFO("Timer Reset\r\n");
    reset_flag = 1;
    watchdog_reboot(0, SRAM_END, 1);
}

uint8_t get_reset_flag(void) {
    return reset_flag;
}

#if 0
void disable_interrupts(void) {
    SysTick->CTRL &= ~1;

    NVIC->ICER[0] = 0xFFFFFFFF;
    NVIC->ICPR[0] = 0xFFFFFFFF;
}
#endif

void reset_peripherals(void) {
    reset_block(~(
                    RESETS_RESET_IO_QSPI_BITS |
                    RESETS_RESET_PADS_QSPI_BITS |
                    RESETS_RESET_SYSCFG_BITS |
                    RESETS_RESET_PLL_SYS_BITS
                ));
}


void jump_to_app(uint32_t app_addr) {
    uint32_t reset_vector = *(volatile uint32_t *)(app_addr + 0x04);
    SCB->VTOR = app_addr;

    asm volatile("msr msp, %0"::"g"
                 (*(volatile uint32_t *)app_addr));
    asm volatile("bx %0"::"r"(reset_vector));
}

// Firmware update session: The update data is accepted only from the requester of the 'FW' command
static uint8_t fwup_peer_ip[4] = {0, };
static uint8_t fwup_peer_set = SEGCP_DISABLE;       // Disabled: Requested by the serial command, the first peer is accepted
static uint8_t fwup_session_active = SEGCP_DISABLE;
static uint32_t fwup_recv_size = 0;

static uint32_t fwup_req_size = 0;                  // Requested size, DevConfig is updated only when the update is completed
static uint32_t fwup_first_word = 0;
static volatile uint8_t fwup_in_progress = SEGCP_DISABLE;

// The request is rejected while an update is in progress, the size must not be changed during the reception
int set_fwup_request(uint32_t size, const uint8_t * peer_ip) {
    int ret = -1;

    taskENTER_CRITICAL();
    if (fwup_in_progress == SEGCP_DISABLE) {
        fwup_req_size = size;
        if (peer_ip != NULL) {
            memcpy(fwup_peer_ip, peer_ip, sizeof(fwup_peer_ip));
            fwup_peer_set = SEGCP_ENABLE;
        } else {
            memset(fwup_peer_ip, 0x00, sizeof(fwup_peer_ip));
            fwup_peer_set = SEGCP_DISABLE;
        }
        ret = 0;
    }
    taskEXIT_CRITICAL();

    return ret;
}

static void init_fwup_session(void) {
    fwup_session_active = SEGCP_DISABLE;
    fwup_recv_size = 0;
}

// Start the update of bank 1: The size and the flag of the previous image are not valid any more
int device_fwup_begin(void) {
    struct __firmware_update *fwupdate = (struct __firmware_update *) & (get_DevConfig_pointer()->firmware_update);
    int ret = 0;

    taskENTER_CRITICAL();
    if (fwup_in_progress == SEGCP_ENABLE) {
        ret = -1;
    } else {
        fwup_in_progress = SEGCP_ENABLE;
    }
    taskEXIT_CRITICAL();

    if (ret == 0) {
        fwupdate->fwup_size = 0;
        fwupdate->fwup_copy_flag = 0;
    }
    return ret;
}

// Clear the size and the flag in the stored DevConfig, the unsaved settings in RAM are not stored.
// The stored flag must not be left when bank 1 is erased, the boot code can't start with it.
static int clear_stored_fwup_info(void) {
    DevConfig *stored = pvPortMalloc(sizeof(DevConfig));
    int ret = FLASH_RET_OK;
    int locked;

    if (stored == NULL) {
        return FLASH_RET_ERR;
    }

    // The settings saved by the other task in the meantime must not be overwritten, shorter than the time of reset_timer
    locked = segcp_lock(pdMS_TO_TICKS(1000));
    read_storage(STORAGE_CONFIG, stored, sizeof(DevConfig));
    if ((stored->config_common.packet_size == sizeof(DevConfig)) &&
            ((stored->firmware_update.fwup_size != 0) || (stored->firmware_update.fwup_copy_flag != 0))) {
        stored->firmware_update.fwup_size = 0;
        stored->firmware_update.fwup_copy_flag = 0;
        ret = write_storage(STORAGE_CONFIG, 0, stored, sizeof(DevConfig));

        read_storage(STORAGE_CONFIG, stored, sizeof(DevConfig));
        if ((stored->firmware_update.fwup_size != 0) || (stored->firmware_update.fwup_copy_flag != 0)) {
            ret = FLASH_RET_ERR;
        }
    }
    if (locked) {
        segcp_unlock();
    }
    vPortFree(stored);

    return ret;
}

// Write a sector of bank 1: The first word of the bank is kept erased, device_bank_check(1) fails until device_fwup_finish()
int device_fwup_write_sector(uint32_t addr, uint8_t * data) {
    if (addr == FLASH_START_ADDR_BANK1_OFFSET) {
        if (clear_stored_fwup_info() != FLASH_RET_OK) {
            return FLASH_RET_ERR;
        }
        memcpy(&fwup_first_word, data, sizeof(fwup_first_word));
        memset(data, 0xFF, sizeof(fwup_first_word));
    }
    return write_flash(addr, data, FLASH_SECTOR_SIZE);
}

// The whole image was written: Validate bank 1 and set the bank copy flag
int device_fwup_finish(uint32_t size) {
    struct __firmware_update *fwupdate = (struct __firmware_update *) & (get_DevConfig_pointer()->firmware_update);

    if ((size < sizeof(fwup_first_word)) || (size > FLASH_APP_BANK_SIZE)) {
        return -1;
    }
    if (write_flash(FLASH_START_ADDR_BANK1_OFFSET, (uint8_t *)&fwup_first_word, sizeof(fwup_first_word)) != FLASH_RET_OK) {
        return -1;
    }
    // A factory reset of the other task clears the pair in the critical section
    taskENTER_CRITICAL();
    fwupdate->fwup_size = size;
    fwupdate->fwup_copy_flag = 1;
    taskEXIT_CRITICAL();

    return 0;
}

void device_fwup_end(void) {
    fwup_in_progress = SEGCP_DISABLE;
}


uint8_t device_bank_update(void) {
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);

    uint8_t ret = DEVICE_FWUP_RET_PROGRESS;
    int32_t recv_len = 0;
    static uint32_t write_fw_len;
    uint32_t f_addr;
    uint32_t remain_len = 0, buf_len = 0;
    uint8_t *temp_buf;
    uint8_t *recv_temp_buf;

    if ((fwup_req_size == 0) || (fwup_req_size > FLASH_APP_BANK_SIZE)) {
        if (serial_common->serial_debug_en)
            PRT_INFO(" > SEGCP:BU_UPDATE:FAILED - Invalid firmware size: %ld bytes (Firmware size must be within %d bytes)\r\n",
                     fwup_req_size,
                     FLASH_APP_BANK_SIZE);

        return DEVICE_FWUP_RET_FAILED;
    }

    if (serial_common->serial_debug_en) {
        PRT_INFO(" > SEGCP:BU_UPDATE:NETWORK - Firmware size: [%ld] bytes\r\n", fwup_req_size);
    }

    write_fw_len = 0;
    f_addr = FLASH_START_ADDR_BANK1_OFFSET;

    temp_buf = pvPortMalloc(FLASH_SECTOR_SIZE);
    recv_temp_buf = pvPortMalloc(FLASH_SECTOR_SIZE);
    if ((temp_buf == NULL) || (recv_temp_buf == NULL)) {
        PRT_ERR(" > SEGCP:BU_UPDATE:FAILED - Memory allocation\r\n");
        vPortFree(temp_buf);
        vPortFree(recv_temp_buf);
        return DEVICE_FWUP_RET_FAILED;
    }
    memset(temp_buf, 0x00, FLASH_SECTOR_SIZE);
    memset(recv_temp_buf, 0x00, FLASH_SECTOR_SIZE);

    if (device_fwup_begin() < 0) {
        PRT_ERR(" > SEGCP:BU_UPDATE:FAILED - Update in progress\r\n");
        vPortFree(temp_buf);
        vPortFree(recv_temp_buf);
        return DEVICE_FWUP_RET_FAILED;
    }

    // DHCP and DNS stop, the exchange in progress on socket 3 ends first (T-0608)
    if (!net_sock3_claim_for_fwup()) {
        PRT_ERR(" > SEGCP:BU_UPDATE:FAILED - Socket 3 in use\r\n");
        device_fwup_end();
        vPortFree(temp_buf);
        vPortFree(recv_temp_buf);
        return DEVICE_FWUP_RET_FAILED;
    }
    close(SOCK_FWUPDATE);
    init_fwup_session();
    xTimerStart(reset_timer, 0);

    do {

#ifdef __USE_WATCHDOG__
        device_wdt_reset();
#endif
        recv_len = get_firmware_from_network(SOCK_FWUPDATE, recv_temp_buf);
        if (recv_len < 0) {
            PRT_ERR(" > SEGCP:BU_UPDATE:FAILED - Session closed\r\n");
            ret = DEVICE_FWUP_RET_FAILED;
            break;
        }
        if (recv_len > 0) {
            xTimerReset(reset_timer, 0);
            if (buf_len + recv_len < FLASH_SECTOR_SIZE) {
                memcpy(temp_buf + buf_len, recv_temp_buf, recv_len);
                buf_len += recv_len;
            } else {
                //printf("f_addr = 0x%x\r\n", f_addr);
                remain_len = (buf_len + recv_len) - FLASH_SECTOR_SIZE;
                memcpy(temp_buf + buf_len, recv_temp_buf, recv_len - remain_len);

                PRT_INFO("Write_addr = 0x%08X\r\n", f_addr);
                if (device_fwup_write_sector(f_addr, (uint8_t *)temp_buf) != FLASH_RET_OK) {
                    ret = DEVICE_FWUP_RET_FAILED;
                    break;
                }
                f_addr += FLASH_SECTOR_SIZE;

                memset(temp_buf, 0xFF, FLASH_SECTOR_SIZE);
                memcpy(temp_buf, recv_temp_buf + (recv_len - remain_len), remain_len);
                buf_len = remain_len;
            }
            write_fw_len += recv_len;
        } else {
            // Q-10 B: Nothing received in this pass (not connected yet, or between two chunks). The SEGCP tasks (50..52)
            // are above SEG_Recv / SEG_U2E / SEG_Timer (40..45) now: wait a tick instead of keeping the core (all of
            // them were time-sliced on level 31 before)
            vTaskDelay(1);
        }
    } while (write_fw_len < fwup_req_size);

    PRT_INFO("write_fw_len = %ld, fwup_size = %ld bytes\r\n", write_fw_len, fwup_req_size);
    if ((ret != DEVICE_FWUP_RET_FAILED) && (write_fw_len == fwup_req_size)) {
        if (buf_len > 0) {
            PRT_INFO("buf_len > 0, Write_addr = 0x%08X\r\n", f_addr);
            delay_ms(10);
            if (device_fwup_write_sector(f_addr, (uint8_t *)temp_buf) != FLASH_RET_OK) {
                ret = DEVICE_FWUP_RET_FAILED;
            }
        }
    } else {
        ret = DEVICE_FWUP_RET_FAILED;
    }

    if ((ret != DEVICE_FWUP_RET_FAILED) && (device_fwup_finish(fwup_req_size) == 0)) {
        PRT_INFO(" > SEGCP:BU_UPDATE:SUCCESS\r\n");

        ret = DEVICE_FWUP_RET_SUCCESS;  // The next update is not allowed until the reboot
    } else {
        ret = DEVICE_FWUP_RET_FAILED;
        close(SOCK_FWUPDATE);
        set_stop_dhcp_flag(0);  // After the last use of socket 3. Success: kept until the reboot
        device_fwup_end();
    }
    fwup_req_size = 0;
    vPortFree(temp_buf);
    vPortFree(recv_temp_buf);
    xTimerStop(reset_timer, 0);
    return ret;
}

// The firmware size and bank 1 have to be valid before the bank copy flag is stored or used
int device_fwup_image_check(void) {
    struct __firmware_update *fwupdate = (struct __firmware_update *) & (get_DevConfig_pointer()->firmware_update);

    if ((fwupdate->fwup_size == 0) || (fwupdate->fwup_size > FLASH_APP_BANK_SIZE)) {
        return -1;
    }
    return device_bank_check(1);
}

int device_bank_copy(void) {
    struct __firmware_update *fwupdate = (struct __firmware_update *) & (get_DevConfig_pointer()->firmware_update);
    struct __serial_common *serial_common = (struct __serial_common *) & (get_DevConfig_pointer()->serial_common);

    uint32_t write_fw_len;
    uint32_t f_addr_src, f_addr_dst;

    if ((fwupdate->fwup_size == 0) || (fwupdate->fwup_size > FLASH_APP_BANK_SIZE)) {
        if (serial_common->serial_debug_en)
            PRT_INFO(" > SEGCP:BU_COPY:FAILED - Invalid firmware size: %ld bytes (Firmware size must be within %d bytes)\r\n",
                     fwupdate->fwup_size,
                     FLASH_APP_BANK_SIZE);
        return -1;
    }

    if (serial_common->serial_debug_en) {
        PRT_INFO(" > SEGCP:BU_COPY:NETWORK - Firmware size: [%ld] bytes\r\n", fwupdate->fwup_size);
    }

    f_addr_src = FLASH_START_ADDR_BANK1;
    f_addr_dst = FLASH_START_ADDR_BANK0_OFFSET;

    // ceil(fwup_size / FLASH_SECTOR_SIZE) sectors
    for (write_fw_len = 0; write_fw_len < fwupdate->fwup_size; write_fw_len += FLASH_SECTOR_SIZE) {
        if (write_flash(f_addr_dst, (uint8_t *)f_addr_src, FLASH_SECTOR_SIZE) != FLASH_RET_OK) {
            return -1;
        }
        f_addr_dst += FLASH_SECTOR_SIZE;
        f_addr_src += FLASH_SECTOR_SIZE;
    }
    PRT_INFO("write_fw_len = %d, fwupdate->fwup_size = %d\r\n", write_fw_len, fwupdate->fwup_size);

    return 0;
}


int device_bank_check(uint8_t bank_num) {
    uint32_t fw_data;

    if (bank_num == 0) {
        fw_data = *(uint32_t *)(FLASH_START_ADDR_BANK0);
    } else if (bank_num == 1) {
        fw_data = *(uint32_t *)(FLASH_START_ADDR_BANK1);
    } else {
        return -1;
    }
    PRT_INFO("fw_data = 0x%08X\r\n", fw_data);

    if ((fw_data == 0xFFFFFFFF) || (fw_data == 0x00000000)) {
        return -1;
    }
    return 0;
}

uint16_t get_any_port(void) {
    if (any_port) {
        if (any_port < 0xffff) {
            any_port++;
        } else {
            any_port = 0;
        }
    }

    if (any_port == 0) {
        any_port = 50001;
    }

    return any_port;
}

int32_t get_firmware_from_network(uint8_t sock, uint8_t * buf) {
    uint8_t len_buf[2] = {0, };
    uint8_t peer_ip[4] = {0, };
    uint16_t len = 0;
    int32_t recv_len = 0;
    uint8_t state = getSn_SR(sock);

    switch (state) {
    case SOCK_INIT:
        //listen(sock);
        break;

    case SOCK_LISTEN:
        break;

    case SOCK_ESTABLISHED:
    case SOCK_CLOSE_WAIT:   // The data received before FIN is still valid
        if (getSn_IR(sock) & Sn_IR_CON) {
            setSn_IR(sock, Sn_IR_CON);
        }

        if (fwup_session_active == SEGCP_DISABLE) {
            getSn_DIPR(sock, peer_ip);
            if ((fwup_peer_set == SEGCP_ENABLE) && memcmp(peer_ip, fwup_peer_ip, sizeof(fwup_peer_ip))) {
#ifdef _FWUP_DEBUG_
                printf(" > SEGCP:UPDATE:REJECTED - %d.%d.%d.%d\r\n", peer_ip[0], peer_ip[1], peer_ip[2], peer_ip[3]);
#endif
                close(sock);    // Not the requester, keep waiting
                return 0;
            }
            if ((state == SOCK_CLOSE_WAIT) && (getSn_RX_RSR(sock) == 0)) {
                close(sock);    // Closed without any data, the session has not been started
                return 0;
            }
            fwup_session_active = SEGCP_ENABLE;
        }

        // DATA_BUF_SIZE
        if ((len = getSn_RX_RSR(sock)) > 0) {
            if (len > DATA_BUF_SIZE) {
                len = DATA_BUF_SIZE;
            }
            if (len > fwup_req_size - fwup_recv_size) {
                len = fwup_req_size - fwup_recv_size;    // remain
            }

            recv_len = recv(sock, buf, len);
            if (recv_len < 0) {
                return -1;
            }
            fwup_recv_size += recv_len;
#ifdef _FWUP_DEBUG_
            printf(" > SEGCP:UPDATE:RECV_LEN - %ld bytes | [%ld] bytes\r\n", recv_len, fwup_recv_size);
#endif
            // Send ACK - receviced length - to configuration tool
            len_buf[0] = (uint8_t)((0xff00 & recv_len) >> 8); // endian-independent code: Datatype translation, byte order regardless
            len_buf[1] = (uint8_t)(0x00ff & recv_len);

            send(sock, len_buf, 2);

            if (fwup_recv_size >= fwup_req_size) {
#ifdef _FWUP_DEBUG_
                printf(" > SEGCP:UPDATE:NETWORK - UPDATE END | [%ld] bytes\r\n", fwup_recv_size);
#endif
                // socket close
                disconnect(sock);
            }
        } else if (state == SOCK_CLOSE_WAIT) {
            return -1;  // The session was closed before the end of the update
        }
        break;

    case SOCK_FIN_WAIT:
    case SOCK_CLOSED:
        if (fwup_session_active == SEGCP_ENABLE) {
            return -1;  // The data of a new session must not be appended to the previous session
        }
        if (socket(sock, Sn_MR_TCP, DEVICE_FWUP_PORT, SF_TCP_NODELAY) == sock) {
            listen(sock);

#ifdef _FWUP_DEBUG_
            printf(" > SEGCP:UPDATE:SOCKOPEN\r\n");
#endif
        }
        break;

    default:
        break;
    }

    return recv_len;
}


void display_Dev_Info_header(void) {
    DevConfig *dev_config = get_DevConfig_pointer();

    printf("\r\n");
    PRT_INFO("%s\r\n", STR_BAR);

    PRT_INFO(" %s \r\n", DEVICE_ID_DEFAULT); //PRT_INFO(" %s \r\n", dev_config->device_common.device_name);
    PRT_INFO(" >> WIZnet Device Server\r\n");

    PRT_INFO(" >> Firmware version: %d.%d.%d %s\r\n", dev_config->device_common.fw_ver[0],
             dev_config->device_common.fw_ver[1],
             dev_config->device_common.fw_ver[2],
             STR_VERSION_STATUS);
    PRT_INFO("%s\r\n", STR_BAR);
}

// Only for Serial 1-channel device
void display_Dev_Info_main(void) {
    uint8_t serial_mode;
    DevConfig *dev_config = get_DevConfig_pointer();

    PRT_INFO(" - System clock: %lu Hz\n", clock_get_hz(clk_sys));
    PRT_INFO(" - Peri clock: %lu Hz\n", clock_get_hz(clk_peri));
    PRT_INFO(" - Device type: %s\r\n", dev_config->device_common.device_name);
    PRT_INFO(" - Device name: %s\r\n", dev_config->device_option.device_alias);
    PRT_INFO(" - Device group: %s\r\n", dev_config->device_option.device_group);

    PRT_INFO(" - Device mode: %s\r\n", str_working[dev_config->network_connection.working_mode]);

    PRT_INFO(" - Serial %s mode\r\n", (uart_if_table[dev_config->serial_option.uart_interface]));
    PRT_INFO(" - Network settings: \r\n");
    PRT_INFO("\t- Obtaining IP settings: [%s]\r\n", (dev_config->network_option.dhcp_use == 1) ? "Automatic - DHCP" : "Static");
    PRT_INFO("\t- TCP/UDP ports\r\n");
    PRT_INFO("\t   + S2E data port: [%d]\r\n", dev_config->network_connection.local_port);
    PRT_INFO("\t   + TCP/UDP setting port: [%d]\r\n", DEVICE_SEGCP_PORT);
    PRT_INFO("\t   + Firmware update port: [%d]\r\n", DEVICE_FWUP_PORT);
    PRT_INFO("\t- TCP Retransmission retry: [%d]\r\n", getRCR());

    PRT_INFO(" - Search ID code: \r\n");
    PRT_INFO("\t- %s\r\n", (dev_config->config_common.pw_search[0] != 0) ? STR_ENABLED : STR_DISABLED);

    PRT_INFO(" - Ethernet connection password: \r\n");
    PRT_INFO("\t- %s %s\r\n", (dev_config->tcp_option.pw_connect_en == 1) ? "Enabled" : "Disabled", "(TCP server / mixed mode only)");

    PRT_INFO(" - Connection timer settings: \r\n");
    PRT_INFO("\t- Inactivity timer: ");
    if (dev_config->tcp_option.inactivity) {
        PRT_INFO("[%d] (sec)\r\n", dev_config->tcp_option.inactivity);
    } else {
        PRT_INFO("%s\r\n", STR_DISABLED);
    }
    PRT_INFO("\t- Reconnect interval: ");
    if (dev_config->tcp_option.reconnection) {
        PRT_INFO("[%d] (msec)\r\n", dev_config->tcp_option.reconnection);
    } else {
        PRT_INFO("%s\r\n", STR_DISABLED);
    }

    if (dev_config->serial_option.uart_interface != SPI_IF_SLAVE) {
        PRT_INFO(" - Serial settings: \r\n");

        //todo:
        PRT_INFO("\t- Communication Protocol: ");
        serial_mode = get_serial_communation_protocol();
        if (serial_mode) {
            PRT_INFO("[%s]\r\n", (serial_mode == SEG_SERIAL_MODBUS_RTU) ? STR_MODBUS_RTU : STR_MODBUS_ASCII);
        } else {
            PRT_INFO("[%s]\r\n", STR_DISABLED);
        }

        PRT_INFO("\t- Data %s port:\r\n", STR_UART);
        PRT_INFO("\t   + UART IF: [%s]\r\n", uart_if_table[dev_config->serial_option.uart_interface]);
        printf("\t   + %ld-", baud_table[dev_config->serial_option.baud_rate]);
        printf("%d-", word_len_table[dev_config->serial_option.data_bits]);
        printf("%s-", parity_table[dev_config->serial_option.parity]);
        printf("%d / ", stop_bit_table[dev_config->serial_option.stop_bits]);
        if (dev_config->serial_option.uart_interface == UART_IF_RS232_TTL) {
            printf("Flow control: %s", flow_ctrl_table[dev_config->serial_option.flow_control]);
        } else if ((dev_config->serial_option.uart_interface == UART_IF_RS422) || (dev_config->serial_option.uart_interface == UART_IF_RS485)) {
            if ((dev_config->serial_option.flow_control == flow_rtsonly) || (dev_config->serial_option.flow_control == flow_reverserts)) {
                printf("Flow control: %s", flow_ctrl_table[dev_config->serial_option.flow_control]);
            } else {
                printf("Flow control: %s", flow_ctrl_table[0]); // RS-422/485; flow control - NONE only
            }
        }
        PRT_INFO("\r\n");

        PRT_INFO(" - Serial data packing options:\r\n");
        PRT_INFO("\t- Time: ");
        if (dev_config->serial_data_packing.packing_time) {
            PRT_INFO("[%d] (msec)\r\n", dev_config->serial_data_packing.packing_time);
        } else {
            PRT_INFO("%s\r\n", STR_DISABLED);
        }
        PRT_INFO("\t- Size: ");
        if (dev_config->serial_data_packing.packing_size) {
            PRT_INFO("[%d] (bytes)\r\n", dev_config->serial_data_packing.packing_size);
        } else {
            PRT_INFO("%s\r\n", STR_DISABLED);
        }
        PRT_INFO("\t- Char: ");
        if (dev_config->serial_data_packing.packing_delimiter_length == 1) {
            PRT_INFO("[%.2X] (hex only)\r\n", dev_config->serial_data_packing.packing_delimiter[0]);
        } else {
            PRT_INFO("%s\r\n", STR_DISABLED);
        }

        PRT_INFO(" - Serial command mode switch code:\r\n");
        PRT_INFO("\t- %s\r\n", (dev_config->serial_command.serial_command == 1) ? STR_ENABLED : STR_DISABLED);
        PRT_INFO("\t- [%.2X][%.2X][%.2X] (Hex only)\r\n",
                 dev_config->serial_command.serial_trigger[0],
                 dev_config->serial_command.serial_trigger[1],
                 dev_config->serial_command.serial_trigger[2]);
    }
    PRT_INFO("\t- Debug %s port:\r\n", STR_UART);
    PRT_INFO("\t   + %s / %s %s\r\n", "921600-8-N-1", "NONE", "(fixed)");


#ifdef __USE_USERS_GPIO__ // not used
    PRT_INFO(" - Hardware information: User I/O pins\r\n");
    PRT_INFO("\t- UserIO A: [%s] - %s / %s\r\n", "%s", USER_IO_TYPE_STR[get_user_io_type(USER_IO_SEL[0])], USER_IO_DIR_STR[get_user_io_direction(USER_IO_SEL[0])], USER_IO_PIN_STR[0]);
    PRT_INFO("\t- UserIO B: [%s] - %s / %s\r\n", "%s", USER_IO_TYPE_STR[get_user_io_type(USER_IO_SEL[1])], USER_IO_DIR_STR[get_user_io_direction(USER_IO_SEL[1])], USER_IO_PIN_STR[1]);
#endif

    PRT_INFO("%s\r\n", STR_BAR);
}


void display_Dev_Info_dhcp(void) {
    DevConfig *dev_config = get_DevConfig_pointer();

    if (dev_config->network_option.dhcp_use) {
        if (flag_process_dhcp_success == ON) {
            PRT_INFO(" # DHCP IP Leased time : %ld seconds\r\n", getDHCPLeasetime());
        } else {
            PRT_INFO(" # DHCP Failed\r\n");
        }
    }
}


void display_Dev_Info_dns(void) {
    DevConfig *dev_config = get_DevConfig_pointer();

    if (dev_config->network_connection.dns_use) {
        if (flag_process_dns_success == ON) {
            PRT_INFO(" # DNS: %s => %d.%d.%d.%d : %d\r\n", dev_config->network_connection.dns_domain_name,
                     dev_config->network_connection.remote_ip[0],
                     dev_config->network_connection.remote_ip[1],
                     dev_config->network_connection.remote_ip[2],
                     dev_config->network_connection.remote_ip[3],
                     dev_config->network_connection.remote_port);
        } else {
            PRT_INFO(" # DNS Failed\r\n");
        }
    }
}

#ifdef __USE_WATCHDOG__
void wdt_reset(void) {
    //Reload the Watchdog time counter
    //__HAL_IWDG_RELOAD_COUNTER(&hiwdg);
}
#endif

