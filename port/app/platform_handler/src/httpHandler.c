
#include <stdio.h>
#include <string.h>
#include "common.h"
#include "ConfigData.h"
#include "storageHandler.h"
#include "deviceHandler.h"
#include "segcp.h"
#include "seg.h"
#include "uartHandler.h"
#include "netHandler.h"
#include "flashHandler.h"

#include "httpParser.h"
#include "httpHandler.h"
#include "Web_page.h"
#include "socket.h"
#include "httpServer.h"

extern xSemaphoreHandle net_http_webserver_sem;
extern uint8_t *pHTTP_RX;
extern uint8_t *pHTTP_TX;

#define HTTP_UPLOAD_GAP_TIMEOUT_MS  5000    // msec, waiting time for the next data of the firmware file
#define HTTP_UPLOAD_TIMEOUT_MS      120000  // msec, total time to receive the firmware file

// The HTTP task has its own buffers: The request in progress must not be overwritten by the SEGCP tasks
static uint8_t http_tx_buf[HTTP_BUF_SIZE] __attribute__((aligned(4)));
static uint8_t http_rx_buf[HTTP_BUF_SIZE + 1] __attribute__((aligned(4)));

/**
    @brief Convert the string to the JSON string. The characters of HTML are converted too.
    @return 0: success, -1: the output buffer is too small
*/
static int json_escape(const char * src, size_t src_size, char * dst, size_t dst_size) {
    size_t i;
    size_t n = 0;
    size_t size;
    uint8_t ch;

    for (i = 0; (i < src_size) && (src[i] != 0); i++) {
        ch = (uint8_t)src[i];
        if ((ch == '"') || (ch == '\\')) {
            size = snprintf(dst + n, dst_size - n, "\\%c", ch);
        } else if ((ch < 0x20) || (ch == 0x7F) || (ch == '<') || (ch == '>') || (ch == '&') || (ch == '\'')) {
            size = snprintf(dst + n, dst_size - n, "\\u%04x", ch);
        } else {
            size = snprintf(dst + n, dst_size - n, "%c", ch);
        }
        if (size >= dst_size - n) {
            return -1;
        }
        n += size;
    }
    dst[n] = 0;
    return 0;
}

void make_json_devinfo(uint8_t * buf, uint16_t * len) {
    DevConfig *dev_config = get_DevConfig_pointer();
    char dev_name[DEVICE_NAME_SIZE * 6 + 1];
    int json_len;
    uint8_t uart_sel = 0;
    uint8_t baudrate_index[2] = {0, };
    uint8_t databit_index[2] = {0, };
    uint8_t stopbit_index[2] = {0, };

    // for UART0 / UART1, uart_sel = 0 or 1
    if (uart_sel > 1) {
        uart_sel = 0;
    }

    baudrate_index[uart_sel] = dev_config->serial_option.baud_rate;
    databit_index[uart_sel] = dev_config->serial_option.data_bits;
    stopbit_index[uart_sel] = dev_config->serial_option.stop_bits;


    if (json_escape((const char *)dev_config->device_common.device_name, sizeof(dev_config->device_common.device_name), dev_name, sizeof(dev_name)) < 0) {
        dev_name[0] = 0;
    }

    json_len = snprintf((char *)buf, HTTP_BUF_SIZE, "DevinfoCallback({\"fwver\":\"%d.%d.%d_%s\","\
                        "\"devname\":\"%s\","\
                        "\"pcode\":\"%d-%d-%d\","\
                        "\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\","\
                        "\"ip\":\"%d.%d.%d.%d\","\
                        "\"gw\":\"%d.%d.%d.%d\","\
                        "\"sub\":\"%d.%d.%d.%d\","\
                        "\"dns\":\"%d.%d.%d.%d\","\
                        "\"dhcp\":\"%d\","\
                        "\"opmode\":\"%d\","\
                        "\"lport\":\"%d\","\
                        "\"rip\":\"%d.%d.%d.%d\","\
                        "\"rport\":\"%d\","\
                        "\"modbus\":\"%d\","\
                        "\"uart\":\"%d\","\
                        "\"baud\":\"%d\","\
                        "\"databit\":\"%d\","\
                        "\"parity\":\"%d\","\
                        "\"stopbit\":\"%d\","\
                        "\"flow\":\"%d\""\
                        "});",
                        dev_config->device_common.fw_ver[0], dev_config->device_common.fw_ver[1], dev_config->device_common.fw_ver[2], STR_VERSION_STATUS,
                        dev_name,
                        dev_config->device_common.device_type[0], dev_config->device_common.device_type[1], dev_config->device_common.device_type[2],
                        dev_config->network_common.mac[0], dev_config->network_common.mac[1], dev_config->network_common.mac[2], dev_config->network_common.mac[3], dev_config->network_common.mac[4], dev_config->network_common.mac[5],
                        dev_config->network_common.local_ip[0], dev_config->network_common.local_ip[1], dev_config->network_common.local_ip[2], dev_config->network_common.local_ip[3],
                        dev_config->network_common.gateway[0], dev_config->network_common.gateway[1], dev_config->network_common.gateway[2], dev_config->network_common.gateway[3],
                        dev_config->network_common.subnet[0], dev_config->network_common.subnet[1], dev_config->network_common.subnet[2], dev_config->network_common.subnet[3],
                        dev_config->network_option.dns_server_ip[0], dev_config->network_option.dns_server_ip[1], dev_config->network_option.dns_server_ip[2], dev_config->network_option.dns_server_ip[3],
                        dev_config->network_option.dhcp_use,
                        dev_config->network_connection.working_mode,
                        dev_config->network_connection.local_port,
                        dev_config->network_connection.remote_ip[0], dev_config->network_connection.remote_ip[1], dev_config->network_connection.remote_ip[2], dev_config->network_connection.remote_ip[3],
                        dev_config->network_connection.remote_port,
                        dev_config->serial_option.protocol,
                        uart_sel,
                        baudrate_index[uart_sel],
                        databit_index[uart_sel],
                        dev_config->serial_option.parity,
                        stopbit_index[uart_sel],
                        dev_config->serial_option.flow_control
                       );
    *len = ((json_len < 0) || (json_len >= HTTP_BUF_SIZE)) ? 0 : (uint16_t)json_len;
}

// Get the parameter value, invalid is set when the value doesn't fit the buffer
static uint8_t get_devinfo_param(st_http_request * p_http_request, const char * name, char * param, uint16_t param_size, uint8_t * invalid) {
    int ret = get_http_param_value(p_http_request, name, param, param_size);

    if (ret == HTTP_PARAM_INVALID) {
        *invalid = 1;
    }
    return (ret == HTTP_PARAM_OK);
}

// Get the IP address parameter, the configuration data is updated only by set_devinfo()
static uint8_t get_devinfo_ip(st_http_request * p_http_request, const char * name, char * param, uint16_t param_size, uint8_t * ip, uint8_t * invalid) {
    if (!get_devinfo_param(p_http_request, name, param, param_size, invalid)) {
        return 0;
    }
    if (inet_addr_((uint8_t *)param, ip) < 0) {
        *invalid = 1;
        return 0;
    }
    return 1;
}

// Get the number parameter: digits only, the empty value is 0
static uint8_t get_devinfo_num(st_http_request * p_http_request, const char * name, char * param, uint16_t param_size, uint32_t max, uint32_t * value, uint8_t * invalid) {
    const char * ptr = param;
    uint32_t num = 0;

    if (!get_devinfo_param(p_http_request, name, param, param_size, invalid)) {
        return 0;
    }
    while ((*ptr >= '0') && (*ptr <= '9') && (num <= 0xFFFF)) {
        num = num * 10 + (*ptr++ - '0');
    }
    while (*ptr == ' ') {
        ptr++;
    }
    if ((*ptr != 0) || (num > max)) {
        *invalid = 1;
        return 0;
    }
    *value = num;
    return 1;
}

// Apply the parameters to the copy of the configuration data, return 0 when a parameter is not valid
static uint8_t parse_devinfo(st_http_request * p_http_request, DevConfig * config, uint8_t * changed) {
    uint8_t invalid = 0;
    uint16_t stored_port = config->network_connection.local_port;
    uint16_t local_port;
    uint32_t num;
    size_t str_size;
    char param[256];

    *changed = 0;

    if (get_devinfo_param(p_http_request, "devname", param, sizeof(param), &invalid)) {
        if ((str_size = strlen(param)) > (DEVICE_NAME_SIZE - 1)) {
            str_size = DEVICE_NAME_SIZE - 1;    // exception handling
        }
        memset(config->device_common.device_name, 0x00, DEVICE_NAME_SIZE);
        memcpy(config->device_common.device_name, param, str_size);
        *changed = 1;
    }

    if (get_devinfo_param(p_http_request, "dhcp", param, sizeof(param), &invalid)) {
        if (strstr(param, "1") != NULL) {
            config->network_option.dhcp_use = 1;    // DHCP mode
        } else {
            config->network_option.dhcp_use = 0;    // Static mode
        }
        *changed = 1;
    }

    if (config->network_option.dhcp_use == 0) { // Static mode
        *changed |= get_devinfo_ip(p_http_request, "ip", param, sizeof(param), config->network_common.local_ip, &invalid);
        *changed |= get_devinfo_ip(p_http_request, "gw", param, sizeof(param), config->network_common.gateway, &invalid);
        *changed |= get_devinfo_ip(p_http_request, "sub", param, sizeof(param), config->network_common.subnet, &invalid);
        *changed |= get_devinfo_ip(p_http_request, "dns", param, sizeof(param), config->network_option.dns_server_ip, &invalid);
    }

    if (get_devinfo_num(p_http_request, "opmode", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->network_connection.working_mode = (uint8_t)num;
#ifndef __USE_S2E_OVER_TLS__
        if (num == SSL_TCP_CLIENT_MODE || num == MQTTS_CLIENT_MODE) {
            config->network_connection.working_mode = TCP_SERVER_MODE;
        }
#endif
    }

    if (get_devinfo_num(p_http_request, "lport", param, sizeof(param), 0xFFFF, &num, &invalid)) {
        config->network_connection.local_port = (uint16_t)num;
        *changed = 1;
    }

    if (config->network_connection.working_mode != TCP_SERVER_MODE) {
        *changed |= get_devinfo_ip(p_http_request, "rip", param, sizeof(param), config->network_connection.remote_ip, &invalid);
        if (get_devinfo_num(p_http_request, "rport", param, sizeof(param), 0xFFFF, &num, &invalid)) {
            config->network_connection.remote_port = (uint16_t)num;
            *changed = 1;
        }
    }

    if (get_devinfo_num(p_http_request, "modbus", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->serial_option.protocol = (uint8_t)num;
        *changed = 1;
    }
    if (get_devinfo_num(p_http_request, "baud", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->serial_option.baud_rate = (uint8_t)num;
        *changed = 1;
    }
    if (get_devinfo_num(p_http_request, "databit", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->serial_option.data_bits = (uint8_t)num;
        *changed = 1;
    }
    if (get_devinfo_num(p_http_request, "parity", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->serial_option.parity = (uint8_t)num;
        *changed = 1;
    }
    if (get_devinfo_num(p_http_request, "stopbit", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->serial_option.stop_bits = (uint8_t)num;
        *changed = 1;
    }
    if (get_devinfo_num(p_http_request, "flow", param, sizeof(param), 0xFF, &num, &invalid)) {
        config->serial_option.flow_control = (uint8_t)num;
        *changed = 1;
    }

    // The local port which is not changed by this request is not checked
    local_port = config->network_connection.local_port;
    if (local_port == stored_port) {
        config->network_connection.local_port = 1;
    }
    if (!devconfig_validate_ranges(config)) {
        invalid = 1;
    }
    config->network_connection.local_port = local_port;

    return invalid ? 0 : 1;
}

uint8_t set_devinfo(st_http_request * p_http_request) {
    DevConfig *dev_config = get_DevConfig_pointer();
    DevConfig *config;
    uint8_t changed = 0;
    uint8_t ret = HTTP_BAD_REQUEST;

    // The body has to be received completely
    if (!p_http_request->has_content_len || (p_http_request->uri_body_len != p_http_request->content_len)) {
        return HTTP_BAD_REQUEST;
    }

    config = pvPortMalloc(sizeof(DevConfig));
    if (config == NULL) {
        return HTTP_BAD_REQUEST;
    }

    // Every parameter is checked before the configuration data is updated
    if (segcp_lock(pdMS_TO_TICKS(SEGCP_LOCK_TIMEOUT_MS))) {
        memcpy(config, dev_config, sizeof(DevConfig));
        if (parse_devinfo(p_http_request, config, &changed)) {
            // Only the fields of this request: The other fields can be changed by the other tasks in the meantime
            memcpy(dev_config->device_common.device_name, config->device_common.device_name, sizeof(config->device_common.device_name));
            dev_config->network_option.dhcp_use = config->network_option.dhcp_use;
            if (config->network_option.dhcp_use == 0) {
                memcpy(dev_config->network_common.local_ip, config->network_common.local_ip, sizeof(config->network_common.local_ip));
                memcpy(dev_config->network_common.gateway, config->network_common.gateway, sizeof(config->network_common.gateway));
                memcpy(dev_config->network_common.subnet, config->network_common.subnet, sizeof(config->network_common.subnet));
                memcpy(dev_config->network_option.dns_server_ip, config->network_option.dns_server_ip, sizeof(config->network_option.dns_server_ip));
            }
            dev_config->network_connection.local_port = config->network_connection.local_port;
            memcpy(dev_config->network_connection.remote_ip, config->network_connection.remote_ip, sizeof(config->network_connection.remote_ip));
            dev_config->network_connection.remote_port = config->network_connection.remote_port;
            if (dev_config->network_connection.working_mode != config->network_connection.working_mode) {
                request_working_mode(config->network_connection.working_mode);
            }
            dev_config->serial_option.protocol = config->serial_option.protocol;
            dev_config->serial_option.baud_rate = config->serial_option.baud_rate;
            dev_config->serial_option.data_bits = config->serial_option.data_bits;
            dev_config->serial_option.parity = config->serial_option.parity;
            dev_config->serial_option.stop_bits = config->serial_option.stop_bits;
            dev_config->serial_option.flow_control = config->serial_option.flow_control;

            ret = changed;
            if (changed && (save_DevConfig_to_storage() < 0)) {
                // F-09 #16: The stored settings are the old ones, the reboot of the answer would lose the change. The
                // failure is answered (400, no reboot), as a failed SEGCP save the RAM copy keeps the new values.
                PRT_ERR(" > HTTP:SET_DEVINFO:SAVE_FAILED\r\n");
                ret = HTTP_BAD_REQUEST;
            }
        }
        segcp_unlock();
    }
    vPortFree(config);

    return ret;
}


uint8_t set_devreset(uint8_t * uri) {
    uint8_t ret = 0;

    ret = 1;
    return ret;
}

uint8_t set_devfacreset(uint8_t * uri) {
    uint8_t ret = 0;
    int locked = segcp_lock(pdMS_TO_TICKS(SEGCP_LOCK_TIMEOUT_MS));  // The factory reset is not given up when it can't be locked

    if (device_set_factory_default() != FLASH_RET_OK) {
        PRT_ERR(" > HTTP:FACTORY_RESET:FAILED\r\n");     // The response is not changed
    }
    if (locked) {
        segcp_unlock();
    }

    ret = 1;
    return ret;
}

// Reception of the firmware file
typedef struct {
    uint8_t *sector;        // Buffer of one flash sector
    uint32_t sector_len;    // Length of the data in the buffer
    uint32_t addr;          // Flash address of the buffer
    uint32_t total;         // Length of the file received so far
} fw_upload_t;

static int fw_upload_flush(fw_upload_t * upload) {
    if (upload->sector_len == 0) {
        return 0;
    }
    if ((upload->addr + FLASH_SECTOR_SIZE) > (FLASH_START_ADDR_BANK1_OFFSET + FLASH_APP_BANK_SIZE)) {
        return -1;
    }
    if (device_fwup_write_sector(upload->addr, upload->sector) != FLASH_RET_OK) {
        return -1;
    }
    upload->addr += FLASH_SECTOR_SIZE;
    upload->sector_len = 0;
    memset(upload->sector, 0xFF, FLASH_SECTOR_SIZE);
    return 0;
}

static int fw_upload_write(fw_upload_t * upload, const uint8_t * data, uint32_t len) {
    uint32_t size;

    if (len > FLASH_APP_BANK_SIZE - upload->total) {
        return -1;
    }
    upload->total += len;
    while (len > 0) {
        size = MIN(len, FLASH_SECTOR_SIZE - upload->sector_len);
        memcpy(upload->sector + upload->sector_len, data, size);
        upload->sector_len += size;
        data += size;
        len -= size;
        if ((upload->sector_len == FLASH_SECTOR_SIZE) && (fw_upload_flush(upload) < 0)) {
            return -1;
        }
    }
    return 0;
}

// Get the boundary of the multipart request from the header, return the length of the boundary
static uint8_t get_upload_boundary(st_http_request * p_http_request, char * boundary, size_t boundary_size) {
    const char * header = (const char *)p_http_request->URI;
    const char * header_end = header + p_http_request->uri_header_len;
    const char * ptr = strstr(header, "boundary=");
    size_t len = 0;

    if ((ptr == NULL) || (ptr >= header_end)) {
        return 0;
    }
    ptr += strlen("boundary=");
    if (*ptr == '"') {
        ptr++;
    }
    while ((ptr + len < header_end) && (ptr[len] > ' ') && (ptr[len] != '"') && (ptr[len] != ';')) {
        len++;
    }
    if ((len == 0) || (len >= boundary_size)) {
        return 0;
    }
    memcpy(boundary, ptr, len);
    boundary[len] = 0;
    return (uint8_t)len;
}

/**
    @brief Receive the file until the end of the request, the end mark is "\r\n--boundary--" with or without CR LF.
    @param have The length of the data at the head of pHTTP_RX, it is the start of the file
    @param remain The length of the request which is not received yet
    @return 0: success, -1: failed
*/
static int receive_fw_upload(uint8_t sock, fw_upload_t * upload, uint32_t have, uint32_t remain, const char * boundary, uint8_t boundary_len) {
    const uint32_t mark_len = boundary_len + 8;     // CR LF -- boundary -- CR LF
    TickType_t start = xTaskGetTickCount();
    TickType_t last = start;
    uint32_t size;
    uint16_t len;
    int32_t rlen;
    uint8_t * mark;

    while (1) {
        // The last bytes may be the end mark, they are kept until the next data is received
        if (have > mark_len) {
            size = have - mark_len;
            if (fw_upload_write(upload, pHTTP_RX, size) < 0) {
                return -1;
            }
            memmove(pHTTP_RX, pHTTP_RX + size, mark_len);
            have = mark_len;
        }
        if (remain == 0) {
            break;
        }

        if ((len = getSn_RX_RSR(sock)) > 0) {
            device_wdt_reset();
            size = MIN(remain, HTTP_BUF_SIZE - have);
            if (len > size) {
                len = (uint16_t)size;
            }
            rlen = recv(sock, pHTTP_RX + have, len);
            if (rlen < 0) {
                return -1;
            }
            have += (uint32_t)rlen;
            remain -= (uint32_t)rlen;
            last = xTaskGetTickCount();
        } else if ((getSn_SR(sock) != SOCK_ESTABLISHED) && (getSn_RX_RSR(sock) == 0)) {
            return -1;      // The connection was closed before the end of the file
        } else {
            vTaskDelay(1);
        }

        if (((xTaskGetTickCount() - last) > pdMS_TO_TICKS(HTTP_UPLOAD_GAP_TIMEOUT_MS)) ||
                ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(HTTP_UPLOAD_TIMEOUT_MS))) {
            return -1;
        }
    }

    // Check the end mark, the last CR LF can be omitted
    size = mark_len;
    if ((have >= 2) && memcmp(pHTTP_RX + have - 2, "\r\n", 2)) {
        size -= 2;
    }
    if (have < size) {
        return -1;
    }
    mark = pHTTP_RX + have - size;
    if (memcmp(mark, "\r\n--", 4) || memcmp(mark + 4, boundary, boundary_len) || memcmp(mark + 4 + boundary_len, "--", 2)) {
        return -1;
    }
    return fw_upload_write(upload, pHTTP_RX, have - size);
}

uint8_t update_module_firmware(st_http_request * p_http_request, uint8_t *buf) {
    uint8_t ret = 0;
    uint8_t sock = p_http_request->socket;
    uint8_t *content, *body;
    uint32_t have, remain;
    char boundary[128];
    uint8_t boundary_len;
    fw_upload_t upload;
    int locked;
    struct __firmware_update *fwupdate = (struct __firmware_update *) & (get_DevConfig_pointer()->firmware_update);

    boundary_len = get_upload_boundary(p_http_request, boundary, sizeof(boundary));
    if ((boundary_len == 0) || !p_http_request->has_content_len) {
        return 0;
    }
    PRT_HTTP("boundary = %s, boundary_len = %d\r\n", boundary, boundary_len);

    // The header of the file part has to be in the first data
    content = pHTTP_RX + p_http_request->header_len + 4;
    body = (uint8_t *)strstr((char *)content, "\r\n\r\n");
    if (body == NULL) {
        return 0;
    }
    body += 4;

    // The first data may be longer than the content, the rest of it is not used
    have = (uint32_t)(pHTTP_RX + p_http_request->recv_len - content);
    if (have > p_http_request->content_len) {
        have = p_http_request->content_len;
    }
    remain = p_http_request->content_len - have;
    if (body > content + have) {
        return 0;
    }
    have -= (uint32_t)(body - content);
    // Too big: Rejected before bank 1 is changed. This check allows the end mark (boundary_len + 8 bytes), so a file
    // up to 2 bytes longer than the bank (end mark without the last CR LF) passes here: It is rejected by
    // fw_upload_write() after up to 128 sectors of bank 1 were written, the copy flag is not set in that case.
    if ((have + remain) > (uint32_t)(FLASH_APP_BANK_SIZE + boundary_len + 8)) {
        return 0;
    }

    upload.sector = pvPortMalloc(FLASH_SECTOR_SIZE);
    if (upload.sector == NULL) {
        return 0;
    }
    memset(upload.sector, 0xFF, FLASH_SECTOR_SIZE);
    upload.sector_len = 0;
    upload.addr = FLASH_START_ADDR_BANK1_OFFSET;
    upload.total = 0;

    if (device_fwup_begin() < 0) {
        vPortFree(upload.sector);
        return 0;
    }

    memmove(pHTTP_RX, body, have);
    if ((receive_fw_upload(sock, &upload, have, remain, boundary, boundary_len) == 0) && (fw_upload_flush(&upload) == 0)) {
        // The image is valid, it must not be given up when it can't be locked. The lock is held from setting the copy
        // flag (device_fwup_finish) until it is stored or cleared: A save of the settings by another task meanwhile would
        // store the flag of an update which is answered as failed.
        locked = segcp_lock(pdMS_TO_TICKS(SEGCP_LOCK_TIMEOUT_MS));
        if (device_fwup_finish(upload.total) == 0) {
            PRT_HTTP("Download Finished fwup_size = %ld\r\n", upload.total);
            if (save_DevConfig_to_storage() >= 0) {
                ret = 1;
            } else {
                // The stored copy flag is still cleared: The boot code would keep the old firmware after the reboot.
                // The failure is answered without the reboot, a later save of the settings must not store the flag.
                PRT_ERR(" > HTTP:FW_UPDATE:SAVE_FAILED\r\n");
                taskENTER_CRITICAL();
                fwupdate->fwup_size = 0;
                fwupdate->fwup_copy_flag = 0;
                taskEXIT_CRITICAL();
            }
        }
        if (locked) {
            segcp_unlock();
        }
        if (ret == 0) {
            device_fwup_end();
        }
    } else {
        device_fwup_end();
    }
    vPortFree(upload.sector);

    return ret;
}


void http_webserver_task(void *argument)  {
    const uint8_t socknumlist[MAX_HTTPSOCK] = {SOCK_HTTPSERVER_1, SOCK_HTTPSERVER_2, SOCK_HTTPSERVER_3, SOCK_HTTPSERVER_4};
    uint8_t i;

    httpServer_init(http_tx_buf, http_rx_buf, MAX_HTTPSOCK, socknumlist);
    reg_httpServer_cbfunc(device_raw_reboot, NULL);
    reg_httpServer_webContent("index.html", _acWeb_page);

    while (1) {

        if (get_net_status() == NET_LINK_DISCONNECTED) {
            PRT_SEGCP("get_net_status() != NET_LINK_DISCONNECTED\r\n");
            xSemaphoreTake(net_http_webserver_sem, portMAX_DELAY);
            PRT_SEGCP("xSemaphoreTake(net_http_webserver_sem, portMAX_DELAY)\r\n");
        }
        for (i = 0; i < MAX_HTTPSOCK; i++) {
            httpServer_run(i);
        }
        vTaskDelay(200);
    }
}



