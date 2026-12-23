/*
    ConfigData.c
*/

#include <stdio.h>
#include <string.h>
#include "port_common.h"
#include "WIZnet_board.h"
#include "ConfigData.h"

#include "timerHandler.h"
#include "flashHandler.h"
#include "storageHandler.h"
#include "deviceHandler.h"
#include "gpioHandler.h"
#include "uartHandler.h"

#include "wizchip_conf.h"

#include "seg.h"
#include "segcp.h"

#include "mbedtls/ssl.h"

#define SSL_RECV_TIMEOUT_MAX    60000   // SSL_RECV_MAX_TIMEOUT

static DevConfig dev_config;
uint8_t mac[] = {MAC_OUI0, MAC_OUI1, MAC_OUI2, 0xAA, 0xBB, 0xCC};
extern volatile uint16_t modeswitch_gap_time;

DevConfig* get_DevConfig_pointer(void) {
    return &dev_config;
}

void set_DevConfig_to_factory_value(void) {

    dev_config.device_common.fw_ver[0] = MAJOR_VER;
    dev_config.device_common.fw_ver[1] = MINOR_VER;
    dev_config.device_common.fw_ver[2] = MAINTENANCE_VER;

    /* Product code */
    // WIZ550S2E  : 000
    // WIZ550web  : 120
    // W7500S2E   : 010 (temporary)
    // WIZ2000-MB : 201
    // WIZ510SSL : 301
    // WIZ5XXSR-RP : 401
    // W55RP20-S2E : 411
    // W232N       : 421
    // IP20        : 431

    dev_config.device_common.device_type[0] = 0x04;
#if (DEVICE_BOARD_NAME == WIZ5XXSR_RP)
    dev_config.device_common.device_type[1] = 0x00;
#elif (DEVICE_BOARD_NAME == W55RP20_S2E)
    dev_config.device_common.device_type[1] = 0x01;
#elif (DEVICE_BOARD_NAME == W232N)
    dev_config.device_common.device_type[1] = 0x02;
#elif (DEVICE_BOARD_NAME == IP20)
    dev_config.device_common.device_type[1] = 0x03;
#elif (DEVICE_BOARD_NAME == PLATYPUS_S2E)
    dev_config.device_common.device_type[1] = 0x04;
#endif
    dev_config.device_common.device_type[2] = 0x01;

    memset(dev_config.device_common.device_name, 0x00, sizeof(DEVICE_ID_DEFAULT));
    memcpy(dev_config.device_common.device_name, DEVICE_ID_DEFAULT, sizeof(DEVICE_ID_DEFAULT));

    dev_config.device_common.device_mode = DEVICE_APP_MODE;    // Reserved field for App / Boot identification

    dev_config.config_common.app_protocol = 0;      // Reserved field for device support protocols
    dev_config.config_common.packet_size = sizeof(DevConfig);
    memset(dev_config.config_common.pw_search, 0x00, sizeof(dev_config.config_common.pw_search));

    dev_config.network_common.local_ip[0] = 192;
    dev_config.network_common.local_ip[1] = 168;
    dev_config.network_common.local_ip[2] = 11;
    dev_config.network_common.local_ip[3] = 2;

    dev_config.network_common.gateway[0] = 192;
    dev_config.network_common.gateway[1] = 168;
    dev_config.network_common.gateway[2] = 11;
    dev_config.network_common.gateway[3] = 1;

    dev_config.network_common.subnet[0] = 255;
    dev_config.network_common.subnet[1] = 255;
    dev_config.network_common.subnet[2] = 255;
    dev_config.network_common.subnet[3] = 0;

    dev_config.network_connection.working_mode = TCP_SERVER_MODE; //UDP_MODE; //TCP_MIXED_MODE;
    dev_config.network_connection.working_state = ST_OPEN;

    dev_config.network_connection.local_port = 5000;

    dev_config.network_connection.remote_port = 5000;
    dev_config.network_connection.remote_ip[0] = 192;
    dev_config.network_connection.remote_ip[1] = 168;
    dev_config.network_connection.remote_ip[2] = 11;
    dev_config.network_connection.remote_ip[3] = 3;

    dev_config.network_connection.fixed_local_port = DISABLE;
    dev_config.network_connection.dns_use = DISABLE;

    memset(dev_config.network_connection.dns_domain_name, 0x00, sizeof(dev_config.network_connection.dns_domain_name));
    memcpy(dev_config.network_connection.dns_domain_name, "192.168.11.3", 12);
    dev_config.serial_data_packing.packing_time = 0;

    dev_config.serial_data_packing.packing_size = 0;
    dev_config.serial_data_packing.packing_delimiter[0] = 0; // packing_delimiter used only one-byte (for WIZ107SR compatibility)
    dev_config.serial_data_packing.packing_delimiter[1] = 0;
    dev_config.serial_data_packing.packing_delimiter[2] = 0;
    dev_config.serial_data_packing.packing_delimiter[3] = 0;
    dev_config.serial_data_packing.packing_delimiter_length = 0;
    dev_config.serial_data_packing.packing_data_appendix = 0;

    dev_config.tcp_option.inactivity = 0;        // sec, default: NONE
    dev_config.tcp_option.reconnection = 3000;   // msec, default: 3 sec
    dev_config.tcp_option.keepalive_en = ENABLE;
    dev_config.tcp_option.keepalive_wait_time = 7000;
    dev_config.tcp_option.keepalive_retry_time = 5000;

    memset(dev_config.tcp_option.pw_connect, 0x00, sizeof(dev_config.tcp_option.pw_connect));
    dev_config.tcp_option.pw_connect_en = DISABLE;

    // Default Settings for Data UART: 115200-8-N-1, No flowctrl
    dev_config.serial_option.uart_interface = UART_IF_RS232_TTL;
    dev_config.serial_option.protocol = SEG_SERIAL_PROTOCOL_NONE;
    dev_config.serial_option.baud_rate = baud_115200;
    dev_config.serial_option.data_bits = word_len8;
    dev_config.serial_option.parity = parity_none;
    dev_config.serial_option.stop_bits = stop_bit1;
    dev_config.serial_option.flow_control = flow_none;

#ifdef __USE_DSR_DTR_DEFAULT__
    dev_config.serial_option.dtr_en = ENABLE;
    dev_config.serial_option.dsr_en = ENABLE;
#else
    dev_config.serial_option.dtr_en = DISABLE;
    dev_config.serial_option.dsr_en = DISABLE;
#endif

    //dev_config.serial_info[0].serial_debug_en = DISABLE;
    dev_config.serial_common.serial_debug_en = ENABLE;
    dev_config.serial_common.uart_interface_cnt = DEVICE_UART_CNT;

    dev_config.network_option.dhcp_use = DISABLE;

    dev_config.network_option.dns_server_ip[0] = 8; // Default DNS server IP: Google Public DNS (8.8.8.8)
    dev_config.network_option.dns_server_ip[1] = 8;
    dev_config.network_option.dns_server_ip[2] = 8;
    dev_config.network_option.dns_server_ip[3] = 8;

    dev_config.network_option.tcp_rcr_val = 8; // Default RCR(TCP retransmission retry count) value: 8

    dev_config.serial_command.serial_command = ENABLE;
    dev_config.serial_command.serial_command_echo = DISABLE;
    dev_config.serial_command.serial_trigger[0] = 0x2b; // Default serial command mode trigger code: '+++' (0x2b, 0x2b, 0x2b)
    dev_config.serial_command.serial_trigger[1] = 0x2b;
    dev_config.serial_command.serial_trigger[2] = 0x2b;

#ifdef __USE_USERS_GPIO__
    dev_config.user_io_info.user_io_enable = USER_IO_A | USER_IO_B; // [Enabled] / Disabled
    dev_config.user_io_info.user_io_type = 0;
    dev_config.user_io_info.user_io_direction = 0;
    dev_config.user_io_info.user_io_status = 0;
#else
    dev_config.user_io_info.user_io_enable = 0;
    dev_config.user_io_info.user_io_type = 0;
    dev_config.user_io_info.user_io_direction = 0;
    dev_config.user_io_info.user_io_status = 0;
#endif

    // SSL Option
    dev_config.ssl_option.root_ca_option = 0; //MBEDTLS_SSL_VERIFY_NONE;
    dev_config.ssl_option.client_cert_enable = DISABLE;
    dev_config.ssl_option.recv_timeout = 2000;

    // MQTT Option
    memset(dev_config.mqtt_option.user_name, 0x00, sizeof(dev_config.mqtt_option.user_name));
    memset(dev_config.mqtt_option.password, 0x00, sizeof(dev_config.mqtt_option.password));
    memset(dev_config.mqtt_option.client_id, 0x00, sizeof(dev_config.mqtt_option.client_id));
    memset(dev_config.mqtt_option.pub_topic, 0x00, sizeof(dev_config.mqtt_option.pub_topic));
    memset(dev_config.mqtt_option.sub_topic_0, 0x00, sizeof(dev_config.mqtt_option.sub_topic_0));
    memset(dev_config.mqtt_option.sub_topic_1, 0x00, sizeof(dev_config.mqtt_option.sub_topic_1));
    memset(dev_config.mqtt_option.sub_topic_2, 0x00, sizeof(dev_config.mqtt_option.sub_topic_2));
    dev_config.mqtt_option.qos = MQTTQoS0;
    dev_config.mqtt_option.keepalive = 0;

    // fixed local port enable / disable

    dev_config.device_option.pw_setting_en = ENABLE;
    memset(dev_config.device_option.pw_setting, 0x00, sizeof(dev_config.device_option.pw_setting));
    memset(dev_config.device_option.device_group, 0x00, sizeof(dev_config.device_option.device_group));
    memset(dev_config.device_option.device_alias, 0x00, sizeof(dev_config.device_option.device_alias));

    memcpy(dev_config.device_option.pw_setting, DEVICE_SETTING_PASSWORD_DEFAULT, sizeof(DEVICE_SETTING_PASSWORD_DEFAULT));
    memcpy(dev_config.device_option.device_group, DEVICE_GROUP_DEFAULT, sizeof(DEVICE_GROUP_DEFAULT));

    sprintf((char *)dev_config.device_option.device_alias, "%s-%02X%02X%02X%02X%02X%02X",
            dev_config.device_common.device_name,
            dev_config.network_common.mac[0],
            dev_config.network_common.mac[1],
            dev_config.network_common.mac[2],
            dev_config.network_common.mac[3],
            dev_config.network_common.mac[4],
            dev_config.network_common.mac[5]);
    memset(dev_config.device_option.device_serial_connect_data, 0x00, sizeof(dev_config.device_option.device_serial_connect_data));
    memset(dev_config.device_option.device_serial_disconnect_data, 0x00, sizeof(dev_config.device_option.device_serial_disconnect_data));
    memset(dev_config.device_option.device_eth_connect_data, 0x00, sizeof(dev_config.device_option.device_eth_connect_data));

    dev_config.devConfigVer = DEV_CONFIG_VER;//DEV_CONFIG_VER;
}

/**
    @brief Check the enumerated fields of the configuration data before they are used as a table index.
    @return 1: All fields are in the valid range / 0: Out of range
*/
uint8_t devconfig_validate_ranges(const DevConfig * config) {
    if (config->network_connection.working_mode > MQTTS_CLIENT_MODE) {
        return 0;
    }
    if (config->network_connection.local_port == 0) {
        return 0;
    }
    if (config->serial_option.baud_rate >= BAUD_TABLE_SIZE) {
        return 0;
    }
    if (config->serial_option.data_bits > word_len8) {
        return 0;
    }
    if (config->serial_option.parity > parity_even) {
        return 0;
    }
    if (config->serial_option.stop_bits > stop_bit2) {
        return 0;
    }
    if (config->serial_option.flow_control > flow_reverserts) {
        return 0;
    }
    if (config->serial_option.protocol > modbus_ascii) {
        return 0;
    }

    return 1;
}

#define TERMINATE_STRING(field)     ((field)[sizeof(field) - 1] = 0)

/**
    @brief Correct the stored values before they are used: The values out of the range are replaced with the factory values,
           all strings are terminated. The stored data is not changed until the next save.
*/
void devconfig_correct_ranges(DevConfig * config) {
    if (config->network_connection.working_mode > MQTTS_CLIENT_MODE) {
        config->network_connection.working_mode = TCP_SERVER_MODE;
    }
    if (config->serial_option.baud_rate >= BAUD_TABLE_SIZE) {
        config->serial_option.baud_rate = baud_115200;
    }
    if (config->serial_option.data_bits > word_len8) {
        config->serial_option.data_bits = word_len8;
    }
    if (config->serial_option.parity > parity_even) {
        config->serial_option.parity = parity_none;
    }
    if (config->serial_option.stop_bits > stop_bit2) {
        config->serial_option.stop_bits = stop_bit1;
    }
    if (config->serial_option.flow_control > flow_reverserts) {
        config->serial_option.flow_control = flow_none;
    }
    if (config->serial_option.protocol > modbus_ascii) {
        config->serial_option.protocol = SEG_SERIAL_PROTOCOL_NONE;
    }
    if (config->mqtt_option.qos > 2) {
        config->mqtt_option.qos = 0;
    }

    // The length is used to read the flash sector
    if (config->ssl_option.rootca_len >= FLASH_SECTOR_SIZE) {
        config->ssl_option.rootca_len = 0;
    }
    if (config->ssl_option.clica_len >= FLASH_SECTOR_SIZE) {
        config->ssl_option.clica_len = 0;
    }
    if (config->ssl_option.pkey_len >= FLASH_SECTOR_SIZE) {
        config->ssl_option.pkey_len = 0;
    }
    if (config->ssl_option.recv_timeout > SSL_RECV_TIMEOUT_MAX) {
        config->ssl_option.recv_timeout = 2000;
    }

    TERMINATE_STRING(config->device_common.device_name);
    TERMINATE_STRING(config->config_common.pw_search);
    TERMINATE_STRING(config->network_connection.dns_domain_name);
    TERMINATE_STRING(config->tcp_option.pw_connect);
    TERMINATE_STRING(config->device_option.pw_setting);
    TERMINATE_STRING(config->device_option.device_alias);
    TERMINATE_STRING(config->device_option.device_group);
    TERMINATE_STRING(config->device_option.device_serial_connect_data);
    TERMINATE_STRING(config->device_option.device_serial_disconnect_data);
    TERMINATE_STRING(config->device_option.device_eth_connect_data);
    TERMINATE_STRING(config->mqtt_option.pub_topic);
    TERMINATE_STRING(config->mqtt_option.sub_topic_0);
    TERMINATE_STRING(config->mqtt_option.sub_topic_1);
    TERMINATE_STRING(config->mqtt_option.sub_topic_2);
    TERMINATE_STRING(config->mqtt_option.user_name);
    TERMINATE_STRING(config->mqtt_option.password);
    TERMINATE_STRING(config->mqtt_option.client_id);
}

void load_DevConfig_from_storage(void) {
    read_storage(STORAGE_CONFIG, &dev_config, sizeof(DevConfig));
    read_storage(STORAGE_MAC, dev_config.network_common.mac, 6);

    if (dev_config.serial_common.serial_debug_en) {
#ifdef UART_PIO_DEBUG
        debug_uart_enable();
#else
        stdio_init_all();
#endif
    }

    PRT_INFO("MAC = %02X%02X%02X%02X%02X%02X\r\n", dev_config.network_common.mac[0], dev_config.network_common.mac[1], dev_config.network_common.mac[2], \
             dev_config.network_common.mac[3], dev_config.network_common.mac[4], dev_config.network_common.mac[5]);

    if ((dev_config.config_common.packet_size == 0x0000) ||
            (dev_config.config_common.packet_size == 0xFFFF) ||
            (dev_config.config_common.packet_size != sizeof(DevConfig)))
        //dev_config.devConfigVer != DEV_CONFIG_VER)
    {
        //PRT_INFO("dev_config.devConfigVer = %d, DEV_CONFIG_VER = %d\r\n", dev_config.devConfigVer, DEV_CONFIG_VER);
        PRT_INFO("Config Data size: %d / %d\r\n", dev_config.config_common.packet_size, sizeof(DevConfig));
        PRT_INFO("Start Factory Reset\r\n");
        set_DevConfig_to_factory_value();
        save_DevConfig_to_storage();

        PRT_INFO("After Config Data size: %d / %d\r\n", dev_config.config_common.packet_size, sizeof(DevConfig));
        device_raw_reboot();
    }

    devconfig_correct_ranges(&dev_config);

    if ((dev_config.serial_option.flow_control == flow_rtsonly) || (dev_config.serial_option.flow_control == flow_reverserts)) { // Edit for supporting RTS only in 17/3/28 , recommend adapting to WIZ750SR
        dev_config.serial_option.uart_interface = UART_IF_RS422;    //temporarily set RS422, Actual setting is done in DATA0_UART_Configuration.
    } else {
        dev_config.serial_option.uart_interface = get_uart_if_sel_pin();
    }

    dev_config.device_common.fw_ver[0] = MAJOR_VER;
    dev_config.device_common.fw_ver[1] = MINOR_VER;
    dev_config.device_common.fw_ver[2] = MAINTENANCE_VER;
    if (dev_config.serial_data_packing.packing_time != 0) {
        modeswitch_gap_time = dev_config.serial_data_packing.packing_time;
    }

    set_device_status(ST_OPEN);
}

/**
    @brief Save the configuration data, it is read again and compared (__USE_SAFE_SAVE__)
    @return FLASH_RET_OK: Saved / FLASH_RET_ERR: Failed
*/
int save_DevConfig_to_storage(void) {
    // The bank copy flag is stored only when bank 1 has a complete image
    if ((dev_config.firmware_update.fwup_copy_flag != SEGCP_DISABLE) && (device_fwup_image_check() < 0)) {
        dev_config.firmware_update.fwup_copy_flag = SEGCP_DISABLE;
    }

    //erase_storage(STORAGE_CONFIG);
#ifndef __USE_SAFE_SAVE__
    write_storage(STORAGE_CONFIG, 0, (uint8_t *)&dev_config, sizeof(DevConfig));
#else
    DevConfig *dev_config_tmp = pvPortMalloc(sizeof(DevConfig));
    uint8_t update_success = SEGCP_DISABLE;
    uint8_t retry_cnt = 0;
    int write_ret;

    if (dev_config_tmp == NULL) {
        PRT_SEGCP(" > Error: Memory allocation failed for dev_config_tmp\r\n");
        return FLASH_RET_ERR;
    }
    memset(dev_config_tmp, 0x00, sizeof(DevConfig));
    do {
        write_ret = write_storage(STORAGE_CONFIG, 0, (uint8_t *)&dev_config, sizeof(DevConfig));
        read_storage(STORAGE_CONFIG, dev_config_tmp, sizeof(DevConfig));

#endif
    if ((write_ret == FLASH_RET_OK) && memcmp(&dev_config, dev_config_tmp, sizeof(DevConfig)) == 0) { // Config-data set is successfully updated.
        update_success = SEGCP_ENABLE;
    } else {
        retry_cnt++;
        PRT_SEGCP(" > DevConfig update failed, Retry: %d\r\n", retry_cnt);
    }

    if (retry_cnt >= MAX_SAVE_RETRY) {
        break;
    }
} while (update_success != SEGCP_ENABLE);
vPortFree(dev_config_tmp);
return (update_success == SEGCP_ENABLE) ? FLASH_RET_OK : FLASH_RET_ERR;
}

void get_DevConfig_value(void *dest, const void *src, uint16_t size) {
    memcpy(dest, src, size);
}

void set_DevConfig_value(void *dest, const void *value, const uint16_t size) {
    memcpy(dest, value, size);
}

void set_DevConfig(wiz_NetInfo *net) {
    set_DevConfig_value(dev_config.network_common.mac, net->mac, sizeof(dev_config.network_common.mac));
    set_DevConfig_value(dev_config.network_common.local_ip, net->ip, sizeof(dev_config.network_common.local_ip));
    set_DevConfig_value(dev_config.network_common.gateway, net->gw, sizeof(dev_config.network_common.gateway));
    set_DevConfig_value(dev_config.network_common.subnet, net->sn, sizeof(dev_config.network_common.subnet));
    set_DevConfig_value(dev_config.network_option.dns_server_ip, net->dns, sizeof(dev_config.network_option.dns_server_ip));
    if (net->dhcp == NETINFO_STATIC) {
        dev_config.network_option.dhcp_use = DISABLE;
    } else {
        dev_config.network_option.dhcp_use = ENABLE;
    }
}

void get_DevConfig(wiz_NetInfo *net) {
    get_DevConfig_value(net->mac, dev_config.network_common.mac, sizeof(net->mac));
    get_DevConfig_value(net->ip, dev_config.network_common.local_ip, sizeof(net->ip));
    get_DevConfig_value(net->gw, dev_config.network_common.gateway, sizeof(net->gw));
    get_DevConfig_value(net->sn, dev_config.network_common.subnet, sizeof(net->sn));
    get_DevConfig_value(net->dns, dev_config.network_option.dns_server_ip, sizeof(net->dns));
    if (dev_config.network_option.dhcp_use) {
        net->dhcp = NETINFO_DHCP;
    } else {
        net->dhcp = NETINFO_STATIC;
    }
}

void display_Net_Info(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    wiz_NetInfo gWIZNETINFO;

    ctlnetwork(CN_GET_NETINFO, (void*) &gWIZNETINFO);
    PRT_INFO(" # MAC: %02X:%02X:%02X:%02X:%02X:%02X\r\n", gWIZNETINFO.mac[0], gWIZNETINFO.mac[1], gWIZNETINFO.mac[2], gWIZNETINFO.mac[3], gWIZNETINFO.mac[4], gWIZNETINFO.mac[5]);
    PRT_INFO(" # IP : %d.%d.%d.%d / Port : \r\n", gWIZNETINFO.ip[0], gWIZNETINFO.ip[1], gWIZNETINFO.ip[2], gWIZNETINFO.ip[3]);
    PRT_INFO("%d ", dev_config->network_connection.local_port);
    PRT_INFO("\r\n");
    PRT_INFO(" # GW : %d.%d.%d.%d\r\n", gWIZNETINFO.gw[0], gWIZNETINFO.gw[1], gWIZNETINFO.gw[2], gWIZNETINFO.gw[3]);
    PRT_INFO(" # SN : %d.%d.%d.%d\r\n", gWIZNETINFO.sn[0], gWIZNETINFO.sn[1], gWIZNETINFO.sn[2], gWIZNETINFO.sn[3]);
    PRT_INFO(" # DNS: %d.%d.%d.%d\r\n", gWIZNETINFO.dns[0], gWIZNETINFO.dns[1], gWIZNETINFO.dns[2], gWIZNETINFO.dns[3]);

    if (dev_config->network_connection.working_mode != TCP_SERVER_MODE) {
        if (dev_config->network_connection.dns_use == SEGCP_ENABLE) {
            PRT_INFO(" # Destination Domain: %s / Port: %d\r\n",
                     dev_config->network_connection.dns_domain_name,
                     dev_config->network_connection.remote_port);
        } else {
            PRT_INFO(" # Destination IP: %d.%d.%d.%d / Port: %d\r\n",
                     dev_config->network_connection.remote_ip[0],
                     dev_config->network_connection.remote_ip[1],
                     dev_config->network_connection.remote_ip[2],
                     dev_config->network_connection.remote_ip[3],
                     dev_config->network_connection.remote_port);

            if (dev_config->network_connection.working_mode == UDP_MODE) {
                if ((dev_config->network_connection.remote_ip[0] == 0) &&
                        (dev_config->network_connection.remote_ip[1] == 0) &&
                        (dev_config->network_connection.remote_ip[2] == 0) &&
                        (dev_config->network_connection.remote_ip[3] == 0)) {
                    PRT_INFO(" ## UDP 1:N Mode\r\n");
                } else {
                    PRT_INFO(" ## UDP 1:1 Mode\r\n");
                }
            }
        }
    }

    printf("\r\n");
}

void Mac_Conf(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    setSHAR(dev_config->network_common.mac);
}

void Net_Conf(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    wiz_NetInfo gWIZNETINFO;

    /* wizchip netconf */
    get_DevConfig_value(gWIZNETINFO.mac, dev_config->network_common.mac, sizeof(gWIZNETINFO.mac[0]) * 6);
    get_DevConfig_value(gWIZNETINFO.ip, dev_config->network_common.local_ip, sizeof(gWIZNETINFO.ip[0]) * 4);
    get_DevConfig_value(gWIZNETINFO.gw, dev_config->network_common.gateway, sizeof(gWIZNETINFO.gw[0]) * 4);
    get_DevConfig_value(gWIZNETINFO.sn, dev_config->network_common.subnet, sizeof(gWIZNETINFO.sn[0]) * 4);
    get_DevConfig_value(gWIZNETINFO.dns, dev_config->network_option.dns_server_ip, sizeof(gWIZNETINFO.dns));
    if (dev_config->network_option.dhcp_use) {
        gWIZNETINFO.dhcp = NETINFO_DHCP;
    } else {
        gWIZNETINFO.dhcp = NETINFO_STATIC;
    }

    ctlnetwork(CN_SET_NETINFO, (void*) &gWIZNETINFO);
}

void set_dhcp_mode(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    dev_config->network_option.dhcp_use = 1;
}

#define MAC_INPUT_POLL_MS   10

/*  D-14b (A), SA-36: the watchdog runs from the start of the App. The production tool may take any time to send
    the MAC address, so this wait polls the UART and keeps the watchdog alive. A hang anywhere else during the
    initialisation still resets the device. */
static uint8_t mac_input_getc(void) {
    while (!uart_is_readable(UART_ID)) {
        device_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(MAC_INPUT_POLL_MS));
    }
    return (uint8_t)uart_getc(UART_ID);
}

void check_mac_address(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint8_t buf[12], vt, temp;
    uint32_t vi, vj;
    uint8_t temp_buf[] = "INPUT MAC ? ";

    if (dev_config->network_common.mac[0] != MAC_OUI0 || dev_config->network_common.mac[1] != MAC_OUI1 || dev_config->network_common.mac[2] != MAC_OUI2) {
        PRT_INFO("%s\r\n", temp_buf);
        platform_uart_puts(temp_buf, strlen(temp_buf));

        while (1) {
            vt = mac_input_getc();
            if (vt == 'S') {
                temp = 'R';
                platform_uart_puts(&temp, 1);
                break;
            }
        }
        for (vi = 0; vi < 12; vi++) {
            buf[vi] = mac_input_getc();
        }
        platform_uart_puts(buf, 12);
        platform_uart_puts("\r\n", 2);
        for (vi = 0, vj = 0 ; vi < 6 ; vi++, vj += 2) {
            dev_config->network_common.mac[vi] = get_hex(buf[vj], buf[vj + 1]);
            mac[vi] = get_hex(buf[vj], buf[vj + 1]);
        }

        if ((erase_flash_sector(FLASH_MAC_ADDR) != FLASH_RET_OK) || (write_flash(FLASH_MAC_ADDR, mac, 6) != FLASH_RET_OK)) {
            PRT_ERR("Failed to write the MAC address\r\n");
        }

        sprintf((char *)dev_config->device_option.device_alias, "%s-%02X%02X%02X%02X%02X%02X",
                dev_config->device_common.device_name,
                mac[0],
                mac[1],
                mac[2],
                mac[3],
                mac[4],
                mac[5]);
        save_DevConfig_to_storage();
        device_raw_reboot();
    }

}

uint8_t get_hex(uint8_t b0, uint8_t b1) {
    uint8_t buf[2];
    buf[0]   = b0;
    buf[1]   = b1;
    buf[0]   = atonum(buf[0]);
    buf[0] <<= 4;
    buf[0]  += atonum(buf[1]);
    return (buf[0]);
}

char atonum(char ch) {
    ch -= '0';
    if (ch > 9) {
        ch -= 7;
    }
    if (ch > 15) {
        ch -= 0x20;
    }
    return (ch);
}


