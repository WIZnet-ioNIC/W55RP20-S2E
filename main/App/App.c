/**
    Copyright (c) 2022 WIZnet Co.,Ltd

    SPDX-License-Identifier: BSD-3-Clause
*/

/**
    ----------------------------------------------------------------------------------------------------
    Includes
    ----------------------------------------------------------------------------------------------------
*/
#include "tusb.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "common.h"
#include "WIZnet_board.h"
#include "port_common.h"
#include "dhcp.h"
#include "dhcp_cb.h"
#include "dns.h"
#include "seg.h"
#include "segcp.h"
#include "ConfigData.h"
#include "timerHandler.h"
#include "uartHandler.h"
#include "deviceHandler.h"
#include "dnsHandler.h"
#include "ConfigData.h"
#include "flashHandler.h"
#include "httpHandler.h"
#include "gpioHandler.h"
#include "spiHandler.h"
#include "storageHandler.h"
#include "wizchip_conf.h"
#include "netHandler.h"
#include "socket.h"
#include "mbrtu.h"
#include "mb.h"

#include "w5x00_gpio_irq.h"
#include "w5x00_spi.h"

#include "diagnostics/inc/securityDiag.h"   // Test-only, every hook is empty unless ENABLE_SECURITY_DIAGNOSTICS

/**
    ----------------------------------------------------------------------------------------------------
    Macros
    ----------------------------------------------------------------------------------------------------
*/
/* Task */

#define NET_TASK_STACK_SIZE 1024
#define NET_TASK_PRIORITY 8

#define SEGCP_UDP_TASK_STACK_SIZE 1024
#define SEGCP_UDP_TASK_PRIORITY 52

#define SEGCP_TCP_TASK_STACK_SIZE 1024
#define SEGCP_TCP_TASK_PRIORITY 51

// Words. Mbed TLS 4.x: larger TLS record frames (CBC-SHA384) and the global CTR_DRBG reseed (about 1.5 KB)
// can run here (check_ca / check_pkey, TLS close by the AT switch). To be confirmed by the diagnostics watermarks
#define SEGCP_SERIAL_TASK_STACK_SIZE 1024
#define SEGCP_SERIAL_TASK_PRIORITY 50

#define SEG_TASK_STACK_SIZE (1024 * 8)
#define SEG_TASK_PRIORITY 18

#define SEG_SPI_TRANSFER_TASK_SIZE 1024
#define SEG_SPI_TRANSFER_PRIORITY 61

#define SEG_TIMER_TASK_STACK_SIZE 256
#define SEG_TIMER_TASK_PRIORITY 45

#define SEG_U2E_TASK_STACK_SIZE 1024
#define SEG_U2E_TASK_PRIORITY 41

#define SEG_RECV_TASK_STACK_SIZE 1024
#define SEG_RECV_TASK_PRIORITY 40

#define HTTP_WEBSERVER_TASK_STACK_SIZE 2048
#define HTTP_WEBSERVER_TASK_PRIORITY 23

#define ETH_INTERRUPT_TASK_STACK_SIZE 512
#define ETH_INTERRUPT_TASK_PRIORITY 60

// Words. Mbed TLS 4.x: the first psa_crypto_init() (CTR_DRBG seed, AES tables) needs about 2.1 KB of stack
#define START_TASK_STACK_SIZE 768
#define START_TASK_PRIORITY 65

#define FACTORY_RESET_POLL_MS 100

// Words. Mbed TLS 4.x: larger TLS record frames (CBC-SHA384) and the global CTR_DRBG reseed (about 1.5 KB)
// can run here (MQTT_ProcessLoop() reads, PINGREQ / PUBACK writes). To be confirmed by the diagnostics watermarks
#define SEG_MQTT_YIELD_STACK_SIZE 1024
#define SEG_MQTT_YIELD_PRIORITY 10

/*  Q-10 B (T-0803): Every priority must be below configMAX_PRIORITIES. A larger value is clamped to
    configMAX_PRIORITIES - 1 without any message (configASSERT is empty in Release), so the order would be lost. */
#if (START_TASK_PRIORITY >= configMAX_PRIORITIES) || (SEG_SPI_TRANSFER_PRIORITY >= configMAX_PRIORITIES) || \
    (ETH_INTERRUPT_TASK_PRIORITY >= configMAX_PRIORITIES) || (SEGCP_UDP_TASK_PRIORITY >= configMAX_PRIORITIES) || \
    (SEGCP_TCP_TASK_PRIORITY >= configMAX_PRIORITIES) || (SEGCP_SERIAL_TASK_PRIORITY >= configMAX_PRIORITIES) || \
    (SEG_TIMER_TASK_PRIORITY >= configMAX_PRIORITIES) || (SEG_U2E_TASK_PRIORITY >= configMAX_PRIORITIES) || \
    (SEG_RECV_TASK_PRIORITY >= configMAX_PRIORITIES) || (HTTP_WEBSERVER_TASK_PRIORITY >= configMAX_PRIORITIES) || \
    (SEG_TASK_PRIORITY >= configMAX_PRIORITIES) || (SEG_MQTT_YIELD_PRIORITY >= configMAX_PRIORITIES) || \
    (NET_TASK_PRIORITY >= configMAX_PRIORITIES)
#error "A task priority is not below configMAX_PRIORITIES (FreeRTOSConfig.h)"
#endif

/* Watchdog period: the longest the RP2040 allows (load 0xFFFFFF at 2 counts per us), unchanged */
#define WDT_APP_PERIOD_MS 8388

/**
    ----------------------------------------------------------------------------------------------------
    Variables
    ----------------------------------------------------------------------------------------------------
*/
xSemaphoreHandle net_segcp_udp_sem = NULL;
xSemaphoreHandle net_segcp_tcp_sem = NULL;
xSemaphoreHandle net_http_webserver_sem = NULL;
xSemaphoreHandle net_seg_sem = NULL;
xSemaphoreHandle net_seg_u2e_sem = NULL;
xSemaphoreHandle eth_interrupt_sem = NULL;
xSemaphoreHandle segcp_udp_sem = NULL;
xSemaphoreHandle segcp_tcp_sem = NULL;
xSemaphoreHandle segcp_uart_sem = NULL;
xSemaphoreHandle seg_u2e_sem = NULL;
xSemaphoreHandle seg_e2u_sem = NULL;
xSemaphoreHandle seg_spi_pending_sem = NULL;
xSemaphoreHandle seg_sem = NULL;
xSemaphoreHandle seg_critical_sem = NULL;
xSemaphoreHandle seg_timer_sem = NULL;
xSemaphoreHandle wizchip_critical_sem = NULL;
xSemaphoreHandle flash_critical_sem = NULL;

TimerHandle_t seg_inactivity_timer = NULL;
TimerHandle_t seg_keepalive_timer = NULL;
TimerHandle_t seg_auth_timer = NULL;
TimerHandle_t spi_reset_timer = NULL;
TimerHandle_t reset_timer = NULL;

TaskHandle_t seg_mqtt_yield_task_handle = NULL;

/**
    ----------------------------------------------------------------------------------------------------
    Functions
    ----------------------------------------------------------------------------------------------------
*/
static void RP2040_Init(void);
static void RP2040_W5X00_Init(void);
static void set_W5X00_NetTimeout(void);
void start_task(void *argument);
void eth_interrupt_task(void *argument);
void wiz_session_lock_init(void);   // SSLInterface.c
int wiz_crypto_init(void);          // SSLInterface.c: psa_crypto_init() with the session lock

/**
    ----------------------------------------------------------------------------------------------------
    Main
    ----------------------------------------------------------------------------------------------------
*/
int main() {
#ifdef __USE_WATCHDOG__
    // D-14b (A), SA-36: the watchdog guards the whole initialisation (W5500 check, DevConfig load, MAC input):
    // a start-up that hangs resets the device. The clock set-up before main() disables its own guard watchdog.
    watchdog_enable(WDT_APP_PERIOD_MS, 0);
#endif
    xTaskCreate(start_task, "Start_Task", START_TASK_STACK_SIZE, NULL, START_TASK_PRIORITY, NULL);
    vTaskStartScheduler();

    while (1) {
        ;
    }
}

/**
    ----------------------------------------------------------------------------------------------------
    Functions
    ----------------------------------------------------------------------------------------------------
*/
/* Task */

static void RP2040_Init(void) {
#if 0
    set_sys_clock_khz(PLL_SYS_KHZ, true);

    clock_configure(
        clk_peri,
        0,                                                // No glitchless mux
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS, // System PLL on AUX mux
        PLL_SYS_KHZ * 1000,                               // Input frequency
        PLL_SYS_KHZ * 1000                                // Output (must be same as no divider)
    );
#endif
    //SystemCoreClockUpdate();
    flash_critical_section_init();
    sleep_ms(10);
}

static void RP2040_W5X00_Init(void) {
    wizchip_spi_initialize((PLL_SYS_KHZ * 1000 / 4)); //33.25Mhz
    wizchip_cris_initialize();

    wizchip_reset();
    wizchip_initialize();
    wizchip_check();
}

static void set_W5X00_NetTimeout(void) {
    DevConfig *dev_config = get_DevConfig_pointer();
    wiz_NetTimeout net_timeout;

    net_timeout.retry_cnt = dev_config->network_option.tcp_rcr_val;
    net_timeout.time_100us = 2000;
    wizchip_settimeout(&net_timeout);

    wizchip_gettimeout(&net_timeout); // TCP timeout settings
    PRT_INFO(" - Network Timeout Settings - RCR: %d, RTR: %d\r\n", net_timeout.retry_cnt, net_timeout.time_100us);
}


void start_task(void *argument) {
    DevConfig *dev_config = get_DevConfig_pointer();
    uint8_t serial_mode;

    diag_mark("start_task");
    RP2040_Init();
    RP2040_W5X00_Init();
    diag_mark("w5500_init");

    load_DevConfig_from_storage();
    diag_init();    // After the DevConfig: starts the debug UART if needed, prints the reset cause
    diag_mark("devconfig_load");
    RP2040_Board_Init();
    DATA0_UART_Configuration();
    check_mac_address();
    diag_mark("mac_check");

    init_uart_spi_if_sel_pin();
    // The interrupts enabled below (SPI slave or UART RX, the 1 ms timer, W5500 INTn) give these semaphores:
    // they exist before the first interrupt
    net_segcp_udp_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    net_segcp_tcp_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    net_http_webserver_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    net_seg_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    net_seg_u2e_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    eth_interrupt_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    segcp_udp_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    segcp_tcp_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    segcp_uart_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    seg_e2u_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    seg_u2e_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    if (get_uart_spi_if()) {
        seg_spi_pending_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    }
    seg_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    seg_timer_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)0);
    seg_critical_sem = xSemaphoreCreateCounting((unsigned portBASE_TYPE)0x7fffffff, (unsigned portBASE_TYPE)1);

    if (get_uart_spi_if()) {
        PRT_INFO(" > Serial SPI Mode\r\n");
        DATA0_UART_Deinit();
        gpio_init(DATA0_SPI_INT_PIN);
        GPIO_Configuration(DATA0_SPI_INT_PIN, IO_OUTPUT, IO_PULLUP);
        GPIO_Output_Set(DATA0_SPI_INT_PIN);
        DATA0_SPI_Configuration(PLL_SYS_KHZ * 1000);
        dev_config->serial_option.uart_interface = SPI_IF_SLAVE;
    } else {
        DATA0_UART_Interrupt_Enable();
        if (get_hw_trig_pin() == 0) {
            init_trigger_modeswitch(DEVICE_AT_MODE);
        }
    }

    Net_Conf();
    display_Dev_Info_main();
    display_Net_Info();

    set_W5X00_NetTimeout();

    Timer_Configuration();
    init_connection_status_io();

    serial_mode = get_serial_communation_protocol();
    if (serial_mode == SEG_SERIAL_MODBUS_RTU) {
        PRT_INFO(" > Modbus Mode\r\n");
        eMBRTUInit(dev_config->serial_option.baud_rate);
        mbRTUTxLockInit();      // Before the tasks: the request and its retransmission are sent by two tasks
    }

    switch (dev_config->network_connection.working_mode) {
    case TCP_CLIENT_MODE:
    case TCP_SERVER_MODE:
    case TCP_MIXED_MODE:
    case SSL_TCP_CLIENT_MODE:
    case UDP_MODE:
        wizchip_gpio_interrupt_initialize(SEG_DATA0_SOCK, SIK_RECEIVED);
        break;

    default:
        break;
    }

    GPIO_Configuration(WIZCHIP_PIN_IRQ, IO_INPUT, IO_PULLUP); //Set interrupt Pin
    GPIO_Configuration_IRQ(WIZCHIP_PIN_IRQ, IO_IRQ_FALL);
    GPIO_Configuration_Callback();

    // The locks and the timers used by several tasks have to be created before the tasks
    wiz_session_lock_init();
    seg_rx_lock_init();
    // PSA crypto (RNG, key store) of Mbed TLS 4.x: once, before the tasks which parse certificates or use TLS.
    // Not fatal: tls_context_init(), check_ca() and check_pkey() retry it
    if (wiz_crypto_init() != 0) {
        PRT_ERR(" > PSA crypto init failed\r\n");
    }
    segcp_lock_init();
    seg_timers_init();
    reset_timer = xTimerCreate("reset_timer", pdMS_TO_TICKS(5000), pdFALSE, 0, reset_timer_callback);

    //TaskHandle_t task_handle;

    xTaskCreate(net_status_task, "Net_Status_Task", NET_TASK_STACK_SIZE, NULL, NET_TASK_PRIORITY, NULL);
    xTaskCreate(segcp_udp_task, "SEGCP_udp_Task", SEGCP_UDP_TASK_STACK_SIZE, NULL, SEGCP_UDP_TASK_PRIORITY, NULL);
    xTaskCreate(segcp_serial_task, "SEGCP_serial_Task", SEGCP_SERIAL_TASK_STACK_SIZE, NULL, SEGCP_SERIAL_TASK_PRIORITY, NULL);
    xTaskCreate(segcp_tcp_task, "SEGCP_tcp_Task", SEGCP_TCP_TASK_STACK_SIZE, NULL, SEGCP_TCP_TASK_PRIORITY, NULL);

    xTaskCreate(eth_interrupt_task, "ETH_INTERRUPT_Task", ETH_INTERRUPT_TASK_STACK_SIZE, NULL, ETH_INTERRUPT_TASK_PRIORITY, NULL);
    xTaskCreate(seg_task, "SEG_Task", SEG_TASK_STACK_SIZE, NULL, SEG_TASK_PRIORITY, NULL);
    if (get_uart_spi_if()) {
        xTaskCreate(spi_data_transfer_task, "SPI_TRANSFER_TASK", SEG_SPI_TRANSFER_TASK_SIZE, NULL, SEG_SPI_TRANSFER_PRIORITY, NULL);
    }
    //xTaskCreate(spi_data_transfer_task, "SPI_TRANSFER_TASK", SEG_SPI_TRANSFER_TASK_SIZE, NULL, SEG_SPI_TRANSFER_PRIORITY, &task_handle);
    //vTaskCoreAffinitySet(task_handle, 1 << 1); // Set SPI transfer task to core 1

    xTaskCreate(seg_u2e_task, "SEG_U2E_Task", SEG_U2E_TASK_STACK_SIZE, NULL, SEG_U2E_TASK_PRIORITY, NULL);
    xTaskCreate(seg_recv_task, "SEG_Recv_Task", SEG_RECV_TASK_STACK_SIZE, NULL, SEG_RECV_TASK_PRIORITY, NULL);
    xTaskCreate(seg_timer_task, "SEG_Timer_task", SEG_TIMER_TASK_STACK_SIZE, NULL, SEG_TIMER_TASK_PRIORITY, NULL);

    if (dev_config->network_connection.working_mode == MQTT_CLIENT_MODE ||
            dev_config->network_connection.working_mode == MQTTS_CLIENT_MODE) {
        xTaskCreate(seg_mqtt_yield_task, "SEG_MQTT_YIELD_Task", SEG_MQTT_YIELD_STACK_SIZE, NULL, SEG_MQTT_YIELD_PRIORITY, &seg_mqtt_yield_task_handle);
    }

    if (dev_config->config_common.pw_search[0] == 0) {
        xTaskCreate(http_webserver_task, "http_webserver_task", HTTP_WEBSERVER_TASK_STACK_SIZE, NULL, HTTP_WEBSERVER_TASK_PRIORITY, NULL);
    }
    diag_task_create();
    diag_mark("tasks_created");

    diag_mark("start_task_end");
    while (1) {
        // The factory reset by the button is requested in the timer IRQ and processed here
        if (get_factory_reset_request()) {
            segcp_lock(pdMS_TO_TICKS(SEGCP_LOCK_TIMEOUT_MS));   // The factory reset is not given up when it can't be locked
            device_set_factory_default();
            device_raw_reboot();
        }
        vTaskDelay(pdMS_TO_TICKS(FACTORY_RESET_POLL_MS));
    }

}

void eth_interrupt_task(void *argument) {
    uint16_t reg_val;

    while (1) {
        xSemaphoreTake(eth_interrupt_sem, portMAX_DELAY);
        ctlsocket(SEG_DATA0_SOCK, CS_GET_INTERRUPT, (void *)&reg_val);
        if (reg_val & SIK_RECEIVED) {
            xSemaphoreGive(seg_e2u_sem);
        }
    }
}

void vApplicationPassiveIdleHook(void) {
#ifdef __USE_WATCHDOG__
    static uint8_t core_num = 0;
    uint8_t core_num_tmp = get_core_num();

    if (core_num != core_num_tmp) {
        device_wdt_reset();
        core_num = core_num_tmp;
    }
#endif

}

void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName) {
    (void) pcTaskName;
    (void) pxTask;

    /*  Run time stack overflow checking is performed if
        configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2.  This hook
        function is called if a stack overflow is detected. */

    /* Force an assert. */
    printf("vApplicationStackOverflowHook [%s]\r\n", pcTaskName);
    configASSERT((volatile void *) NULL);
}
