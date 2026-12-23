#include <string.h>
#include "common.h"
#include "ConfigData.h"
#include "segcp.h"
#include "bufferHandler.h"
#include "uartHandler.h"
#include "spiHandler.h"
#include "gpioHandler.h"
#include "deviceHandler.h"
#include "seg.h"
#include "port_common.h"
#include "WIZnet_board.h"

#define SPI_RESET_TIMEOUT_MS 10
#define SPI_ATCMD_HEADER_SIZE 4     // Command (2) + CR LF or length (2)
#define SPI_FIFO_DEPTH 8
/*  The slave can't make the clock, the transfer waits for the master and it may run in the critical section.
    The transfer is abandoned when the master doesn't clock for this time:
    10 times the longest wait for the master in this protocol (spi_reset_timer), much shorter than the watchdog. */
#define SPI_XFER_IDLE_TIMEOUT_US (100 * 1000)

extern xSemaphoreHandle seg_u2e_sem;
extern xSemaphoreHandle seg_spi_pending_sem;
extern xSemaphoreHandle segcp_uart_sem;

extern TimerHandle_t spi_reset_timer;

volatile spi_slave_state_t current_state = STATE_COMMAND;
volatile uint8_t command = 0;
volatile uint16_t data_length = 0;
volatile uint8_t dummy_count = 0;
volatile bool data_ready_to_send = false;
volatile uint8_t atcmd_bytes[SPI_ATCMD_HEADER_SIZE];  // Temporary buffer for atcmd bytes

static uint dma_tx;
static uint dma_rx;
static dma_channel_config dma_channel_config_tx;
static dma_channel_config dma_channel_config_rx;
uint16_t atcmd_size = 0;
uint32_t spi_clock = 0; // SPI clock frequency in Hz

//static uint8_t spi_buffer[2048];
extern uint8_t g_send_buf[];
extern uint8_t g_recv_buf[];
extern uint8_t gSEGCPSERIALREQ[CONFIG_BUF_SIZE];

static volatile uint8_t atcmd_index = 0;
static volatile uint8_t length_index = 0;

/*  The owner of the transfers: The interrupt while the receive interrupt of the block is unmasked (SSPIMSC.RXIM), the
    tasks after a hand-over until spi_rx_resume(): spi_data_transfer_task, then seg_u2e_task (the answer of a write) or
    segcp (the AT response). SPI0_IRQ is enabled once in the NVIC of the core of the initialization and never changed,
    because the NVIC is per core: The interrupt never runs on both cores.
    spi_data_transfer_task owns the drop of the staged data, the reset of the block and the high level of the INT pin. */
static volatile uint8_t spi_handover = 0;   // The interrupt handed a transfer over to spi_data_transfer_task
static volatile uint8_t spi_reset_req = 0;  // spi_reset_timer expired
static volatile uint8_t spi_drop_req = 0;   // seg.c: The staged data of the previous session is dropped
static volatile uint8_t spi_rx_overrun = 0; // The last spi_slave_read() lost bytes (RX FIFO overrun)

// The interrupt doesn't receive until spi_rx_resume()
static void spi_rx_mask(void) {
    hw_clear_bits(&spi_get_hw(SPI_ID)->imsc, SPI_SSPIMSC_RXIM_BITS);
}

/*  The end of a transfer owned by the tasks (task context only): The interrupt receives the next command.
    ether_to_spi() didn't read the socket during the transfer, its interrupt (Sn_IR) is still set and INTn makes no new
    falling edge: The read is requested again (Q1). */
void spi_rx_resume(void) {
    hw_set_bits(&spi_get_hw(SPI_ID)->imsc, SPI_SSPIMSC_RXIM_BITS);
    seg_spi_e2u_retrigger();
}

// A transfer is owned by the tasks: The master can't read the staged data meanwhile
uint8_t spi_xfer_owned(void) {
    return spi_handover || !(spi_get_hw(SPI_ID)->imsc & SPI_SSPIMSC_RXIM_BITS);
}

// seg.c: The data socket was opened again, the staged data of the previous session is dropped by spi_data_transfer_task
void spi_e2u_drop_request(void) {
    spi_drop_req = 1;
    xSemaphoreGive(seg_spi_pending_sem);
}

// The interrupt hands the transfer over: spi_data_transfer_task owns it, the interrupt doesn't receive until spi_rx_resume()
static void spi_handover_to_task(spi_slave_state_t state, signed portBASE_TYPE *woken) {
    spi_rx_mask();
    current_state = state;
    spi_handover = 1;
    xSemaphoreGiveFromISR(seg_spi_pending_sem, woken);
}

void on_spi_rx(void) {
    //uartRxByte: // 1-byte character variable for UART Interrupt request handler
    uint8_t received_byte = 0;
    signed portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
    static uint8_t length_bytes[2]; // Temporary buffer for length bytes
    // Against the check and the reset of spi_reset_process() on the other core
    UBaseType_t saved_status = taskENTER_CRITICAL_FROM_ISR();

    while (!spi_handover && spi_is_readable(SPI_ID)) {
        received_byte = spi_get_hw(SPI_ID)->dr;
        switch (current_state) {
        case STATE_COMMAND:
            command = received_byte;
            dummy_count = 0; // The count of the previous command may remain
            //printf("command = 0x%X\r\n", command);
            if (command == SPI_MASTER_WRITE_CMD) {
                // The data is not accepted before the connection password authentication.
                // TCP mixed mode: The data without a session is needed to open the client connection.
                if (check_serial_store_permitted(received_byte) && (seg_peer_authorized() || (get_device_status() == ST_OPEN))) { // ret: [0] not permitted / [1] permitted
                    current_state = STATE_LENGTH;
                    length_index = 0;
                } else {
                    spi_handover_to_task(STATE_NACK, &xHigherPriorityTaskWoken);
                }
            } else if (command == SPI_MASTER_READ_LEN_CMD) {
                current_state = STATE_DUMMY;
            } else if ((command > 0x40) && (command < 0x5b)) { //'A' ~ 'Z'
                current_state = STATE_ATCMD;
                atcmd_bytes[0] = received_byte;     // The index of the previous command may remain
                atcmd_index = 1;
            }
            //printf("0 current_state = %d\r\n", current_state);
            break;

        case STATE_LENGTH:
            length_bytes[length_index++] = received_byte;
            if (length_index == 2) {
                //data_length = (length_bytes[0] << 8) | length_bytes[1];
                data_length = length_bytes[0] | (length_bytes[1] << 8);
                length_index = 0;
                if ((data_length == 0) || (data_length > DATA_BUF_SIZE)) {
                    //printf("Error: Data length too large\n");
                    spi_handover_to_task(STATE_NACK, &xHigherPriorityTaskWoken);
                } else {
                    //printf("data_length = %d\r\n", data_length);
                    current_state = STATE_DUMMY;
                }
            }
            //printf("1 current_state = %d\r\n", current_state);
            break;

        case STATE_DUMMY:
            if (received_byte == SPI_DUMMY) {
                dummy_count++;
                if ((command == SPI_MASTER_WRITE_CMD && dummy_count == 1) ||
                        (command == SPI_MASTER_READ_LEN_CMD && dummy_count == 3)) {
                    dummy_count = 0;
                    spi_handover_to_task((command == SPI_MASTER_WRITE_CMD) ? STATE_SLAVE_DATA_READ : STATE_SLAVE_DATA_WRITE, &xHigherPriorityTaskWoken);
                }
            } else {
                //printf("Invalid Dummy Byte: 0x%02X\n", received_byte);
                spi_handover_to_task(STATE_NACK, &xHigherPriorityTaskWoken);
            }
            //printf("2 current_state = %d\r\n", current_state);
            break;

        case STATE_ATCMD:
            if (atcmd_index < SPI_ATCMD_HEADER_SIZE) {
                atcmd_bytes[atcmd_index++] = received_byte;
            }
            if (atcmd_index >= SPI_ATCMD_HEADER_SIZE) {
                atcmd_index = 0;
                spi_handover_to_task(STATE_ATCMD, &xHigherPriorityTaskWoken);
            }
            break;

        default:
            //printf("Invalid State current_state = %d recv = 0x%02X\n", current_state, received_byte);
            current_state = STATE_COMMAND;
            break;
        }
    }
    taskEXIT_CRITICAL_FROM_ISR(saved_status);
}

/*  The FIFOs can't be cleared without the reset of the block.
    The bytes of the abandoned transfer must not be sent in the next transfer.
    The mask of the interrupt is kept: The transfer is still owned by the task which resumes the interrupt. */
static void spi_slave_flush(void) {
    uint32_t imsc = spi_get_hw(SPI_ID)->imsc;

    spi_deinit(SPI_ID);
    spi_init(SPI_ID, spi_clock);
    spi_set_slave(SPI_ID, true);
    spi_get_hw(SPI_ID)->imsc = imsc;
}

/*  spi_write_blocking() of the SDK with the time limit, the received bytes are dropped.
    Return: false when the master stopped the clock, the FIFOs are flushed */
static bool __no_inline_not_in_flash_func(spi_slave_write)(const uint8_t *src, uint16_t len) {
    uint32_t last = time_us_32();

    for (uint16_t i = 0; i < len;) {
        if (spi_is_writable(SPI_ID)) {
            spi_get_hw(SPI_ID)->dr = (uint32_t)src[i++];
            last = time_us_32();
        } else if ((time_us_32() - last) > SPI_XFER_IDLE_TIMEOUT_US) {
            spi_slave_flush();
            return false;
        }
    }
    // Wait for shifting to finish, every byte clocked by the master is received (the progress of the transfer)
    while (spi_is_busy(SPI_ID)) {
        if (spi_is_readable(SPI_ID)) {
            (void)spi_get_hw(SPI_ID)->dr;
            last = time_us_32();
        } else if ((time_us_32() - last) > SPI_XFER_IDLE_TIMEOUT_US) {
            spi_slave_flush();
            return false;
        }
    }
    while (spi_is_readable(SPI_ID)) {
        (void)spi_get_hw(SPI_ID)->dr;
    }
    // Don't leave overrun flag set
    spi_get_hw(SPI_ID)->icr = SPI_SSPICR_RORIC_BITS;
    return true;
}

/*  spi_read_blocking() of the SDK (repeated TX data 0x00) with the time limit.
    Return: false when the master stopped the clock (the FIFOs are flushed), or when received bytes were lost
    (RX FIFO overrun, spi_rx_overrun): The bytes of the master would be shifted, the data is not valid. */
static bool __no_inline_not_in_flash_func(spi_slave_read)(uint8_t *dst, uint16_t len) {
    uint16_t rx_remaining = len;
    uint16_t tx_remaining = len;
    uint32_t last = time_us_32();

    spi_rx_overrun = 0;
    spi_get_hw(SPI_ID)->icr = SPI_SSPICR_RORIC_BITS;
    while (rx_remaining || tx_remaining) {
        if (tx_remaining && (rx_remaining < tx_remaining + SPI_FIFO_DEPTH) && spi_is_writable(SPI_ID)) {
            spi_get_hw(SPI_ID)->dr = 0x00;
            --tx_remaining;
        }
        if (rx_remaining && spi_is_readable(SPI_ID)) {
            *dst++ = (uint8_t)spi_get_hw(SPI_ID)->dr;
            --rx_remaining;
            last = time_us_32();
        } else if ((time_us_32() - last) > SPI_XFER_IDLE_TIMEOUT_US) {
            spi_slave_flush();
            return false;
        }
    }
    if (spi_get_hw(SPI_ID)->ris & SPI_SSPRIS_RORRIS_BITS) {
        spi_get_hw(SPI_ID)->icr = SPI_SSPICR_RORIC_BITS;
        spi_rx_overrun = 1;
        return false;
    }
    return true;
}

static bool spi_send_header(uint8_t code) {
    uint8_t header[4];
    header[0] = code;
    header[1] = SPI_DUMMY;
    header[2] = SPI_DUMMY;
    header[3] = SPI_DUMMY;

    return spi_slave_write(header, 4);
}

/*  ACK, then the data of the master. Return: false when the master stopped the clock, or when received bytes were lost.
    spi_rx_overrun belongs to this transfer only: Without the read (ACK not clocked) an earlier overrun doesn't send NACK (Q2). */
static bool spi_ack_read(uint8_t *dst, uint16_t len) {
    spi_rx_overrun = 0;
    return spi_send_header(SPI_ACK) && spi_slave_read(dst, len);
}

void platform_spi_write(uint8_t *data, uint16_t data_len) {
    (void)spi_slave_write(data, data_len);
}

void platform_spi_read(uint8_t *data, uint16_t data_len) {
    (void)spi_slave_read(data, data_len);
}

void platform_spi_write_dma(uint8_t *data, uint16_t data_len) {
    spi_slave_write_dma(data, data_len);
}

void platform_spi_read_dma(uint8_t *data, uint16_t data_len) {
    spi_slave_read_dma(data, data_len);
}

void platform_spi_transfer(uint8_t *write_data, uint8_t *read_data, uint16_t data_len) {
    spi_write_read_blocking(SPI_ID, write_data, read_data, data_len);
}

/*  The interface is reset to the idle state: The staged data is dropped, the state of the interrupt is cleared, the block
    is reset and the interrupt receives again. Only by spi_reset_process(), when no transfer is owned by the tasks.
    u2e_size is never changed: A write of the master is always answered by seg_u2e_task (F-01). */
static void platform_spi_reset(void) {
    spi_rx_mask();
    taskENTER_CRITICAL();
    current_state = STATE_COMMAND;
    atcmd_index = 0;
    length_index = 0;
    dummy_count = 0;
    spi_handover = 0;
    e2u_size = 0;
    GPIO_Output_Set(DATA0_SPI_INT_PIN);
    taskEXIT_CRITICAL();

    spi_deinit(SPI_ID);
    spi_init(SPI_ID, spi_clock);
    spi_set_slave(SPI_ID, true);
    spi_rx_resume();
}

// Called once at the initialization: The NVIC of this core receives SPI0_IRQ, it is never changed (see spi_rx_resume())
void DATA0_SPI_Configuration(uint32_t main_clock) {
    spi_clock = spi_init(SPI_ID, main_clock / 20);
    spi_set_slave(SPI_ID, true);

    gpio_init(DATA0_SPI_SCK_PIN);
    gpio_init(DATA0_SPI_RX_PIN);
    gpio_init(DATA0_SPI_TX_PIN);
    gpio_init(DATA0_SPI_CSn_PIN);
    //gpio_init(DATA0_SPI_INT_PIN);

    gpio_set_function(DATA0_SPI_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(DATA0_SPI_RX_PIN, GPIO_FUNC_SPI);
    gpio_set_function(DATA0_SPI_TX_PIN, GPIO_FUNC_SPI);
    gpio_set_function(DATA0_SPI_CSn_PIN, GPIO_FUNC_SPI);
    //GPIO_Configuration(DATA0_SPI_INT_PIN, IO_OUTPUT, IO_PULLUP);
    //GPIO_Output_Set(DATA0_SPI_INT_PIN);

    // Make the SPI pins available to picotool
    bi_decl(bi_4pins_with_func(DATA0_SPI_SCK_PIN, DATA0_SPI_RX_PIN, DATA0_SPI_TX_PIN, DATA0_SPI_CSn_PIN, GPIO_FUNC_SPI));

    irq_set_exclusive_handler(SPI0_IRQ, on_spi_rx);
    irq_set_enabled(SPI0_IRQ, true);
    spi_get_hw(SPI_ID)->imsc = SPI_SSPIMSC_RXIM_BITS; // RX interrupt

    dma_tx = dma_claim_unused_channel(true);
    dma_rx = dma_claim_unused_channel(true);

    dma_channel_config_tx = dma_channel_get_default_config(dma_tx);
    channel_config_set_transfer_data_size(&dma_channel_config_tx, DMA_SIZE_8);
    if (SPI_ID == spi0) {
        channel_config_set_dreq(&dma_channel_config_tx, DREQ_SPI0_TX);
    } else if (SPI_ID == spi1) {
        channel_config_set_dreq(&dma_channel_config_tx, DREQ_SPI1_TX);
    }

    channel_config_set_read_increment(&dma_channel_config_tx, true);
    channel_config_set_write_increment(&dma_channel_config_tx, false);

    // We set the inbound DMA to transfer from the SPI receive FIFO to a memory buffer paced by the SPI RX FIFO DREQ
    // We coinfigure the read address to remain unchanged for each element, but the write
    // address to increment (so data is written throughout the buffer)
    dma_channel_config_rx = dma_channel_get_default_config(dma_rx);
    channel_config_set_transfer_data_size(&dma_channel_config_rx, DMA_SIZE_8);
    if (SPI_ID == spi0) {
        channel_config_set_dreq(&dma_channel_config_rx, DREQ_SPI0_RX);
    } else if (SPI_ID == spi1) {
        channel_config_set_dreq(&dma_channel_config_rx, DREQ_SPI1_RX);
    }
    //channel_config_set_dreq(&dma_channel_config_tx, spi_get_dreq(SPI_ID, false));
    channel_config_set_read_increment(&dma_channel_config_rx, false);
    channel_config_set_write_increment(&dma_channel_config_rx, true);

    if (spi_reset_timer == NULL) {
        // Create a timer to reset the SPI state after a timeout
        spi_reset_timer = xTimerCreate("spi_reset_timer", SPI_RESET_TIMEOUT_MS / portTICK_PERIOD_MS, pdFALSE, NULL, spi_reset_timer_callback);
    }
}

static void spi_slave_read_dma(uint8_t *pBuf, uint16_t len) {
    //dma_channel_wait_for_finish_blocking(dma_rx);

    dma_channel_configure(dma_rx, &dma_channel_config_rx,
                          pBuf,                      // write address
                          &spi_get_hw(SPI_ID)->dr, // read address
                          len,                       // element count (each element is of size transfer_data_size)
                          true);                    // don't start yet

    //dma_start_channel_mask(1u << dma_rx);
    dma_channel_wait_for_finish_blocking(dma_rx);
    //while(spi_is_busy(SPI_ID));
}

static void spi_slave_write_dma(uint8_t *pBuf, uint16_t len) {
    dma_channel_configure(dma_tx, &dma_channel_config_tx,
                          &spi_get_hw(SPI_ID)->dr, // write address
                          pBuf,                      // read address
                          len,                       // element count (each element is of size transfer_data_size)
                          true);                    // don't start yet

    //dma_start_channel_mask(1u << dma_tx);
    dma_channel_wait_for_finish_blocking(dma_tx);
    while (spi_is_busy(SPI_ID));

}

// Nothing is staged: The INT pin is high, the next staged data makes a falling edge. With the commit of the staging (seg.c).
static void spi_int_idle(void) {
    taskENTER_CRITICAL();
    if (e2u_size == 0) {
        GPIO_Output_Set(DATA0_SPI_INT_PIN);
    }
    taskEXIT_CRITICAL();
}

/*  The end of a transfer of the tasks which used the INT pin (the zero length response, the AT response of segcp): INT is
    high before the resume, the data staged after the resume (spi_rx_resume() requests the read) keeps its falling edge (L1). */
void spi_int_idle_resume(void) {
    spi_int_idle();
    spi_rx_resume();
}

/*  The requests of spi_reset_timer and of seg.c, between the transfers of this task.
    - Drop request: The socket was opened again, the staged data of the previous session is not given.
    - Expiry: The master didn't read the staged data in time: dropped and the interface reset. Not while a transfer is owned by
      the tasks (hand-over, the answer of a write, the AT response): the master can't read meanwhile, checked again later.
      A stale expiry doesn't drop newer data (seg_e2u_spi_expired()).
    The check and the mask of the interrupt are atomic against the hand-over of the interrupt (taskENTER_CRITICAL_FROM_ISR).
    Without staged data the INT pin is high again. After the drop the socket is read again (Q1, see spi_rx_resume()). */
static void spi_reset_process(void) {
    uint8_t reset = 0;
    uint8_t restart = 0;
    uint8_t dropped = 0;

    if (!spi_reset_req && !spi_drop_req) {
        return;
    }
    taskENTER_CRITICAL();
    if (spi_drop_req) {
        spi_drop_req = 0;
        e2u_size = 0;
        dropped = 1;
    }
    if (spi_reset_req) {
        spi_reset_req = 0;
        if (spi_xfer_owned()) {
            restart = 1;
        } else if (seg_e2u_spi_expired()) {
            spi_rx_mask();      // No hand-over until the reset is done
            reset = 1;
        } else if (e2u_size != 0) {
            restart = 1;        // Newer data, or the time started again after the answer of a write
        }
    }
    if (e2u_size == 0) {
        GPIO_Output_Set(DATA0_SPI_INT_PIN);
    }
    taskEXIT_CRITICAL();

    if (dropped) {
        seg_spi_e2u_retrigger();
    }
    if (reset) {
        platform_spi_reset();
        seg_e2u_consumed();     // The next data of the socket is given
    }
    if (restart) {
        xTimerStart(spi_reset_timer, 0);
    }
}

void spi_data_transfer_task(void *argument) {
    uint8_t header[4] = {SPI_SLAVE_WRITE_LEN_CMD, 0x00, 0x00, SPI_DUMMY};   // No data to read: the length 0
    bool ok;

    while (1) {
        //printf("spi_data_transfer_task current_state = %d\r\n", current_state);
        xSemaphoreTake(seg_spi_pending_sem, portMAX_DELAY);
        // Only a hand-over of the interrupt is a transfer: A request alone doesn't touch the state of the interrupt
        if (spi_handover) {
            spi_handover = 0;
            switch (current_state) {
            case STATE_SLAVE_DATA_WRITE:
                xTimerStop(spi_reset_timer, 0);

                if (e2u_size) {
                    vTaskEnterCritical();
                    platform_spi_write(get_data_buffer_ptr(), e2u_size + 4);
                    vTaskExitCritical();
                    //platform_spi_write_dma(get_data_buffer_ptr(), e2u_size + 4);
                    taskENTER_CRITICAL();   // With the commit of the staging: The next data makes a new falling edge
                    e2u_size = 0;
                    GPIO_Output_Set(DATA0_SPI_INT_PIN);
                    taskEXIT_CRITICAL();
                    current_state = STATE_COMMAND;
                    spi_rx_resume();
                    seg_e2u_consumed();     // The next data of the socket
                } else {
                    vTaskEnterCritical();
                    platform_spi_write(header, 4);
                    vTaskExitCritical();
                    //platform_spi_write_dma(header, 4);
                    current_state = STATE_COMMAND;
                    spi_int_idle_resume();
                }
                break;

            case STATE_SLAVE_DATA_READ:
#if 1
                vTaskEnterCritical();
                ok = spi_ack_read(g_send_buf, data_length);
                //platform_spi_read_dma(g_send_buf, data_length);
                vTaskExitCritical();
#endif
                current_state = STATE_COMMAND;
                if (ok) {
                    // The final ACK / NACK is sent by seg_u2e_task, it resumes the interrupt
                    u2e_size = data_length;
                    xSemaphoreGive(seg_u2e_sem);
                } else {
                    // The master stopped the clock, or bytes were lost: The data is not sent (NACK when the master still clocks)
                    if (spi_rx_overrun) {
                        spi_send_nack();
                    }
                    seg_spi_write_released();   // Before the resume: An expiry after it sees the new time (L2)
                    spi_rx_resume();
                }
                break;

            case STATE_ATCMD:
                memset(gSEGCPSERIALREQ, 0x00, CONFIG_BUF_SIZE);
                if (memcmp((const uint8_t *)atcmd_bytes + 2, SEGCP_DELIMETER, 2)) {
                    atcmd_size = atcmd_bytes[2] | (atcmd_bytes[3] << 8);
                    // Command (2) + parameter + null terminator
                    if ((atcmd_size == 0) || (atcmd_size > CONFIG_BUF_SIZE - 3)) {
                        spi_send_nack();
                        current_state = STATE_COMMAND;
                        spi_rx_resume();
                        break;
                    }
                    memcpy(gSEGCPSERIALREQ, (const uint8_t *)atcmd_bytes, 2);
                    //platform_spi_read_dma(gSEGCPSERIALREQ + 2, atcmd_size);
                    vTaskEnterCritical();
                    ok = spi_ack_read(gSEGCPSERIALREQ + 2, atcmd_size);
                    vTaskExitCritical();
                    if (!ok) {
                        // The master stopped the clock, or bytes were lost: The command is not processed (SET / WRITE privilege)
                        if (spi_rx_overrun) {
                            spi_send_nack();
                        }
                        memset(gSEGCPSERIALREQ, 0x00, CONFIG_BUF_SIZE);
                        current_state = STATE_COMMAND;
                        spi_rx_resume();
                        break;
                    }
                    atcmd_size += 2;
                    gSEGCPSERIALREQ[atcmd_size] = 0;
                } else {
                    memcpy(gSEGCPSERIALREQ, (const uint8_t *)atcmd_bytes, SPI_ATCMD_HEADER_SIZE);
                }
                current_state = STATE_COMMAND;
                xSemaphoreGive(segcp_uart_sem);     // segcp answers, then resumes the interrupt
                break;

            case STATE_NACK:
                spi_send_nack();
                current_state = STATE_COMMAND;
                spi_rx_resume();
                break;

            default:
                break;
            }
        }
        spi_reset_process();
    }
}

void spi_send_ack(void) {
    //PRT_INFO("Send ACK\r\n");
    (void)spi_send_header(SPI_ACK);
}

void spi_send_nack(void) {
    //PRT_INFO("Send NACK\r\n");
    (void)spi_send_header(SPI_NACK);
}

void spi_reset_timer_callback(TimerHandle_t xTimer) {
    // Reset the SPI interface: Done by spi_data_transfer_task, the timer task must not reset a transfer
    //PRT_INFO("SPI reset due to timeout\r\n");
    spi_reset_req = 1;
    xSemaphoreGive(seg_spi_pending_sem);
}
