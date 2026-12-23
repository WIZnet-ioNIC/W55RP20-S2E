#include "pico/stdlib.h"
#include "port_common.h"

#include "mb.h"
#include "mbtcp.h"
#include "mbrtu.h"
#include "mbascii.h"
#include "mbserial.h"

#include "uartHandler.h"
#include "socket.h"
#include "common.h"
#include "ConfigData.h"
#include "seg.h"

extern volatile uint8_t* pucASCIIBufferCur;
extern volatile uint16_t usASCIIBufferPos;

extern xSemaphoreHandle seg_e2u_sem;

static uint8_t *pucRTULastFrame;
static uint16_t usRTULastFrameLen;
static uint8_t ucRTURetryCnt;       /* Retransmissions of the last request: 0 on a new request, MB_RETRY_MAX once it is answered */
static uint64_t ullRTULastSendUs;   /* The last request (or its retransmission) was sent (time_us_64(), never wraps): It is sent
                                       again only in its response window. Read and written in the critical section only */

/* The request is written to the UART and its buffer is rewritten by seg_recv_task, the retransmission by seg_u2e_task
   (SMP: on the other core): One of them at a time. NULL: not created (not the RTU mode), not serialized */
static SemaphoreHandle_t xRTUTxLock;

/* The next request in the socket buffer waits for the response of the previous request, at most this time.
   The response window of the retransmission too. */
#define MB_RESPONSE_WAIT_MS     1000

/* The next request waits for the end of a retransmission at most this time, then it is read by the next call (waiting
   again). The longest frame (256 bytes) takes 2.1 ~ 2.4 s at 1200 bps, more than this time at 600 bps and below. */
#define MB_TX_LOCK_WAIT_MS      5000

/* The response waits for the free space of the TX buffer at most this time (the sockets are non-blocking) */
#define MB_SEND_WAIT_MS         1000

static volatile uint32_t ulResponseCnt;     /* Increased when a response is sent to the Ethernet */

/* The request and the response are processed by different tasks */
static void mbRTURetrySet(uint8_t count) {
    taskENTER_CRITICAL();
    ucRTURetryCnt = count;
    taskEXIT_CRITICAL();
}

/* The new request is sent now: It may be sent again in its response window */
static void mbRTURetryArm(uint8_t * frame, uint16_t len) {
    taskENTER_CRITICAL();
    pucRTULastFrame = frame;
    usRTULastFrameLen = len;
    ucRTURetryCnt = 0;
    ullRTULastSendUs = time_us_64();
    taskEXIT_CRITICAL();
}

/* The request was sent completely: The response window starts */
static void mbRTURetryWindowStart(void) {
    taskENTER_CRITICAL();
    ullRTULastSendUs = time_us_64();
    taskEXIT_CRITICAL();
}

/* Created once by start_task in the RTU mode, before the tasks */
void mbRTUTxLockInit(void) {
    if (xRTUTxLock == NULL) {
        xRTUTxLock = xSemaphoreCreateMutex();
    }
}

static bool mbRTUTxLock(TickType_t wait) {
    return (xRTUTxLock == NULL) || (xSemaphoreTake(xRTUTxLock, wait) == pdTRUE);
}

static void mbRTUTxUnlock(void) {
    if (xRTUTxLock != NULL) {
        xSemaphoreGive(xRTUTxLock);
    }
}

/* The last request is not sent again: Its buffer is written by the next request, or a new session started */
void mbRTURetryCancel(void) {
    mbRTURetrySet(MB_RETRY_MAX);
}

/*  Send the whole response to the TCP peer. SOCK_BUSY is retried without any lock, at most MB_SEND_WAIT_MS.
    Return: The sent length, or the negative error of send() */
static int32_t mbTCPSendAll(uint8_t sock, uint8_t * buf, uint16_t len) {
    TickType_t start = xTaskGetTickCount();
    uint16_t sent = 0;
    int32_t ret;

    while (sent < len) {
        ret = send(sock, buf + sent, len - sent);
        if (ret < 0) {
            return ret;
        }
        if (ret > 0) {
            sent += (uint16_t)ret;
        } else if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(MB_SEND_WAIT_MS)) {
            break;
        } else {
            vTaskDelay(1);
        }
    }
    return sent;
}

/* Two RTU frames must be separated by the silent interval, t3.5 (1.75ms or more) */
static void mbRTUFrameGap(void) {
    struct __serial_option *serial_option = (struct __serial_option *) & (get_DevConfig_pointer()->serial_option);
    uint32_t baud = baud_table[(serial_option->baud_rate < BAUD_TABLE_SIZE) ? serial_option->baud_rate : baud_115200];

    uart_tx_wait_blocking(UART_ID);
    vTaskDelay(pdMS_TO_TICKS((35 * 11 * 100) / baud) + 3);
}

/*  One call processes one frame: Request the next call when the socket buffer has more data.
    The response is paired with the last transaction ID, so the next request is sent after the response. */
static void mbTCPNextFrame(uint8_t sock, uint8_t unit_id, uint32_t response_cnt) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    TickType_t start = xTaskGetTickCount();

    // UDP: The request of another host must not take over the response
    if ((getSn_RX_RSR(sock) == 0) && (network_connection->working_mode != UDP_MODE)) {
        return;
    }

    if (unit_id != MB_ADDRESS_BROADCAST) {
        while ((ulResponseCnt == response_cnt) && ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(MB_RESPONSE_WAIT_MS))) {
            vTaskDelay(1);
        }
    }
    if (getSn_RX_RSR(sock) == 0) {
        return;
    }
    mbRTUFrameGap();
    xSemaphoreGive(seg_e2u_sem);
}

void mbTCPtoRTU(uint8_t sock) {
    uint32_t response_cnt = ulResponseCnt;
    uint8_t unit_id;

    // The buffer of the last request is rewritten (mbTCPGet) and the UART is written: Not during its retransmission.
    // The lock is not held while the response is awaited, the retransmission is sent in that time.
    if (!mbRTUTxLock(pdMS_TO_TICKS(MB_TX_LOCK_WAIT_MS))) {
        xSemaphoreGive(seg_e2u_sem);    // Read by the next call
        return;
    }
    if (MBtcp2rtuFrame(sock) == FALSE) {
        mbRTUTxUnlock();
        return;
    }
    unit_id = pucRTUBufferCur[MB_SER_PDU_ADDR_OFF];

    // Armed before the write: The response may be processed right after it
    mbRTURetryArm((uint8_t *)pucRTUBufferCur, usRTUBufferPos);

    while (usRTUBufferPos) {
        UART_write((uint8_t*)pucRTUBufferCur, 1);
        pucRTUBufferCur++;
        usRTUBufferPos--;
    }
    mbRTURetryWindowStart();
    mbRTUTxUnlock();

    mbTCPNextFrame(sock, unit_id, response_cnt);
}

/*  Called for every received frame which is not a valid response.
    The caller doesn't keep the count: The last request is sent again MB_RETRY_MAX times at most, and only within
    MB_RESPONSE_WAIT_MS after it (or its last retransmission) was sent. An old request is never sent again later. */
void mbRTURetransmit(void) {
    uint8_t *ptr = NULL;
    uint16_t len = 0;
    bool retry;

    // A new request is being read or written: The invalid frame belongs to the request it replaces, nothing is sent
    if (!mbRTUTxLock(0)) {
        return;
    }
    taskENTER_CRITICAL();
    retry = (ucRTURetryCnt < MB_RETRY_MAX) && ((time_us_64() - ullRTULastSendUs) < ((uint64_t)MB_RESPONSE_WAIT_MS * 1000u));
    if (retry) {
        ucRTURetryCnt++;
        ptr = pucRTULastFrame;
        len = usRTULastFrameLen;
    } else {
        ucRTURetryCnt = MB_RETRY_MAX;
    }
    taskEXIT_CRITICAL();

    if (retry) {
        while (len--) {
            UART_write((uint8_t*)ptr, 1);
            ptr++;
        }
        mbRTURetryWindowStart();
        mbRTUFrameGap();    // A next request written after the lock is separated from this frame by the silent interval
    }
    mbRTUTxUnlock();
}

int mbRTUtoTCP(uint8_t sock) {
    uint8_t dest_ip[4];
    uint16_t dest_port;

    if (MBrtu2tcpFrame() != FALSE) {
        switch (get_device_status()) {
        case ST_UDP :
            if (mbUDPGetDest(dest_ip, &dest_port)) {    // Not to an old address while the name is not resolved
                sendto(sock, (uint8_t*)pucTCPBufferCur, usTCPBufferPos, dest_ip, dest_port);
            }
            break;
        case ST_CONNECT:
            mbTCPSendAll(sock, (uint8_t*)pucTCPBufferCur, usTCPBufferPos);
            break;
        default:
            break;
        }
        ulResponseCnt++;
        mbRTURetrySet(MB_RETRY_MAX);   // The request is answered: it must not be sent again (e.g. a write)
        return TRUE;
    }
    return FALSE;
}

void mbTCPtoASCII(uint8_t sock) {
    uint8_t ucByte;
    uint8_t ucUnitId;
    uint32_t response_cnt = ulResponseCnt;

    if (MBtcp2asciiFrame(sock) != FALSE) {
        ucUnitId = pucASCIIBufferCur[MB_SER_PDU_ADDR_OFF];
        ucByte = MB_ASCII_START;
        UART_write(&ucByte, 1);

        while (usASCIIBufferPos) {
            ucByte = prvucMBBIN2CHAR((uint8_t) * pucASCIIBufferCur >> 4);
            UART_write(&ucByte, 1);

            ucByte = prvucMBBIN2CHAR((uint8_t) * pucASCIIBufferCur & 0x0F);
            UART_write(&ucByte, 1);

            pucASCIIBufferCur++;
            usASCIIBufferPos--;
        }
        ucByte = MB_ASCII_DEFAULT_CR;
        UART_write(&ucByte, 1);
        ucByte = MB_ASCII_DEFAULT_LF;
        UART_write(&ucByte, 1);

        mbTCPNextFrame(sock, ucUnitId, response_cnt);
    }
}

int mbASCIItoTCP(uint8_t sock) {
    uint8_t dest_ip[4];
    uint16_t dest_port;

    if (MBascii2tcpFrame() != FALSE) {
        switch (getSn_SR(sock)) {
        case SOCK_UDP :
            if (mbUDPGetDest(dest_ip, &dest_port)) {    // Not to an old address while the name is not resolved
                sendto(sock, (uint8_t*)pucTCPBufferCur, usTCPBufferPos, dest_ip, dest_port);
            }
            break;
        case SOCK_ESTABLISHED:
        case SOCK_CLOSE_WAIT:
            mbTCPSendAll(sock, (uint8_t*)pucTCPBufferCur, usTCPBufferPos);
            break;
        default:
            break;
        }
        ulResponseCnt++;
        return TRUE;
    }
    return FALSE;
}
