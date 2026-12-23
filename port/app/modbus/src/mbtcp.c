#include <string.h>
#include "socket.h"
#include "mbrtu.h"
#include "mb.h"
#include "mbcrc.h"
#include "mbascii.h"
#include "common.h"
#include "ConfigData.h"
#include "port_common.h"
#include "seg.h"
#include "dnsHandler.h"

#define MB_TCP_BUF_SIZE     ( 256 + 7 ) /* Must hold a complete Modbus TCP frame. */

extern xSemaphoreHandle seg_e2u_sem;

/* ----------------------- Defines ------------------------------------------*/

/* ----------------------- MBAP Header --------------------------------------*/
/*

    <------------------------ MODBUS TCP/IP ADU(1) ------------------------->
                <----------- MODBUS PDU (1') ---------------->
    +-----------+---------------+------------------------------------------+
    | TID | PID | Length | UID  |Code | Data                               |
    +-----------+---------------+------------------------------------------+
    |     |     |        |      |
    (2)   (3)   (4)      (5)    (6)

    (2)  ... MB_TCP_TID          = 0 (Transaction Identifier - 2 Byte)
    (3)  ... MB_TCP_PID          = 2 (Protocol Identifier - 2 Byte)
    (4)  ... MB_TCP_LEN          = 4 (Number of bytes - 2 Byte)
    (5)  ... MB_TCP_UID          = 6 (Unit Identifier - 1 Byte)
    (6)  ... MB_TCP_FUNC         = 7 (Modbus Function Code)

    (1)  ... Modbus TCP/IP Application Data Unit
    (1') ... Modbus Protocol Data Unit
*/
#define MB_TCP_TID1         0
#define MB_TCP_TID2         1
#define MB_TCP_PID          2
#define MB_TCP_LEN          4
#define MB_TCP_UID          6
#define MB_TCP_FUNC         7

#define MB_UDP_CRC16_SIZE   2

#define MB_TCP_PROTOCOL_ID  0   /* 0 = Modbus Protocol */

#define MB_TCP_STALL_MS     5000 /* The frame was stopped in the middle, the boundary is not reliable any more */

#define MB_UDP_PEER_TIME_MS 5000 /* The response can be delayed or repeated by the retransmission */
#define MB_TCP_LEN_MIN      2   /* UID + Function code */
#define MB_TCP_LEN_MAX      254 /* UID + PDU(253) */
#define MB_TCP_ADU_SIZE_MIN (MB_TCP_UID + MB_TCP_LEN_MIN)   /* 8 */
#define MB_TCP_ADU_SIZE_MAX (MB_TCP_UID + MB_TCP_LEN_MAX)   /* 260, the RTU CRC is added in aucTCPBuf */

uint8_t mbTCPtid1, mbTCPtid2;
static uint8_t    aucTCPBuf[MB_TCP_BUF_SIZE];

volatile uint8_t* pucRTUBufferCur;
volatile uint16_t usRTUBufferPos;

extern volatile uint8_t* pucASCIIBufferCur;
extern volatile uint16_t usASCIIBufferPos;

static uint8_t    aucRcvBuf[MB_TCP_ADU_SIZE_MAX];      /* TCP stream reassembly / UDP datagram */
static uint16_t   usRcvLen;
static bool       bRcvDiscard;                         /* Invalid MBAP header, wait for the new session */
static uint32_t   ulRcvSession;
static volatile uint32_t ulSessionCnt;
static TickType_t xRcvTick;                            /* The last progress of the reassembly */

/* The peer of the last UDP request. The response is sent to the requester, the configuration data is not changed. */
static uint8_t    aucUDPPeerIP[4];
static uint16_t   usUDPPeerPort;
static bool       bUDPPeerValid;
static TickType_t xUDPPeerTick;                        /* The time of the last UDP request */

static void mbUDPSetPeer(const uint8_t * pucIP, uint16_t usPort) {
    taskENTER_CRITICAL();
    memcpy(aucUDPPeerIP, pucIP, sizeof(aucUDPPeerIP));
    usUDPPeerPort = usPort;
    bUDPPeerValid = TRUE;
    xUDPPeerTick = xTaskGetTickCount();
    taskEXIT_CRITICAL();
}

/*  Get the destination of the frame received from the serial: The requester, or the remote host when there is no recent request.
    DNS (T-0608): The address resolved for the current name, never an old one.
    Return: FALSE, no destination (the name is not resolved yet), the frame is dropped */
bool mbUDPGetDest(uint8_t * pucIP, uint16_t * pusPort) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    static const uint8_t aucZeroIP[4] = {0, };
    uint8_t aucRemoteIP[4];
    bool bRemote = TRUE;
    bool bRet = TRUE;

    TickType_t xNow;

    if (network_connection->dns_use == ENABLE) {
        bRemote = (dns_resolver_get(aucRemoteIP) != 0);
    } else {
        memcpy(aucRemoteIP, network_connection->remote_ip, sizeof(aucRemoteIP));
    }

    taskENTER_CRITICAL();
    xNow = xTaskGetTickCount(); // The peer may be set just before the critical section
    if ((bUDPPeerValid && ((xNow - xUDPPeerTick) < pdMS_TO_TICKS(MB_UDP_PEER_TIME_MS))) || (bRemote && !memcmp(aucRemoteIP, aucZeroIP, sizeof(aucZeroIP)))) {
        memcpy(pucIP, aucUDPPeerIP, sizeof(aucUDPPeerIP));
        *pusPort = usUDPPeerPort;
    } else {
        if (bRemote) {
            memcpy(pucIP, aucRemoteIP, sizeof(aucRemoteIP));
            *pusPort = network_connection->remote_port;
        } else {
            bRet = FALSE;
        }
        bUDPPeerValid = FALSE;
    }
    taskEXIT_CRITICAL();
    return bRet;
}

/* Called when the TCP session is established. The remained data of the previous session must not be reused. */
void mbTCPSessionStart(void) {
    ulSessionCnt++;
    mbRTURetryCancel();     /* The request of the previous session is not sent again */
}

/* Check the fields of the MBAP header: Protocol ID and Length (UID + PDU) */
static bool mbTCPHeaderCheck(const uint8_t * pucHeader) {
    uint16_t usPID = (pucHeader[MB_TCP_PID] << 8U) | pucHeader[MB_TCP_PID + 1];
    uint16_t usLen = (pucHeader[MB_TCP_LEN] << 8U) | pucHeader[MB_TCP_LEN + 1];

    return (usPID == MB_TCP_PROTOCOL_ID) && (usLen >= MB_TCP_LEN_MIN) && (usLen <= MB_TCP_LEN_MAX);
}

static uint16_t mbTCPFrameSize(const uint8_t * pucHeader) {
    return (uint16_t)(MB_TCP_UID + ((pucHeader[MB_TCP_LEN] << 8U) | pucHeader[MB_TCP_LEN + 1]));
}

/* Read and drop the data in the socket buffer */
static void mbTCPDiscard(uint8_t sock) {
    uint16_t len;

    while ((len = getSn_RX_RSR(sock)) > 0) {
        if (len > sizeof(aucRcvBuf)) {
            len = sizeof(aucRcvBuf);
        }
        if (recv(sock, aucRcvBuf, len) <= 0) {
            break;
        }
    }
}

/* The frame boundary is lost: Drop the received data and close the connection without waiting */
static void mbStreamClose(uint8_t sock) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);

    usRcvLen = 0;
    bRcvDiscard = TRUE;
    mbTCPDiscard(sock);
    if ((network_connection->working_mode == TCP_CLIENT_MODE) ||
            (network_connection->working_mode == TCP_SERVER_MODE) ||
            (network_connection->working_mode == TCP_MIXED_MODE)) {
        setSn_CR(sock, Sn_CR_DISCON);
        while (getSn_CR(sock));
    }
}

/* One datagram is one frame */
static bool mbUDPGet(uint8_t sock, uint16_t * usLength) {
    uint8_t  peerip[4] = {0, };
    uint8_t  tmp[4];
    uint16_t peerport = 0;
    uint16_t remain = 0;
    int32_t  len;

    len = recvfrom(sock, aucRcvBuf, sizeof(aucRcvBuf), peerip, &peerport);
    if (len <= 0) {
        return FALSE;
    }

    /* Drop the rest of the datagram, it can't be a Modbus frame */
    getsockopt(sock, SO_REMAINSIZE, (void *)&remain);
    if (remain > 0) {
        while (remain > 0) {
            if (recvfrom(sock, aucRcvBuf, (remain > sizeof(aucRcvBuf)) ? sizeof(aucRcvBuf) : remain, tmp, &peerport) <= 0) {
                break;
            }
            getsockopt(sock, SO_REMAINSIZE, (void *)&remain);
        }
        return FALSE;
    }

    if ((len < MB_TCP_ADU_SIZE_MIN) || !mbTCPHeaderCheck(aucRcvBuf) || (len != mbTCPFrameSize(aucRcvBuf))) {
        return FALSE;
    }

    mbUDPSetPeer(peerip, peerport);

    *usLength = (uint16_t)len;
    return TRUE;
}

/* The frame may be divided into several segments, or one segment may have several frames */
static bool mbStreamGet(uint8_t sock, uint16_t * usLength) {
    uint16_t len;
    uint16_t need;
    int32_t  rlen;

    while ((len = getSn_RX_RSR(sock)) > 0) {
        if (ulRcvSession != ulSessionCnt) {
            ulRcvSession = ulSessionCnt;
            usRcvLen = 0;
            bRcvDiscard = FALSE;
        }

        if (bRcvDiscard) {
            mbTCPDiscard(sock);
            return FALSE;
        }

        if ((usRcvLen > 0) && ((xTaskGetTickCount() - xRcvTick) > pdMS_TO_TICKS(MB_TCP_STALL_MS))) {
            mbStreamClose(sock);
            return FALSE;
        }

        need = (usRcvLen < MB_TCP_FUNC) ? MB_TCP_FUNC : mbTCPFrameSize(aucRcvBuf);
        need -= usRcvLen;
        if (len > need) {
            len = need;
        }

        rlen = recv(sock, &aucRcvBuf[usRcvLen], len);
        if (rlen <= 0) {
            return FALSE;
        }
        usRcvLen += (uint16_t)rlen;
        xRcvTick = xTaskGetTickCount();

        if (usRcvLen < MB_TCP_FUNC) {
            continue;
        }

        if (!mbTCPHeaderCheck(aucRcvBuf)) {
            mbStreamClose(sock);
            return FALSE;
        }

        if (usRcvLen == mbTCPFrameSize(aucRcvBuf)) {
            *usLength = usRcvLen;
            usRcvLen = 0;
            return TRUE;
        }
    }

    return FALSE;
}

static bool mbTCPGet(uint8_t sock, uint8_t ** ppucMBTCPFrame, uint16_t * usTCPLength) {
    struct __network_connection *network_connection = (struct __network_connection *) & (get_DevConfig_pointer()->network_connection);
    uint16_t reg_val = SIK_RECEIVED & 0x00FF;
    uint32_t session = seg_get_session();
    bool     ret;

    /* The socket is not closed or opened by seg_task during the read (T-0706) */
    if (!seg_rx_lock(SEG_RX_LOCK_WAIT_MS)) {
        xSemaphoreGive(seg_e2u_sem);    /* Read by the next call */
        return FALSE;
    }
    if (session != seg_get_session()) {
        seg_rx_unlock();
        return FALSE;
    }

    /* The interrupt has to be cleared before reading, otherwise the data received in the meantime is not notified */
    ctlsocket(sock, CS_CLR_INTERRUPT, (void *)&reg_val);

    if (getSn_RX_RSR(sock) == 0) {
        seg_rx_unlock();
        return FALSE;
    }

    if (network_connection->working_mode == UDP_MODE) {
        do {
            ret = mbUDPGet(sock, usTCPLength);
        } while ((ret == FALSE) && (getSn_SR(sock) == SOCK_UDP) && (getSn_RX_RSR(sock) > 0));
    } else {
        ret = mbStreamGet(sock, usTCPLength);
    }
    if ((ret != FALSE) && (session != seg_get_session())) {
        ret = FALSE;    /* The session ended during the read: The frame is not used */
    }
    seg_rx_unlock();

    if (ret != FALSE) {
        mbRTURetryCancel();     /* The last request in this buffer can't be sent again any more */
        memcpy(aucTCPBuf, aucRcvBuf, *usTCPLength);
        *ppucMBTCPFrame = &aucTCPBuf[0];
    }

    return ret;
}

static bool mbTCPPackage(uint8_t sock, uint8_t* pucRcvAddress, uint8_t** ppucFrame, uint16_t * pusLength) {
    uint8_t		*pucMBTCPFrame;
    uint16_t	usLength;

    if (mbTCPGet(sock, &pucMBTCPFrame, &usLength) != FALSE) {
        /* The protocol ID and the length were checked by mbTCPGet() */
        if ((usLength >= MB_TCP_ADU_SIZE_MIN) && (usLength <= MB_TCP_ADU_SIZE_MAX)) {
            /*  Modbus TCP does not use any addresses. Fake the source address such
                that the processing part deals with this frame.
            */
            *pucRcvAddress = pucMBTCPFrame[MB_TCP_UID];
            mbTCPtid1 = pucMBTCPFrame[MB_TCP_TID1];
            mbTCPtid2 = pucMBTCPFrame[MB_TCP_TID2];

            *ppucFrame = &pucMBTCPFrame[MB_TCP_FUNC];
            *pusLength = usLength - MB_TCP_FUNC;
            return TRUE;
        }
    }
    return FALSE;
}

bool MBtcp2rtuFrame(uint8_t sock) {
    uint8_t pucRcvAddress;
    uint16_t pusLength;
    uint8_t* ppucFrame;
    uint16_t usCRC16;

    if (mbTCPPackage(sock, &pucRcvAddress, &ppucFrame, &pusLength) != FALSE) {
        pucRTUBufferCur = ppucFrame - 1;
        pucRTUBufferCur[MB_SER_PDU_ADDR_OFF] = (uint8_t)pucRcvAddress;
        usRTUBufferPos = pusLength + MB_RTU_ADDR_SIZE;
        usCRC16 = usMBCRC16((uint8_t *) pucRTUBufferCur, usRTUBufferPos);
        pucRTUBufferCur[usRTUBufferPos++] = (uint8_t)(usCRC16 & 0xFF);
        pucRTUBufferCur[usRTUBufferPos++] = (uint8_t)(usCRC16 >> 8);
        return TRUE;
    }

    return FALSE;
}

bool MBtcp2asciiFrame(uint8_t sock) {
    uint8_t pucRcvAddress;
    uint16_t pusLength;
    uint8_t* ppucFrame;
    uint8_t usLRC;

    if (mbTCPPackage(sock, &pucRcvAddress, &ppucFrame, &pusLength) != FALSE) {
        pucASCIIBufferCur = ppucFrame - 1;
        pucASCIIBufferCur[MB_SER_PDU_ADDR_OFF] = pucRcvAddress;

        usASCIIBufferPos = pusLength + MB_RTU_ADDR_SIZE;

        usLRC = prvucMBLRC((uint8_t *) pucASCIIBufferCur, usASCIIBufferPos);
        pucASCIIBufferCur[usASCIIBufferPos++] = usLRC;

        return TRUE;
    }
    return FALSE;
}

