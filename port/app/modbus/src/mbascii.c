#include "pico/stdlib.h"
#include "mbascii.h"
#include "mbtcp.h"
#include "common.h"
#include "mbserial.h"

volatile uint8_t mb_state_ascii_finish;

#define MB_SER_PDU_SIZE_MIN     3       /*!< Minimum size of a Modbus ASCII frame. */
#define MB_SER_PDU_SIZE_MAX     DATA_BUF_SIZE - 7     /*!< Maximum size of a Modbus ASCII frame. */
#define MB_SER_PDU_SIZE_LRC     1       /*!< Size of LRC field in PDU. */
#define MB_SER_PDU_ADDR_OFF     0       /*!< Offset of slave address in Ser-PDU. */
#define MB_SER_PDU_PDU_OFF      1       /*!< Offset of Modbus-PDU in Ser-PDU. */

#define MB_ASCII_ADU_SIZE_MAX   255     /*!< Address + PDU(253) + LRC */
#define MB_ASCII_MBAP_SIZE      6       /*!< MBAP header in front of the address (unit ID) */

typedef enum {
    STATE_RX_IDLE,              /*!< Receiver is in idle state. */
    STATE_RX_RCV,               /*!< Frame is beeing received. */
    STATE_RX_END,
    STATE_RX_ERROR              /*!< If the frame is invalid. */
} eMBRcvState;



volatile uint8_t* pucASCIIBufferCur;
volatile uint16_t usASCIIBufferPos;

extern volatile uint8_t *pucTCPBufferCur;
extern volatile uint16_t usTCPBufferPos;

extern uint8_t g_send_buf[DATA_BUF_SIZE];
volatile uint8_t *ucASCIIBuf = g_send_buf + 7;

static eMBRcvState eRcvState;

/* The received frame, it must not share the position and the buffer with the transmission */
static volatile uint16_t usASCIIRcvPos;
static uint8_t aucASCIIRcvBuf[MB_ASCII_MBAP_SIZE + MB_ASCII_ADU_SIZE_MAX];

uint8_t prvucMBCHAR2BIN(uint8_t ucCharacter) {
    if ((ucCharacter >= '0') && (ucCharacter <= '9')) {
        return (uint8_t)(ucCharacter - '0');
    } else if ((ucCharacter >= 'A') && (ucCharacter <= 'F')) {
        return (uint8_t)(ucCharacter - 'A' + 0x0A);
    } else {
        return 0xFF;
    }
}


uint8_t prvucMBBIN2CHAR(uint8_t ucByte) {
    if (ucByte <= 0x09) {
        return (uint8_t)('0' + ucByte);
    } else if ((ucByte >= 0x0A) && (ucByte <= 0x0F)) {
        return (uint8_t)(ucByte - 0x0A + 'A');
    } else {
        /* Programming error. */
        //        assert( 0 );
    }
    return '0';
}


uint8_t prvucMBLRC(uint8_t * pucFrame, uint16_t usLen) {
    uint8_t           ucLRC = 0;  /* LRC char initialized */

    while (usLen--) {
        ucLRC += *pucFrame++;   /* Add buffer byte without carry */
    }

    /* Return twos complement */
    ucLRC = (uint8_t)(-((int8_t) ucLRC));

    return ucLRC;
}

static bool mbASCIIPackage(uint8_t * pucRcvAddress, uint8_t ** pucFrame, uint16_t * pusLength) {
    uint8_t * pucADU = &aucASCIIRcvBuf[MB_ASCII_MBAP_SIZE];
    uint16_t usADUSize = usASCIIRcvPos / 2;
    uint16_t count;
    uint8_t ucHigh;
    uint8_t ucLow;

    if ((usASCIIRcvPos % 2) || (usADUSize < MB_SER_PDU_SIZE_MIN) || (usADUSize > MB_ASCII_ADU_SIZE_MAX)) {
        return FALSE;
    }

    for (count = 0; count < usADUSize; count++) {
        ucHigh = prvucMBCHAR2BIN(ucASCIIBuf[count * 2]);
        ucLow = prvucMBCHAR2BIN(ucASCIIBuf[count * 2 + 1]);
        if ((ucHigh > 0x0F) || (ucLow > 0x0F)) {
            return FALSE;
        }
        pucADU[count] = (uint8_t)((ucHigh << 4) | ucLow);
    }

    if (prvucMBLRC(pucADU, usADUSize) == 0) {
        *pucRcvAddress = pucADU[MB_SER_PDU_ADDR_OFF];
        *pusLength = (uint16_t)(usADUSize - MB_SER_PDU_PDU_OFF - MB_SER_PDU_SIZE_LRC);
        *pucFrame = &pucADU[MB_SER_PDU_PDU_OFF];
        return TRUE;
    }

    return FALSE;
}

bool MBascii2tcpFrame(void) {
    uint8_t pucRcvAddress;
    uint16_t pusLength;
    uint8_t* ppucFrame;

    if (mbASCIIPackage(&pucRcvAddress, &ppucFrame, &pusLength) != FALSE) {

        pucTCPBufferCur = ppucFrame - 7;

        pucTCPBufferCur[0] = mbTCPtid1;
        pucTCPBufferCur[1] = mbTCPtid2;

        pucTCPBufferCur[2] = 0;
        pucTCPBufferCur[3] = 0;

        pucTCPBufferCur[4] = (pusLength + 1) >> 8U;
        pucTCPBufferCur[5] = (pusLength + 1) & 0xFF;

        pucTCPBufferCur[6] = pucRcvAddress;

        usTCPBufferPos = pusLength + 7;
        return TRUE;
    }
    return FALSE;
}

void ASCII_Uart_RX(void) {
    uint8_t ucByte = 0;

    while (1) {
        /* Always read the character. */
        if (UART_read(&ucByte, 1) <= 0) {
            return;
        }

        switch (eRcvState) {
        case STATE_RX_IDLE:
            usASCIIRcvPos = 0;
            if (ucByte == MB_ASCII_START) {
                eRcvState = STATE_RX_RCV;
            }
            break;
        case STATE_RX_RCV:
            if (usASCIIRcvPos < MB_SER_PDU_SIZE_MAX) {
                if (ucByte == MB_ASCII_DEFAULT_CR) {
                    eRcvState = STATE_RX_END;
                } else {
                    ucASCIIBuf[usASCIIRcvPos++] = ucByte;
                }
            } else {
                eRcvState = STATE_RX_ERROR;
            }
            break;
        case STATE_RX_END:
            if (ucByte == MB_ASCII_DEFAULT_LF) {
                mb_state_ascii_finish = TRUE;
                eRcvState = STATE_RX_IDLE;
                return;
            }
            break;
        case STATE_RX_ERROR:
            /* The frame is too long, wait for the end of the frame */
            if (ucByte == MB_ASCII_DEFAULT_LF) {
                eRcvState = STATE_RX_IDLE;
            }
            break;
        default:
            break;
        }
    }
}

