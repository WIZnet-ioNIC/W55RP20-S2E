
#include <stdio.h>
#include <string.h>
#include "common.h"
#include "WIZnet_board.h"
#include "flashHandler.h"
#include "deviceHandler.h"
#include "storageHandler.h"

void read_storage(teDATASTORAGE stype, void *data, uint16_t size) {
    switch (stype) {
    case STORAGE_MAC:
        read_flash(FLASH_MAC_ADDR, data, size);
        break;

    case STORAGE_CONFIG:
        read_flash(FLASH_DEV_INFO_ADDR, data, size);
        break;
    default:
        break;
    }
}


int write_storage(teDATASTORAGE stype, uint32_t addr, void *data, uint16_t size) {
    int ret = FLASH_RET_ERR;

    switch (stype) {
    case STORAGE_MAC:
        ret = write_flash(FLASH_MAC_ADDR, data, size);
        break;

    case STORAGE_CONFIG:
        ret = write_flash(FLASH_DEV_INFO_ADDR, data, size);
        break;

    case STORAGE_ROOTCA:
        ret = write_flash(FLASH_ROOTCA_ADDR, data, size);
        break;

    case STORAGE_CLICA:
        ret = write_flash(FLASH_CLICA_ADDR, data, size);
        break;

    case STORAGE_PKEY:
        ret = write_flash(FLASH_PRIKEY_ADDR, data, size);
        break;
    default:
        break;
    }

    return ret;
}

/**
    @brief Erase the storage
    @return FLASH_RET_OK: Erased / FLASH_RET_ERR: Failed, or nothing was erased (MAC, boot area)
*/
int erase_storage(teDATASTORAGE stype) {
    int ret = FLASH_RET_ERR;

    switch (stype) {
    case STORAGE_MAC:
        printf("can't erase MAC in f/w\r\n");
        break;

    case STORAGE_CONFIG:
        ret = erase_flash_sector(FLASH_DEV_INFO_ADDR);
        break;

    case STORAGE_APPBOOT:
        break;

    case STORAGE_APPBANK:
        break;

    case STORAGE_BINBANK:
        break;

    case STORAGE_ROOTCA:
        ret = erase_flash_sector(FLASH_ROOTCA_ADDR);
        break;

    case STORAGE_CLICA:
        ret = erase_flash_sector(FLASH_CLICA_ADDR);
        break;

    case STORAGE_PKEY:
        ret = erase_flash_sector(FLASH_PRIKEY_ADDR);
        break;

    default:
        break;
    }

    if (stype == STORAGE_APPBANK) {
        PRT_INFO(" > STORAGE:ERASE_START APP Bank\r\n");
        erase_flash_bank(0);
        ret = FLASH_RET_OK;
    } else if (stype == STORAGE_BINBANK) {
        erase_flash_bank(1);
        PRT_INFO(" > STORAGE:ERASE_START BIN Bank\r\n");
        ret = FLASH_RET_OK;
    }
    PRT_INFO(" > STORAGE:ERASE_END\r\n");

#ifdef __USE_WATCHDOG__
    watchdog_update();
#endif
    return ret;
}
