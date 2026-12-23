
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

    // The certificates and the private key: The whole sector is written at once, the rest of it is erased (0xFF).
    // Nothing of the previous (longer) data is left, and the data never runs into the next sector.
    case STORAGE_ROOTCA:
        if (size <= FLASH_SECTOR_SIZE) {
            ret = write_flash_padded(FLASH_ROOTCA_ADDR, data, size);
        }
        break;

    case STORAGE_CLICA:
        if (size <= FLASH_SECTOR_SIZE) {
            ret = write_flash_padded(FLASH_CLICA_ADDR, data, size);
        }
        break;

    case STORAGE_PKEY:
        if (size <= FLASH_SECTOR_SIZE) {
            ret = write_flash_padded(FLASH_PRIKEY_ADDR, data, size);
        }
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
    uint16_t i;
    uint32_t address, working_address;
    uint32_t sectors = 0;
    int ret = FLASH_RET_ERR;

    switch (stype) {
    case STORAGE_MAC:
        printf("can't erase MAC in f/w\r\n");
        break;

    case STORAGE_CONFIG:
        ret = erase_flash_sector(FLASH_DEV_INFO_ADDR);
        break;

    case STORAGE_APPBOOT:
        address = DEVICE_BOOT_ADDR;
        break;

    case STORAGE_APPBANK:
        address = FLASH_START_ADDR_BANK0_OFFSET;
        break;

    case STORAGE_BINBANK:
        address = FLASH_START_ADDR_BANK1_OFFSET;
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

    if ((stype == STORAGE_APPBANK) || (stype == STORAGE_BINBANK)) {
        if (stype == STORAGE_APPBANK) {
            PRT_INFO(" > STORAGE:ERASE_START APP Bank\r\n");
        } else if (stype == STORAGE_BINBANK) {
            PRT_INFO(" > STORAGE:ERASE_START BIN Bank\r\n");
        }
        working_address = address;
        sectors = FLASH_APP_BANK_SIZE / FLASH_SECTOR_SIZE;

        ret = FLASH_RET_OK;
        for (i = 0; i < sectors; i++) {
            if (erase_flash_sector(working_address) != FLASH_RET_OK) {
                ret = FLASH_RET_ERR;
            }
            working_address += FLASH_SECTOR_SIZE;
        }
        working_address += (sectors * FLASH_SECTOR_SIZE);
        PRT_INFO(" > STORAGE:ERASE_END:ADDR_RANGE - [0x%x ~ 0x%x]\r\n", address, working_address - 1);
    }
#ifdef __USE_WATCHDOG__
    device_wdt_reset();
#endif
    return ret;
}
