#include <stdlib.h>
#include <string.h>
#include "port_common.h"
#include "common.h"
#include "flashHandler.h"
#include "deviceHandler.h"

#ifdef _FLASH_DEBUG_
#include <stdio.h>
#endif

static uint8_t *flash_buf = NULL;
static critical_section_t g_flash_cri_sec;

static void flash_critical_section_lock(void) {
    critical_section_enter_blocking(&g_flash_cri_sec);
}

static void flash_critical_section_unlock(void) {
    critical_section_exit(&g_flash_cri_sec);
}

void flash_critical_section_init(void) {
    critical_section_init(&g_flash_cri_sec);
}

// Only the application banks and the parameters can be changed
static int flash_range_check(uint32_t addr, uint32_t len) {
    const uint32_t start = FLASH_START_ADDR_BANK0_OFFSET;
    const uint32_t end = FLASH_MAC_ADDR + FLASH_SECTOR_SIZE;

    if ((addr < start) || (addr >= end) || (addr % FLASH_SECTOR_SIZE) || (len > end - addr)) {
        return FLASH_RET_ERR;
    }
    return FLASH_RET_OK;
}

int write_flash(uint32_t addr, uint8_t * data, uint32_t data_len) {
    uint32_t i, access_len;

    if (data == NULL || data_len == 0) {
        PRT_ERR("Invalid parameters\r\n");
        return FLASH_RET_ERR;
    }
    if (flash_range_check(addr, data_len) != FLASH_RET_OK) {
        PRT_ERR("Invalid flash address\r\n");
        return FLASH_RET_ERR;
    }

    //PRT_INFO("write_flash: addr = 0x%08X, data_len = %d\r\n", addr, data_len);
    flash_buf = malloc(FLASH_SECTOR_SIZE);
    if (flash_buf == NULL) {
        PRT_ERR("Failed to allocate flash buffer\r\n");
        return FLASH_RET_ERR;
    }

    if ((data_len % FLASH_SECTOR_SIZE) == 0) {
        for (i = 0; i < data_len; i += FLASH_SECTOR_SIZE) {
            erase_flash_sector(addr + i);
            memcpy(flash_buf, data + i, FLASH_SECTOR_SIZE);
            flash_critical_section_lock();
            flash_range_program(addr + i, flash_buf, FLASH_SECTOR_SIZE);
            flash_critical_section_unlock();
        }
    } else {
        for (i = 0; i < data_len; i += FLASH_SECTOR_SIZE) {
            read_flash(addr + i, flash_buf, FLASH_SECTOR_SIZE);
            erase_flash_sector(addr + i);
            access_len = MIN(data_len - i, FLASH_SECTOR_SIZE);
            memcpy(flash_buf, data + i, access_len);
            flash_critical_section_lock();
            flash_range_program(addr + i, flash_buf, FLASH_SECTOR_SIZE);
            flash_critical_section_unlock();
        }
    }
    free(flash_buf);

    return FLASH_RET_OK;
}

void read_flash(uint32_t addr, uint8_t *data, uint32_t data_len) {
    addr += XIP_BASE;
    memcpy(data, (void *)addr, data_len);
}

int erase_flash_sector(uint32_t addr) {
    if (flash_range_check(addr, FLASH_SECTOR_SIZE) != FLASH_RET_OK) {
        PRT_ERR("Invalid flash address\r\n");
        return FLASH_RET_ERR;
    }
    flash_critical_section_lock();
    flash_range_erase(addr, FLASH_SECTOR_SIZE);
    flash_critical_section_unlock();
    return FLASH_RET_OK;
}

void erase_flash_bank(uint8_t bank_num) {
    if (bank_num == 0) {
        flash_critical_section_lock();
        flash_range_erase(FLASH_START_ADDR_BANK0_OFFSET, FLASH_APP_BANK_SIZE);
        flash_critical_section_unlock();
    } else if (bank_num == 1) {
        flash_critical_section_lock();
        flash_range_erase(FLASH_START_ADDR_BANK1_OFFSET, FLASH_APP_BANK_SIZE);
        flash_critical_section_unlock();
    }
}
