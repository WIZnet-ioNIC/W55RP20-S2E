#include <string.h>
#include "port_common.h"
#include "common.h"
#include "flashHandler.h"
#include "deviceHandler.h"
#include "util.h"

#ifdef _FLASH_DEBUG_
#include <stdio.h>
#endif

typedef struct {
    bool op_is_erase;
    bool pad_erased;            // The rest of the last sector is erased (0xFF) instead of keeping the previous data
    uint32_t addr;
    const uint8_t *data;
    uint32_t data_len;
    uint8_t *work_buf;
} mutation_operation_t;

extern xSemaphoreHandle flash_critical_sem;

// This function has to be called in the task context, out of the flash safe zone
static int flash_critical_section_lock(void) {
    if (portCHECK_IF_IN_ISR() || (flash_critical_sem == NULL)) {
        return FLASH_RET_ERR;
    }
    if (xSemaphoreTake(flash_critical_sem, pdMS_TO_TICKS(FLASH_LOCK_TIMEOUT_MS)) != pdTRUE) {
        return FLASH_RET_ERR;
    }
    return FLASH_RET_OK;
}

static void flash_critical_section_unlock(void) {
    xSemaphoreGive(flash_critical_sem);
}

void flash_critical_section_init(void) {
    flash_critical_sem = xSemaphoreCreateMutex();
}

// Called by flash_safe_execute(): The other core is locked out and the interrupts are disabled
static void flash_mudation_operation(void *param) {
    const mutation_operation_t *mop = (const mutation_operation_t *)param;
    uint32_t access_len;

    if (mop->op_is_erase == 0) {
        access_len = MIN(mop->data_len, FLASH_SECTOR_SIZE);
        if (access_len != FLASH_SECTOR_SIZE) {
            if (mop->pad_erased) {
                memset(mop->work_buf, 0xFF, FLASH_SECTOR_SIZE);
            } else {
                read_flash(mop->addr, mop->work_buf, FLASH_SECTOR_SIZE);
            }
        }
        memcpy(mop->work_buf, mop->data, access_len);
        flash_range_erase(mop->addr, FLASH_SECTOR_SIZE);
        flash_range_program(mop->addr, mop->work_buf, FLASH_SECTOR_SIZE);
    } else {
        flash_range_erase(mop->addr, FLASH_SECTOR_SIZE);
    }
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

static int write_flash_sectors(uint32_t addr, uint8_t * data, uint32_t data_len, bool pad_erased) {
    mutation_operation_t mop;
    uint32_t i;
    int ret = FLASH_RET_OK;

    if ((data == NULL) || (data_len == 0)) {
        return FLASH_RET_ERR;
    }
    if (flash_range_check(addr, data_len) != FLASH_RET_OK) {
        PRT_ERR("Invalid flash address: 0x%08lX\r\n", addr);
        return FLASH_RET_ERR;
    }

    if (flash_critical_section_lock() != FLASH_RET_OK) {
        return FLASH_RET_ERR;
    }

    mop.work_buf = pvPortMalloc(FLASH_SECTOR_SIZE);
    if (mop.work_buf == NULL) {
        flash_critical_section_unlock();
        PRT_ERR("Failed to allocate flash buffer\r\n");
        return FLASH_RET_ERR;
    }

    mop.op_is_erase = 0;
    mop.pad_erased = pad_erased;
    for (i = 0; i < data_len; i += FLASH_SECTOR_SIZE) {
        mop.addr = addr + i;
        mop.data = data + i;
        mop.data_len = data_len - i;
        if (flash_safe_execute(flash_mudation_operation, &mop, FLASH_SAFE_TIMEOUT_MS) != PICO_OK) {
            PRT_ERR("Failed to write flash: addr = 0x%08lX\r\n", mop.addr);
            ret = FLASH_RET_ERR;
            break;
        }
    }

    // The buffer may have the contents of the key and certificate sectors or the settings
    secure_zero(mop.work_buf, FLASH_SECTOR_SIZE);
    vPortFree(mop.work_buf);
    flash_critical_section_unlock();

    return ret;
}

// Write the data from addr, the rest of the last sector keeps the previous data (read-modify-write)
int write_flash(uint32_t addr, uint8_t * data, uint32_t data_len) {
    return write_flash_sectors(addr, data, data_len, false);
}

// Write the data from addr, the rest of the last sector is erased (0xFF): Nothing of the previous data is left
int write_flash_padded(uint32_t addr, uint8_t * data, uint32_t data_len) {
    return write_flash_sectors(addr, data, data_len, true);
}


void read_flash(uint32_t addr, uint8_t *data, uint32_t data_len) {
    addr += XIP_BASE;
    memcpy(data, (void *)(addr), data_len);
}

int erase_flash_sector(uint32_t addr) {
    mutation_operation_t mop;
    int ret = FLASH_RET_OK;

    if (flash_range_check(addr, FLASH_SECTOR_SIZE) != FLASH_RET_OK) {
        PRT_ERR("Invalid flash address: 0x%08lX\r\n", addr);
        return FLASH_RET_ERR;
    }

    mop.op_is_erase = 1;
    mop.pad_erased = false;
    mop.addr = addr;
    mop.data = NULL;
    mop.data_len = 0;
    mop.work_buf = NULL;

    if (flash_critical_section_lock() != FLASH_RET_OK) {
        return FLASH_RET_ERR;
    }
    if (flash_safe_execute(flash_mudation_operation, &mop, FLASH_SAFE_TIMEOUT_MS) != PICO_OK) {
        PRT_ERR("Failed to erase flash: addr = 0x%08lX\r\n", mop.addr);
        ret = FLASH_RET_ERR;
    }
    flash_critical_section_unlock();

    return ret;
}
