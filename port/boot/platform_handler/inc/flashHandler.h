#ifndef __FLASHHANDLER_H__
#define __FLASHHANDLER_H__

#include <stdint.h>
//#define _FLASH_DEBUG_




/* WIZ5XXSR-RP Application memory map */
// RP2040
/*
    Flash
    - Main flash size: 2Mbytes


    Top Flash Memory address /-------------------------------------------\  0x10200000
                          |                                           |
                          |                 Reserved                  |
                          |-------------------------------------------|  0x10130000
                          |                 Parameters (64KB)         |
                          |   DevConfig, Root CA, Client cert,        |
                          |   Private key, MAC (4KB each)             |
                          |-------------------------------------------|  0x10120000
                          |                                           |
                          |                                           |
                          |               FW Bin Bank (512KB)         |
                          |                                           |
                          |                                           |
                          |-------------------------------------------|  0x100A0000
                          |                                           |
                          |                                           |
                          |           Application Bank (512KB)        |
                          |                                           |
                          |                                           |
                          |-------------------------------------------|  0x10020000
    Page   1 (256B)       |                                           |
                          |              Bootloader (128KB)           |
    Page   0 (256B)       |                                           |
                          |                                           |
                          \-------------------------------------------/  0x10000000
*/


static void flash_critical_section_lock(void);
static void flash_critical_section_unlock(void);
void flash_critical_section_init(void);
#define FLASH_RET_OK            0
#define FLASH_RET_ERR           -1

int write_flash(uint32_t addr, uint8_t * data, uint32_t data_len);
void read_flash(uint32_t addr, uint8_t *data, uint32_t data_len);
void erase_flash_bank(uint8_t bank_num);
int erase_flash_sector(uint32_t addr);



#endif
