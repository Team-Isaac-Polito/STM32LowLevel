#include <stdbool.h>
#include <stdint.h>
#include "usbd_conf.h"
#include "main.h"
#include "adc.h"
#include "cordic.h"
#include "crc.h"
#include "fdcan.h"
#include "fmac.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb.h"
#include "gpio.h"
#include <string.h>
#include <stdio.h>
// TODO: fix why the hell I cannot use the log facilities when main.cpp can :(
// #include "Debug.h"
#include "usbd_cdc_if.h"
#define PAGE_SIZE 2048
#define FLASH_BASE_ADDRESS 0x08008000U
#define FLASH_MAX_SECTORS 240

void firmwareupdater_entrypoint(void);
bool eraseMemory(void);

bool eraseMemory(void)
{
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0xFFFFFFFFU;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    // erase all pages minus 15 to preserve firmwareupdater.c machine code
    erase.Page = 16;
    erase.NbPages = (128 - 16);
    int status_bank1 = HAL_FLASHEx_Erase(&erase, &page_error);

    // TODO: ERASE BANK2 AFTER TESTS AND FORBID REMOVAL OF HOME POSITION DATA
    // erase.TypeErase = FLASH_TYPEERASE_PAGES;
    // erase.Banks = FLASH_BANK_2;
    // erase.Page = 0;
    // erase.NbPages = 128;
    // page_error = 0xFFFFFFFFU;
    // int status_bank2 = HAL_FLASHEx_Erase(&erase, &page_error);
    int status_bank2=0;
    HAL_FLASH_Lock();

    return (status_bank1 == HAL_OK) && (status_bank2 == HAL_OK);
}

void firmwareupdater_entrypoint(void)
{
    uint8_t buffer[PAGE_SIZE];
    uint32_t buffer_size = PAGE_SIZE;
    uint32_t current_address = FLASH_BASE_ADDRESS;
    uint16_t num_sec = 0;
    memset(buffer, 0xFF, buffer_size);

    if (!eraseMemory())
    {
        printf("Flash erase failed!\n");
        while (true)
            ;
    }
    if (!CDC_IsConnected())
    {
        printf("[firmwareupdater_entrypoint] Host USB disconnected, exiting updater...\n");
        return;
    }

    printf("[firmwareupdater_entrypoint] Waiting for %iKB sectors...\n", buffer_size);
    while (true)
    {
        // // Blink slower than the DEBUG LED does in `main`
        // GPIOC->BSRR = (1U << 2U);
        // for (volatile int d = 0; d < (25000 * 4); d++)
        // {}
        // GPIOC->BSRR = (1U << (2U + 16U));
        // for (volatile int d = 0; d < (25000 * 4); d++)
        // {}

        // /* Host started sending — turn off LED and proceed */
        // GPIOC->BSRR = (1U << (2U + 16U));

        if (num_sec >= FLASH_MAX_SECTORS)
        {
            printf("[firmwareupdater_entrypoint] Attempted to write outside boundary!\n");
            while (true)
                ;
        }
        buffer_size = PAGE_SIZE;
        memset(buffer, 0xFF, buffer_size);
        // can `buffer_size` change???
        CDC_Receive(buffer, &buffer_size);
        HAL_FLASH_Unlock();
        for (uint32_t i = 0; (i + 8) <= buffer_size; i += 8)
        {
            uint64_t data;
            memcpy(&data, &buffer[i], sizeof(data));
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, current_address, data) != HAL_OK)
            {
                printf("Flash programming error at 0x%08lX\n", (unsigned long)current_address);
                HAL_FLASH_Lock();
                while (true)
                    ;
            }
            current_address += 8;
        }
        num_sec += 1;
    }
    HAL_FLASH_Lock();
    printf("Flashing done! Unplug to jump to application...\n");
    while (CDC_IsConnected())
        ;
    HAL_NVIC_SystemReset();
}