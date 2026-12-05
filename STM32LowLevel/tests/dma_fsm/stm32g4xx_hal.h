#pragma once
#include <cstdint>

uint32_t HAL_GetTick();

#define FLASH_BANK_2 2U
#define FLASH_TYPEERASE_PAGES 1U
#define FLASH_TYPEPROGRAM_DOUBLEWORD 2U

enum HAL_StatusTypeDef
{
    HAL_OK,
    HAL_ERROR
};

struct FLASH_EraseInitTypeDef
{
    uint32_t TypeErase;
    uint32_t Banks;
    uint32_t Page;
    uint32_t NbPages;
};

inline HAL_StatusTypeDef HAL_FLASH_Unlock() { return HAL_OK; }
inline HAL_StatusTypeDef HAL_FLASH_Lock() { return HAL_OK; }
inline HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef*, uint32_t*) { return HAL_OK; }
inline HAL_StatusTypeDef HAL_FLASH_Program(uint32_t, uint32_t, uint64_t) { return HAL_OK; }
