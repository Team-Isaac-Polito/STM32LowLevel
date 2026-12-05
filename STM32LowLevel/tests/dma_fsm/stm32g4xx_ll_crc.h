#pragma once
#include <cstdint>

inline uint16_t crcState = 0;
inline int crcDevice = 0;
#define CRC (&crcDevice)

inline void LL_CRC_ResetCRCCalculationUnit(int*) { crcState = 0U; }
inline void LL_CRC_FeedData8(int*, uint8_t byte)
{
    crcState ^= static_cast<uint16_t>(byte) << 8U;
    for (uint8_t bit = 0; bit < 8U; ++bit)
    {
        crcState = static_cast<uint16_t>((crcState << 1U) ^ ((crcState & 0x8000U) ? 0x8005U : 0U));
    }
}
inline uint16_t LL_CRC_ReadData16(int*) { return crcState; }
