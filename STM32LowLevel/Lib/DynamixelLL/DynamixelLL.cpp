#include "DynamixelLL.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_crc.h"
#include <cmath>

namespace
{
constexpr uint8_t BROADCAST = 0xFEU;
constexpr uint8_t READ = 0x02U;
constexpr uint8_t WRITE = 0x03U;
constexpr uint8_t REBOOT = 0x08U;
constexpr uint8_t SYNC_READ = 0x82U;
constexpr uint8_t SYNC_WRITE = 0x83U;
constexpr uint32_t BASE_TIMEOUT_MS = 10U;
// Allow a late response to finish before admitting another transaction.
// Protocol 2.0 has no sequence number; this is a bounded recovery guard.
constexpr uint32_t RECOVERY_MS = 2U;
constexpr uint16_t MAX_INSTRUCTION = 14U + 5U * DXL_DMA_MAX_REPLIES;
constexpr uint16_t MAX_STUFFED_INSTRUCTION = MAX_INSTRUCTION + (MAX_INSTRUCTION / 3U);

void header(uint8_t* packet, uint8_t id, uint8_t instruction)
{
    packet[0] = 0xFFU;
    packet[1] = 0xFFU;
    packet[2] = 0xFDU;
    packet[3] = 0U;
    packet[4] = id;
    packet[7] = instruction;
}

bool validIds(const uint8_t* ids, uint8_t count)
{
    if (!ids || count == 0U || count > DXL_DMA_MAX_REPLIES)
    {
        return false;
    }
    for (uint8_t i = 0; i < count; ++i)
    {
        if (ids[i] >= 0xFDU)
        {
            return false;
        }
        for (uint8_t j = 0; j < i; ++j)
        {
            if (ids[i] == ids[j])
            {
                return false;
            }
        }
    }
    return true;
}
} // namespace

void (*DynamixelLL::_activity)() = nullptr;

uint8_t DynamixelLL::width(DxlRegister reg)
{
    switch (reg)
    {
        case DxlRegister::DriveMode:
        case DxlRegister::OperatingMode:
        case DxlRegister::TorqueEnable:
        case DxlRegister::StatusReturnLevel:
        case DxlRegister::HardwareError:
        case DxlRegister::Temperature:
            return 1U;
        case DxlRegister::GoalPWM:
        case DxlRegister::GoalCurrent:
        case DxlRegister::PresentLoad:
            return 2U;
        case DxlRegister::GoalVelocity:
        case DxlRegister::ProfileAcceleration:
        case DxlRegister::ProfileVelocity:
        case DxlRegister::GoalPosition:
        case DxlRegister::PresentVelocity:
        case DxlRegister::PresentPosition:
            return 4U;
    }
    return 0U;
}

bool DynamixelLL::ready() const
{
    return _state == DxlRequestState::Idle &&
           (!_quiet || HAL_GetTick() - _failedAt >= RECOVERY_MS);
}

bool DynamixelLL::startPacket(uint8_t* packet, uint16_t length, const uint8_t* ids,
                              uint8_t count, uint8_t responseWidth, uint8_t replies, bool allowAlert)
{
    if (!ready() || !validIds(ids, count))
    {
        return false;
    }
    // Protocol 2.0 inserts FD after FF FF FD in instruction/parameters.
    // Header and CRC are excluded; LENGTH and CRC use the stuffed bytes.
    uint8_t encoded[MAX_STUFFED_INSTRUCTION] = {};
    std::memcpy(encoded, packet, 7U);
    uint16_t index = 7U;
    for (uint16_t i = 7U; i < length - 2U; ++i)
    {
        encoded[index++] = packet[i];
        if (i >= 9U && packet[i - 2U] == 0xFFU && packet[i - 1U] == 0xFFU && packet[i] == 0xFDU)
        {
            encoded[index++] = 0xFDU;
        }
    }
    const uint16_t encodedLength = index + 2U;
    const uint16_t lengthField = encodedLength - 7U;
    encoded[5] = static_cast<uint8_t>(lengthField);
    encoded[6] = static_cast<uint8_t>(lengthField >> 8U);
    LL_CRC_ResetCRCCalculationUnit(CRC);
    for (uint16_t i = 0; i < index; ++i)
    {
        LL_CRC_FeedData8(CRC, encoded[i]);
    }
    const uint16_t crc = LL_CRC_ReadData16(CRC);
    encoded[index++] = static_cast<uint8_t>(crc);
    encoded[index] = static_cast<uint8_t>(crc >> 8U);
    std::memcpy(_ids, ids, count);
    _count = replies;
    _width = responseWidth;
    _allowAlert = allowAlert;
    _valid = 0U;
    _quiet = false;
    if (!dxlDmaStart(_uart, encoded, encodedLength, replies, BASE_TIMEOUT_MS + 2U * replies))
    {
        // Valid logical request, but hardware admission failed. Report it to
        // the owner instead of silently retrying an impossible operation.
        _state = DxlRequestState::Failed;
        _quiet = true;
        _failedAt = HAL_GetTick();
        return true;
    }
    _state = DxlRequestState::Pending;
    return true;
}

bool DynamixelLL::startRead(const uint8_t* ids, uint8_t count, DxlRegister reg)
{
    const uint8_t size = width(reg);
    if (!ready() || !validIds(ids, count) || size == 0U)
    {
        return false;
    }
    uint8_t packet[MAX_INSTRUCTION] = {};
    const uint16_t address = static_cast<uint16_t>(reg);
    header(packet, count == 1U ? ids[0] : BROADCAST, count == 1U ? READ : SYNC_READ);
    packet[8] = static_cast<uint8_t>(address);
    packet[9] = static_cast<uint8_t>(address >> 8U);
    packet[10] = size;
    if (count > 1U)
    {
        std::memcpy(packet + 12U, ids, count);
    }
    return startPacket(packet, count == 1U ? 14U : 14U + count, ids, count, size, count,
                       reg == DxlRegister::HardwareError);
}

bool DynamixelLL::startWrite(const uint8_t* ids, uint8_t count, DxlRegister reg,
                             const uint32_t* values, bool broadcast)
{
    const uint8_t size = width(reg);
    if (!ready() || !validIds(ids, count) || !values || size == 0U)
    {
        return false;
    }
    const bool sync = broadcast || count > 1U;
    uint8_t packet[MAX_INSTRUCTION] = {};
    header(packet, sync ? BROADCAST : ids[0], sync ? SYNC_WRITE : WRITE);
    const uint16_t address = static_cast<uint16_t>(reg);
    packet[8] = static_cast<uint8_t>(address);
    packet[9] = static_cast<uint8_t>(address >> 8U);
    uint16_t index = 10U;
    if (sync)
    {
        packet[index++] = size;
        packet[index++] = 0U;
    }
    for (uint8_t i = 0; i < count; ++i)
    {
        if (sync)
        {
            packet[index++] = ids[i];
        }
        for (uint8_t j = 0; j < size; ++j)
        {
            packet[index++] = static_cast<uint8_t>(values[i] >> (8U * j));
        }
    }
    return startPacket(packet, index + 2U, ids, count, 0U, sync ? 0U : 1U);
}

bool DynamixelLL::startVelocity(const uint8_t* ids, uint8_t count, const float* rpm)
{
    if (!ready() || !validIds(ids, count) || !rpm)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES] = {};
    for (uint8_t i = 0; i < count; ++i)
    {
        // A nonfinite CAN value must never reach an integer conversion.
        const float input = std::isfinite(rpm[i]) ? rpm[i] : 0.0f;
        const float limited = input > 30.0f ? 30.0f : (input < -30.0f ? -30.0f : input);
        raw[i] = static_cast<uint32_t>(static_cast<int32_t>(limited / 0.229f));
    }
    return startWrite(ids, count, DxlRegister::GoalVelocity, raw);
}

bool DynamixelLL::startReboot(uint8_t id)
{
    uint8_t packet[10] = {};
    header(packet, id, REBOOT);
    return startPacket(packet, sizeof(packet), &id, 1U, 0U, 1U);
}

void DynamixelLL::collect()
{
    uint8_t frame[DXL_DMA_MAX_FRAME];
    uint16_t length = 0U;
    while (dxlDmaReadFrame(_uart, frame, &length))
    {
        // Transport validated CRC over the stuffed frame and matched the ID.
        // Remove stuffing before checking the register payload width.
        uint8_t payload[6] = {};
        uint8_t used = 0U;
        bool valid = length >= 11U;
        for (uint16_t i = 7U; valid && i < length - 2U; ++i)
        {
            if (used == sizeof(payload))
            {
                valid = false;
                break;
            }
            payload[used++] = frame[i];
            if (used >= 3U && payload[used - 3U] == 0xFFU &&
                payload[used - 2U] == 0xFFU && payload[used - 1U] == 0xFDU)
            {
                if (i + 1U >= length - 2U || frame[i + 1U] != 0xFDU)
                {
                    valid = false;
                    break;
                }
                ++i;
            }
        }
        if (!valid || used != 2U + _width || payload[0] != 0x55U ||
            (payload[1] & 0x7FU) != 0U || (!_allowAlert && (payload[1] & 0x80U)))
        {
            continue;
        }
        for (uint8_t i = 0; i < _count; ++i)
        {
            if (_ids[i] != frame[4])
            {
                continue;
            }
            uint32_t raw = 0U;
            for (uint8_t j = 0; j < _width; ++j)
            {
                raw |= static_cast<uint32_t>(payload[2U + j]) << (8U * j);
            }
            _values[i] = raw;
            _valid |= static_cast<uint8_t>(1U << i);
            break;
        }
    }
}

DxlRequestState DynamixelLL::poll()
{
    if (_state != DxlRequestState::Pending)
    {
        return _state;
    }
    const DxlDmaState state = dxlDmaService(_uart);
    if (state == DXL_DMA_RECEIVING || state == DXL_DMA_COMPLETE)
    {
        collect();
    }
    if (state != DXL_DMA_COMPLETE && state != DXL_DMA_ERROR)
    {
        return _state;
    }
    const uint16_t expected = (1U << _count) - 1U;
    const bool ok = state == DXL_DMA_COMPLETE && _valid == expected;
    dxlDmaCancel(_uart);
    _state = ok ? DxlRequestState::Complete : DxlRequestState::Failed;
    _quiet = state == DXL_DMA_ERROR;
    if (_quiet)
    {
        _failedAt = HAL_GetTick();
    }
    if (_activity && (ok || _valid != 0U))
    {
        _activity();
    }
    return _state;
}

void DynamixelLL::release()
{
    if (_state == DxlRequestState::Complete || _state == DxlRequestState::Failed)
    {
        _state = DxlRequestState::Idle;
    }
}
