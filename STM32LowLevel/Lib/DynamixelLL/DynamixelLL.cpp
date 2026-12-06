#include "DynamixelLL.h"
#include "Debug.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_crc.h"
#include <cmath>

namespace
{
constexpr uint8_t BROADCAST = 0xFEU;
constexpr uint8_t PING = 0x01U;
constexpr uint8_t READ = 0x02U;
constexpr uint8_t WRITE = 0x03U;
constexpr uint8_t FACTORY_RESET = 0x06U;
constexpr uint8_t REBOOT = 0x08U;
constexpr uint8_t SYNC_READ = 0x82U;
constexpr uint8_t SYNC_WRITE = 0x83U;
constexpr uint8_t BULK_READ = 0x92U;
constexpr uint8_t BULK_WRITE = 0x93U;
constexpr uint32_t BASE_TIMEOUT_MS = 10U;
// Allow a late response to finish before admitting another transaction.
// Protocol 2.0 has no sequence number; this is a bounded recovery guard.
constexpr uint32_t RECOVERY_MS = 2U;
constexpr uint16_t MAX_INSTRUCTION = 14U + 5U * DXL_DMA_MAX_REPLIES;
constexpr uint8_t MAX_BULK_WRITE_IDS = (DXL_DMA_MAX_PACKET - 10U) / 6U;

/**
 * @brief Populate the fixed header, ID and instruction fields.
 * @param packet Destination instruction buffer.
 * @param id Servo or broadcast ID.
 * @param instruction Protocol 2.0 instruction byte.
 */
void header(uint8_t* packet, uint8_t id, uint8_t instruction)
{
    packet[0] = 0xFFU;
    packet[1] = 0xFFU;
    packet[2] = 0xFDU;
    packet[3] = 0U;
    packet[4] = id;
    packet[7] = instruction;
}

/**
 * @brief Validate a bounded group of distinct unicast servo IDs.
 * @param ids ID array.
 * @param count Number of entries.
 * @param limit Maximum allowed entries.
 * @return True for a valid group.
 */
bool validIds(const uint8_t* ids, uint8_t count, uint8_t limit = DXL_DMA_MAX_REPLIES)
{
    if (!ids || count == 0U || count > limit)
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

DynamixelLL::DynamixelLL(USART_TypeDef* uart)
    : _uart(uart)
{
}

void DynamixelLL::setActivityCallback(void (*callback)())
{
    _activity = callback;
}

uint8_t DynamixelLL::width(DxlRegister reg)
{
    switch (reg)
    {
        case DxlRegister::ID:
        case DxlRegister::BaudRate:
        case DxlRegister::ReturnDelayTime:
        case DxlRegister::LED:
        case DxlRegister::MovingStatus:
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
        case DxlRegister::HomingOffset:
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

bool DynamixelLL::startPacket(const uint8_t* packet,
                              uint16_t length,
                              const uint8_t* ids,
                              uint8_t replies,
                              const uint8_t* widths,
                              uint8_t allowAlert)
{
    if (!ready() || length < 10U || length > DXL_DMA_MAX_PACKET ||
        (replies != 0U && (!validIds(ids, replies) || !widths)))
    {
        return false;
    }
    // Protocol 2.0 inserts FD after FF FF FD in instruction/parameters.
    // Header and CRC are excluded; LENGTH and CRC use the stuffed bytes.
    uint8_t encoded[DXL_DMA_MAX_PACKET];
    std::memcpy(encoded, packet, 7U);
    uint16_t index = 7U;
    for (uint16_t i = 7U; i < length - 2U; ++i)
    {
        if (index >= DXL_DMA_MAX_PACKET - 2U)
        {
            return false;
        }
        encoded[index++] = packet[i];
        if (i >= 9U && packet[i - 2U] == 0xFFU && packet[i - 1U] == 0xFFU && packet[i] == 0xFDU)
        {
            if (index >= DXL_DMA_MAX_PACKET - 2U)
            {
                return false;
            }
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
    if (replies != 0U)
    {
        std::memcpy(_ids, ids, replies);
        std::memcpy(_widths, widths, replies);
    }
    _count = replies;
    _allowAlert = allowAlert;
    _seen = 0U;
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
    return startRead(ids, count, static_cast<uint16_t>(reg), width(reg));
}

bool DynamixelLL::startRead(const uint8_t* ids, uint8_t count, uint16_t address, uint8_t size)
{
    if (!ready() || !validIds(ids, count) || size == 0U || size > 4U)
    {
        return false;
    }
    uint8_t packet[MAX_INSTRUCTION] = {};
    header(packet, count == 1U ? ids[0] : BROADCAST, count == 1U ? READ : SYNC_READ);
    packet[8] = static_cast<uint8_t>(address);
    packet[9] = static_cast<uint8_t>(address >> 8U);
    packet[10] = size;
    if (count > 1U)
    {
        std::memcpy(packet + 12U, ids, count);
    }
    uint8_t widths[DXL_DMA_MAX_REPLIES];
    std::memset(widths, size, count);
    const uint8_t alerts = address == static_cast<uint16_t>(DxlRegister::HardwareError) && size == 1U
                              ? static_cast<uint8_t>((1U << count) - 1U) : 0U;
    return startPacket(packet, count == 1U ? 14U : 14U + count, ids, count, widths, alerts);
}

bool DynamixelLL::startWrite(const uint8_t* ids, uint8_t count, DxlRegister reg, const uint32_t* values, bool broadcast)
{
    return startWrite(ids, count, static_cast<uint16_t>(reg), width(reg), values, broadcast);
}

bool DynamixelLL::startWrite(const uint8_t* ids,
                             uint8_t count,
                             uint16_t address,
                             uint8_t size,
                             const uint32_t* values,
                             bool broadcast)
{
    if (!ready() || !validIds(ids, count) || !values || size == 0U || size > 4U)
    {
        return false;
    }
    const bool sync = broadcast || count > 1U;
    uint8_t packet[MAX_INSTRUCTION] = {};
    header(packet, sync ? BROADCAST : ids[0], sync ? SYNC_WRITE : WRITE);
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
    const uint8_t responseWidth = 0U;
    return startPacket(packet, index + 2U, ids, sync ? 0U : 1U, &responseWidth);
}

bool DynamixelLL::setGoalVelocityRpm(uint8_t id, float rpm)
{
    return startVelocity(&id, 1U, &rpm);
}

bool DynamixelLL::setGoalVelocityRpm(const uint8_t* ids, uint8_t count, const float* rpm)
{
    return startVelocity(ids, count, rpm);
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

bool DynamixelLL::reboot(uint8_t id)
{
    return startReboot(id);
}

bool DynamixelLL::startReboot(uint8_t id)
{
    uint8_t packet[10] = {};
    header(packet, id, REBOOT);
    const uint8_t responseWidth = 0U;
    return startPacket(packet, sizeof(packet), &id, 1U, &responseWidth);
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
        if (!valid || used < 2U || payload[0] != 0x55U)
        {
            continue;
        }
        for (uint8_t i = 0; i < _count; ++i)
        {
            if (_ids[i] != frame[4])
            {
                continue;
            }
            const uint8_t bit = static_cast<uint8_t>(1U << i);
            _errors[i] = payload[1];
            _seen |= bit;
            _receivedWidths[i] = used - 2U;
            uint32_t raw = 0U;
            for (uint8_t j = 0; j < _receivedWidths[i]; ++j)
            {
                raw |= static_cast<uint32_t>(payload[2U + j]) << (8U * j);
            }
            _values[i] = raw;
            if (_receivedWidths[i] == _widths[i] && (payload[1] & 0x7FU) == 0U &&
                ((_allowAlert & bit) || (payload[1] & 0x80U) == 0U))
            {
                _valid |= bit;
            }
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

bool DynamixelLL::syncRead(uint16_t address, uint8_t size, const uint8_t* ids, uint8_t count)
{
    return count >= 2U && startRead(ids, count, address, size);
}

bool DynamixelLL::syncWrite(uint16_t address, uint8_t size, const uint8_t* ids, const uint32_t* values, uint8_t count)
{
    return startWrite(ids, count, address, size, values, true);
}

bool DynamixelLL::bulkRead(const uint8_t* ids, const uint16_t* addresses, const uint8_t* dataLengths, uint8_t count)
{
    if (!ready() || !validIds(ids, count) || !addresses || !dataLengths)
    {
        return false;
    }
    uint8_t packet[10U + 5U * DXL_DMA_MAX_REPLIES] = {};
    header(packet, BROADCAST, BULK_READ);
    uint16_t index = 8U;
    uint8_t alerts = 0U;
    for (uint8_t i = 0; i < count; ++i)
    {
        if (dataLengths[i] == 0U || dataLengths[i] > 4U)
        {
            return false;
        }
        packet[index++] = ids[i];
        packet[index++] = static_cast<uint8_t>(addresses[i]);
        packet[index++] = static_cast<uint8_t>(addresses[i] >> 8U);
        packet[index++] = dataLengths[i];
        packet[index++] = 0U;
        if (addresses[i] == static_cast<uint16_t>(DxlRegister::HardwareError) && dataLengths[i] == 1U)
        {
            alerts |= static_cast<uint8_t>(1U << i);
        }
    }
    return startPacket(packet, index + 2U, ids, count, dataLengths, alerts);
}

bool DynamixelLL::bulkWrite(const uint8_t* ids,
                            const uint16_t* addresses,
                            const uint8_t* dataLengths,
                            const uint32_t* values,
                            uint8_t count)
{
    if (!ready() || !validIds(ids, count, MAX_BULK_WRITE_IDS) || !addresses || !dataLengths || !values)
    {
        return false;
    }
    uint8_t packet[DXL_DMA_MAX_PACKET] = {};
    header(packet, BROADCAST, BULK_WRITE);
    uint16_t index = 8U;
    for (uint8_t i = 0; i < count; ++i)
    {
        const uint8_t size = dataLengths[i];
        if (size == 0U || size > 4U || index + 5U + size + 2U > sizeof(packet))
        {
            return false;
        }
        packet[index++] = ids[i];
        packet[index++] = static_cast<uint8_t>(addresses[i]);
        packet[index++] = static_cast<uint8_t>(addresses[i] >> 8U);
        packet[index++] = size;
        packet[index++] = 0U;
        for (uint8_t j = 0; j < size; ++j)
        {
            packet[index++] = static_cast<uint8_t>(values[i] >> (8U * j));
        }
    }
    return startPacket(packet, index + 2U, nullptr, 0U, nullptr);
}

bool DynamixelLL::ping(uint8_t id)
{
    uint8_t packet[10] = {};
    header(packet, id, PING);
    const uint8_t responseWidth = 3U;
    return startPacket(packet, sizeof(packet), &id, 1U, &responseWidth, 1U);
}

bool DynamixelLL::factoryReset(uint8_t id, uint8_t level)
{
    if (level != 0x01U && level != 0x02U && level != 0xFFU)
    {
        return false;
    }
    uint8_t packet[11] = {};
    header(packet, id, FACTORY_RESET);
    packet[8] = level;
    const uint8_t responseWidth = 0U;
    return startPacket(packet, sizeof(packet), &id, 1U, &responseWidth);
}

bool DynamixelLL::rawResult(uint8_t id, uint32_t& value) const
{
    if (_state != DxlRequestState::Complete && _state != DxlRequestState::Failed)
    {
        return false;
    }
    for (uint8_t i = 0; i < _count; ++i)
    {
        if (_ids[i] == id && _widths[i] != 0U && (_valid & (1U << i)))
        {
            value = _values[i];
            return true;
        }
    }
    return false;
}

bool DynamixelLL::statusError(uint8_t id, uint8_t& error) const
{
    if (_state != DxlRequestState::Complete && _state != DxlRequestState::Failed)
    {
        return false;
    }
    for (uint8_t i = 0; i < _count; ++i)
    {
        if (_ids[i] == id && (_seen & (1U << i)))
        {
            error = _errors[i];
            return true;
        }
    }
    return false;
}

bool DynamixelLL::statusPacket(uint8_t id, DxlStatusPacket& packet) const
{
    if (_state != DxlRequestState::Complete && _state != DxlRequestState::Failed)
    {
        return false;
    }
    for (uint8_t i = 0; i < _count; ++i)
    {
        if (_ids[i] == id && (_seen & (1U << i)))
        {
            packet = {};
            packet.valid = true;
            packet.id = id;
            packet.error = _errors[i];
            packet.dataLength = _receivedWidths[i];
            for (uint8_t j = 0; j < packet.dataLength; ++j)
            {
                packet.data[j] = static_cast<uint8_t>(_values[i] >> (8U * j));
            }
            return true;
        }
    }
    return false;
}

void DynamixelLL::printResponse() const
{
    for (uint8_t i = 0; i < _count; ++i)
    {
        DxlStatusPacket packet = {};
        if (!statusPacket(_ids[i], packet))
        {
            continue;
        }
        debug.log(Level::LogDebug, "DXL response: id=0x%02X err=0x%02X data=", packet.id, packet.error);
        for (uint8_t j = 0; j < packet.dataLength; ++j)
        {
            debug.log(Level::LogDebug, "0x%02X ", packet.data[j]);
        }
        debug.log(Level::LogDebug, "\n");
    }
}

bool DynamixelLL::pingResult(uint8_t id, DxlPingResult& value) const
{
    uint32_t raw = 0U;
    for (uint8_t i = 0; i < _count; ++i)
    {
        if (_ids[i] == id && _widths[i] == 3U && rawResult(id, raw))
        {
            value.modelNumber = static_cast<uint16_t>(raw);
            value.firmwareVersion = static_cast<uint8_t>(raw >> 16U);
            return true;
        }
    }
    return false;
}

// Named register-read helpers.
bool DynamixelLL::getPresentCurrent(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::PresentCurrent);
}

bool DynamixelLL::getPresentCurrent(uint8_t id)
{
    return getPresentCurrent(&id, 1U);
}

bool DynamixelLL::getCurrentLoad(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::PresentLoad);
}

bool DynamixelLL::getCurrentLoad(uint8_t id)
{
    return getCurrentLoad(&id, 1U);
}

bool DynamixelLL::getMovingStatus(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::MovingStatus);
}

bool DynamixelLL::getMovingStatus(uint8_t id)
{
    return getMovingStatus(&id, 1U);
}

bool DynamixelLL::getPresentPosition(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::PresentPosition);
}

bool DynamixelLL::getPresentPosition(uint8_t id)
{
    return getPresentPosition(&id, 1U);
}

bool DynamixelLL::getPresentVelocityRpm(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::PresentVelocity);
}

bool DynamixelLL::getPresentVelocityRpm(uint8_t id)
{
    return getPresentVelocityRpm(&id, 1U);
}

bool DynamixelLL::getHardwareErrorStatus(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::HardwareError);
}

bool DynamixelLL::getHardwareErrorStatus(uint8_t id)
{
    return getHardwareErrorStatus(&id, 1U);
}

bool DynamixelLL::getPresentTemperature(const uint8_t* ids, uint8_t count)
{
    return startRead(ids, count, DxlRegister::Temperature);
}

bool DynamixelLL::getPresentTemperature(uint8_t id)
{
    return getPresentTemperature(&id, 1U);
}

bool DynamixelLL::movingStatusResult(uint8_t id, DxlMovingStatus& status) const
{
    uint8_t raw = 0U;
    if (!result(id, raw))
    {
        return false;
    }
    status = {raw, static_cast<DxlVelocityProfile>((raw >> 4U) & 3U),
              (raw & 8U) != 0U, (raw & 2U) != 0U, (raw & 1U) != 0U};
    return true;
}

bool DynamixelLL::velocityResult(uint8_t id, float& rpm) const
{
    int32_t raw = 0;
    if (!result(id, raw))
    {
        return false;
    }
    rpm = raw * 0.229f;
    return true;
}

namespace
{
/**
 * @brief Clamp a signed value symmetrically.
 * @param value Input value.
 * @param limit Positive magnitude limit.
 * @return Clamped value.
 */
int32_t limitSigned(int32_t value, int32_t limit)
{
    return value > limit ? limit : (value < -limit ? -limit : value);
}

/**
 * @brief Convert and validate all group values before submitting one request.
 * @tparam T Input element type.
 * @tparam Convert Conversion function returning true for valid input.
 * @param bus Request interface.
 * @param ids Servo ID array.
 * @param count Number of motors.
 * @param reg Target register.
 * @param input One value per motor.
 * @param convert Conversion to raw register bits.
 * @return True if all values are valid and submission is accepted.
 */
template <typename T, typename Convert>
bool mappedWrite(DynamixelLL& bus, const uint8_t* ids, uint8_t count, DxlRegister reg, const T* input, Convert convert)
{
    if (!bus.ready() || !validIds(ids, count) || !input)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        if (!convert(input[i], raw[i]))
        {
            return false;
        }
    }
    return bus.startWrite(ids, count, reg, raw);
}

/**
 * @brief Encode the three supported Drive Mode flags.
 * @param autoTorque Enable torque on goal update.
 * @param timeBased Select time-based profile.
 * @param reverse Reverse rotation direction.
 * @return Raw Drive Mode bits.
 */
uint32_t driveBits(bool autoTorque, bool timeBased, bool reverse)
{
    return (autoTorque ? 8U : 0U) | (timeBased ? 4U : 0U) | (reverse ? 1U : 0U);
}

/**
 * @brief Get the profile velocity/duration limit for the selected mode.
 * @param timeBased True for time-based profiles.
 * @return Maximum raw register value.
 */
uint32_t velocityLimit(bool timeBased)
{
    return timeBased ? 32737U : 32767U;
}

/**
 * @brief Get the profile acceleration limit, including the time-based half-duration constraint.
 * @param timeBased True for time-based profiles.
 * @param profileVelocity Current Profile Velocity register value.
 * @return Maximum raw acceleration or acceleration-time value.
 */
uint32_t accelerationLimit(bool timeBased, uint32_t profileVelocity)
{
    uint32_t limit = velocityLimit(timeBased);
    if (timeBased && profileVelocity != 0U && profileVelocity / 2U < limit)
    {
        limit = profileVelocity / 2U;
    }
    return limit;
}
} // namespace

bool DynamixelLL::writeValue(uint8_t id, DxlRegister reg, uint32_t value)
{
    return startWrite(&id, 1U, reg, &value);
}

bool DynamixelLL::setID(uint8_t id, uint8_t newID)
{
    return setID(&id, 1U, &newID);
}

bool DynamixelLL::setBaudRate(uint8_t id, uint8_t baudRate)
{
    return setBaudRate(&id, 1U, &baudRate);
}

bool DynamixelLL::setReturnDelayTime(uint8_t id, uint8_t delayTime)
{
    return setReturnDelayTime(&id, 1U, &delayTime);
}

bool DynamixelLL::ledOff(uint8_t id)
{
    return setLED(id, false);
}

bool DynamixelLL::setLED(uint8_t id, bool enable)
{
    return setLED(&id, 1U, &enable);
}

bool DynamixelLL::setHomingOffset(uint8_t id, int32_t offset)
{
    return setHomingOffset(&id, 1U, &offset);
}

bool DynamixelLL::setHomingOffsetA(uint8_t id, float degrees)
{
    return setHomingOffsetA(&id, 1U, &degrees);
}

bool DynamixelLL::setGoalPositionPcm(uint8_t id, uint16_t position)
{
    return setGoalPositionPcm(&id, 1U, &position);
}

bool DynamixelLL::setGoalPositionAPcm(uint8_t id, float degrees)
{
    return setGoalPositionAPcm(&id, 1U, &degrees);
}

bool DynamixelLL::setGoalPositionEpcm(uint8_t id, int32_t position)
{
    return setGoalPositionEpcm(&id, 1U, &position);
}

bool DynamixelLL::setTorqueEnable(uint8_t id, bool enable)
{
    return setTorqueEnable(&id, 1U, &enable);
}

bool DynamixelLL::setOperatingMode(uint8_t id, uint8_t mode)
{
    return setOperatingMode(&id, 1U, &mode);
}

bool DynamixelLL::setStatusReturnLevel(uint8_t id, uint8_t level)
{
    return setStatusReturnLevel(&id, 1U, &level);
}

bool DynamixelLL::setDriveMode(uint8_t id, bool torqueOnByGoalUpdate, bool timeBasedProfile, bool reverseMode)
{
    return setDriveMode(&id, 1U, &torqueOnByGoalUpdate, &timeBasedProfile, &reverseMode);
}

bool DynamixelLL::setProfileVelocity(uint8_t id, uint32_t velocity, bool timeBasedProfile)
{
    return setProfileVelocity(&id, 1U, &velocity, &timeBasedProfile);
}

bool DynamixelLL::setProfileAcceleration(uint8_t id,
                                         uint32_t acceleration,
                                         bool timeBasedProfile,
                                         uint32_t profileVelocity)
{
    return setProfileAcceleration(&id, 1U, &acceleration, &timeBasedProfile, &profileVelocity);
}

bool DynamixelLL::setGoalPWM(uint8_t id, int16_t pwm)
{
    return writeValue(id, DxlRegister::GoalPWM, static_cast<uint32_t>(limitSigned(pwm, 885)));
}

bool DynamixelLL::setGoalCurrent(uint8_t id, int16_t current)
{
    return writeValue(id, DxlRegister::GoalCurrent, static_cast<uint32_t>(limitSigned(current, 2047)));
}

bool DynamixelLL::setGoalPositionEpcm(const uint8_t* ids, uint8_t count, const int32_t* positions)
{
    if (!validIds(ids, count) || !positions)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        raw[i] = static_cast<uint32_t>(limitSigned(positions[i], 1048575));
    }
    return startWrite(ids, count, DxlRegister::GoalPosition, raw);
}

bool DynamixelLL::setGoalPositionPcm(const uint8_t* ids, uint8_t count, const uint16_t* positions)
{
    if (!validIds(ids, count) || !positions)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        raw[i] = positions[i] > 4095U ? 4095U : positions[i];
    }
    return startWrite(ids, count, DxlRegister::GoalPosition, raw);
}

bool DynamixelLL::setHomingOffset(const uint8_t* ids, uint8_t count, const int32_t* offsets)
{
    if (!validIds(ids, count) || !offsets)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        raw[i] = static_cast<uint32_t>(limitSigned(offsets[i], 1044479));
    }
    return startWrite(ids, count, DxlRegister::HomingOffset, raw);
}

bool DynamixelLL::setHomingOffsetA(const uint8_t* ids, uint8_t count, const float* degrees)
{
    if (!validIds(ids, count) || !degrees)
    {
        return false;
    }
    int32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        if (!std::isfinite(degrees[i]))
        {
            return false;
        }
        const float counts = degrees[i] / 0.088f;
        raw[i] = counts > 1044479.0f ? 1044479 :
                 (counts < -1044479.0f ? -1044479 : static_cast<int32_t>(counts));
    }
    return setHomingOffset(ids, count, raw);
}

bool DynamixelLL::setGoalPositionAPcm(const uint8_t* ids, uint8_t count, const float* degrees)
{
    if (!validIds(ids, count) || !degrees)
    {
        return false;
    }
    uint16_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        if (!std::isfinite(degrees[i]))
        {
            return false;
        }
        const float counts = degrees[i] / 0.088f;
        raw[i] = counts <= 0.0f ? 0U : (counts >= 4095.0f ? 4095U : static_cast<uint16_t>(counts));
    }
    return setGoalPositionPcm(ids, count, raw);
}

bool DynamixelLL::setOperatingMode(const uint8_t* ids, uint8_t count, const uint8_t* modes)
{
    return mappedWrite(*this, ids, count, DxlRegister::OperatingMode, modes,
                       [](uint8_t v, uint32_t& raw)
                       {
                           if (!(v == 0U || v == 1U || v == 3U || v == 4U || v == 5U || v == 16U))
                           {
                               return false;
                           }
                           raw = v;
                           return true;
                       });
}

bool DynamixelLL::setTorqueEnable(const uint8_t* ids, uint8_t count, const bool* enabled)
{
    return mappedWrite(*this, ids, count, DxlRegister::TorqueEnable, enabled,
                       [](bool v, uint32_t& raw)
                       {
                           raw = v ? 1U : 0U;
                           return true;
                       });
}

bool DynamixelLL::setLED(const uint8_t* ids, uint8_t count, const bool* enabled)
{
    return mappedWrite(*this, ids, count, DxlRegister::LED, enabled,
                       [](bool v, uint32_t& raw)
                       {
                           raw = v ? 1U : 0U;
                           return true;
                       });
}

bool DynamixelLL::setStatusReturnLevel(const uint8_t* ids, uint8_t count, const uint8_t* levels)
{
    return mappedWrite(*this, ids, count, DxlRegister::StatusReturnLevel, levels,
                       [](uint8_t v, uint32_t& raw)
                       {
                           if (!(v <= 2U))
                           {
                               return false;
                           }
                           raw = v;
                           return true;
                       });
}

bool DynamixelLL::setID(const uint8_t* ids, uint8_t count, const uint8_t* newIDs)
{
    if (!validIds(newIDs, count))
    {
        return false;
    }
    return mappedWrite(*this, ids, count, DxlRegister::ID, newIDs,
                       [](uint8_t v, uint32_t& raw)
                       {
                           if (!(v < 253U))
                           {
                               return false;
                           }
                           raw = v;
                           return true;
                       });
}

bool DynamixelLL::setBaudRate(const uint8_t* ids, uint8_t count, const uint8_t* baudRates)
{
    return mappedWrite(*this, ids, count, DxlRegister::BaudRate, baudRates,
                       [](uint8_t v, uint32_t& raw)
                       {
                           if (!(v <= 7U))
                           {
                               return false;
                           }
                           raw = v;
                           return true;
                       });
}

bool DynamixelLL::setReturnDelayTime(const uint8_t* ids, uint8_t count, const uint8_t* delays)
{
    return mappedWrite(*this, ids, count, DxlRegister::ReturnDelayTime, delays,
                       [](uint8_t v, uint32_t& raw)
                       {
                           raw = v > 254U ? 254U : v;
                           return true;
                       });
}

bool DynamixelLL::setDriveMode(const uint8_t* ids,
                               uint8_t count,
                               const bool* torqueOnByGoalUpdate,
                               const bool* timeBasedProfile,
                               const bool* reverseMode)
{
    if (!validIds(ids, count) || !torqueOnByGoalUpdate || !timeBasedProfile || !reverseMode)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        raw[i] = driveBits(torqueOnByGoalUpdate[i], timeBasedProfile[i], reverseMode[i]);
    }
    return startWrite(ids, count, DxlRegister::DriveMode, raw);
}

bool DynamixelLL::setProfileVelocity(const uint8_t* ids,
                                     uint8_t count,
                                     const uint32_t* velocities,
                                     const bool* timeBasedProfile)
{
    if (!validIds(ids, count) || !velocities || !timeBasedProfile)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        const uint32_t limit = velocityLimit(timeBasedProfile[i]);
        raw[i] = velocities[i] > limit ? limit : velocities[i];
    }
    return startWrite(ids, count, DxlRegister::ProfileVelocity, raw);
}

bool DynamixelLL::setProfileAcceleration(const uint8_t* ids,
                                         uint8_t count,
                                         const uint32_t* accelerations,
                                         const bool* timeBasedProfile,
                                         const uint32_t* profileVelocities)
{
    if (!validIds(ids, count) || !accelerations || !timeBasedProfile || !profileVelocities)
    {
        return false;
    }
    uint32_t raw[DXL_DMA_MAX_REPLIES];
    for (uint8_t i = 0; i < count; ++i)
    {
        const uint32_t limit = accelerationLimit(timeBasedProfile[i], profileVelocities[i]);
        raw[i] = accelerations[i] > limit ? limit : accelerations[i];
    }
    return startWrite(ids, count, DxlRegister::ProfileAcceleration, raw);
}
