/**
 * @file DynamixelLL.h
 * @brief Nonblocking Dynamixel Protocol 2.0 transactions on USART2/3.
 * @note One owner per USART, foreground only. The DMA driver owns TX bytes.
 *       No function waits for the UART or a servo response.
 */
#ifndef DYNAMIXEL_LL_H
#define DYNAMIXEL_LL_H

#include <cstdint>
#include <cstring>
#include <type_traits>
#include "DynamixelDMA.h"

/** @brief Control table addresses shared by the XL430/XM540 used on RESEQ. */
enum class DxlRegister : uint16_t
{
    DriveMode = 10,
    OperatingMode = 11,
    TorqueEnable = 64,
    StatusReturnLevel = 68,
    HardwareError = 70,
    GoalPWM = 100,
    GoalCurrent = 102,
    GoalVelocity = 104,
    ProfileAcceleration = 108,
    ProfileVelocity = 112,
    GoalPosition = 116,
    PresentLoad = 126,
    PresentVelocity = 128,
    PresentPosition = 132,
    Temperature = 146
};

/** @brief State of the request owned by the caller. */
enum class DxlRequestState : uint8_t
{
    Idle,
    Pending,
    Complete,
    Failed
};

/**
 * @brief Single-owner, nonblocking request interface to the DMA transport.
 * @note Call poll() from a foreground loop or a future RTOS bus-owner task.
 *       Read results before release(); never release an outstanding request.
 */
class DynamixelLL
{
  public:
    explicit DynamixelLL(USART_TypeDef* uart) : _uart(uart) {}

    DynamixelLL(const DynamixelLL&) = delete;
    DynamixelLL& operator=(const DynamixelLL&) = delete;

    /** @brief True if the next request can be started without waiting. */
    bool ready() const;

    /**
     * @brief Start a READ or SYNC_READ of the selected register.
     * @param ids Servo IDs in the desired result order.
     * @param count Number of distinct IDs (1..DXL_DMA_MAX_REPLIES).
     * @param reg Register to read; width is obtained from its control table.
     * @return True if accepted for completion reporting. Inputs are copied.
     */
    bool startRead(const uint8_t* ids, uint8_t count, DxlRegister reg);

    /**
     * @brief Start a WRITE or SYNC_WRITE. Values are raw register bits.
     * @param ids Servo IDs.
     * @param count Number of distinct IDs.
     * @param reg Register to write.
     * @param values One raw value per ID.
     * @param broadcast Force SYNC_WRITE even for one ID (no status response).
     * @return True if accepted for completion reporting, not necessarily transmitted or applied.
     */
    bool startWrite(const uint8_t* ids, uint8_t count, DxlRegister reg,
                    const uint32_t* values, bool broadcast = false);

    /**
     * @brief Submit velocity setpoints in RPM, clamped to +/-30 RPM.
     * @param ids Servo IDs.
     * @param count Number of IDs.
     * @param rpm One setpoint per ID.
     * @return True if accepted; check poll() for transmission result.
     */
    bool startVelocity(const uint8_t* ids, uint8_t count, const float* rpm);

    /** @brief Reboot one servo, expecting its status response. */
    bool startReboot(uint8_t id);

    /** @brief Process available DMA events and return without waiting. */
    DxlRequestState poll();

    /**
     * @brief Copy a validated register value by motor ID.
     * @tparam T Integer type of the exact register width.
     * @param id Servo ID.
     * @param[out] value Result, unchanged on failure.
     * @return True if this motor supplied a valid, error-free response.
     * @note Partial results can be retrieved even after a request timeout.
     */
    template <typename T>
    bool result(uint8_t id, T& value) const
    {
        static_assert(std::is_integral<T>::value && sizeof(T) <= sizeof(uint32_t),
                      "Dynamixel register results must be integers up to 32 bits");
        if ((_state != DxlRequestState::Complete && _state != DxlRequestState::Failed) ||
            sizeof(T) != _width)
        {
            return false;
        }
        for (uint8_t i = 0; i < _count; ++i)
        {
            if (_ids[i] == id && (_valid & (1U << i)))
            {
                std::memcpy(&value, &_values[i], sizeof(T));
                return true;
            }
        }
        return false;
    }

    /** @brief Release a completed/failed request after its owner consumes it. */
    void release();

    /** @brief Set a short foreground activity callback (e.g. toggle LED). */
    static void setActivityCallback(void (*callback)())
    {
        _activity = callback;
    }

  private:
    USART_TypeDef* _uart;
    DxlRequestState _state = DxlRequestState::Idle;
    uint8_t _ids[DXL_DMA_MAX_REPLIES] = {};
    uint32_t _values[DXL_DMA_MAX_REPLIES] = {};
    uint8_t _count = 0;
    uint8_t _width = 0;
    uint8_t _valid = 0;
    bool _allowAlert = false;
    bool _quiet = false;
    uint32_t _failedAt = 0;
    static void (*_activity)();

    static uint8_t width(DxlRegister reg);
    bool startPacket(uint8_t* packet, uint16_t length, const uint8_t* ids,
                     uint8_t count, uint8_t responseWidth, uint8_t replies, bool allowAlert = false);
    void collect();
};

#endif // DYNAMIXEL_LL_H
