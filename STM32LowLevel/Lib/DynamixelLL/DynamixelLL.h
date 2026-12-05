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
    ID = 7,
    BaudRate = 8,
    ReturnDelayTime = 9,
    DriveMode = 10,
    OperatingMode = 11,
    HomingOffset = 20,
    TorqueEnable = 64,
    LED = 65,
    StatusReturnLevel = 68,
    HardwareError = 70,
    GoalPWM = 100,
    GoalCurrent = 102,
    GoalVelocity = 104,
    ProfileAcceleration = 108,
    ProfileVelocity = 112,
    GoalPosition = 116,
    MovingStatus = 123,
    PresentLoad = 126,    ///< XL430: load (0.1%).
    PresentCurrent = 126, ///< XM540: current (2.69 mA).
    PresentVelocity = 128,
    PresentPosition = 132,
    Temperature = 146
};

/** @brief Decoded moving-status register (address 123). */
enum class DxlVelocityProfile : uint8_t
{
    ProfileNotUsed = 0, RECTANGULAR = 1, TRIANGULAR = 2, TRAPEZOIDAL = 3
};

struct DxlMovingStatus
{
    uint8_t raw;
    DxlVelocityProfile profileType;
    bool followingError;
    bool profileOngoing;
    bool inPosition;
};

/** @brief Last decoded status packet for a requested servo, including device errors. */
struct DxlStatusPacket
{
    bool valid;         ///< A structurally valid, CRC-checked status was received.
    uint8_t id;
    uint8_t error;
    uint8_t data[4];    ///< Parameter bytes supported by the register API.
    uint8_t dataLength;
};

/** @brief Decoded ping response (model number and firmware version). */
struct DxlPingResult
{
    uint16_t modelNumber;
    uint8_t firmwareVersion;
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

    /** @brief Submit a REBOOT instruction (same operation as startReboot()). */
    bool reboot(uint8_t id) { return startReboot(id); }

    /**
     * @brief Read an arbitrary control-table address (READ or SYNC_READ).
     * @param ids Distinct servo IDs (1..DXL_DMA_MAX_REPLIES).
     * @param count Number of IDs.
     * @param address Starting register address.
     * @param size Number of bytes per response (1..4).
     * @return True if accepted for completion reporting.
     */
    bool startRead(const uint8_t* ids, uint8_t count, uint16_t address, uint8_t size);

    /**
     * @brief Write an arbitrary control-table address (WRITE or SYNC_WRITE).
     * @param ids Distinct servo IDs (1..DXL_DMA_MAX_REPLIES).
     * @param count Number of IDs.
     * @param address Starting register address.
     * @param size Number of bytes per value (1..4).
     * @param values Raw little-endian register values, one per ID.
     * @param broadcast Force SYNC_WRITE, even for one motor, without a reply.
     * @return True if accepted for completion reporting.
     */
    bool startWrite(const uint8_t* ids, uint8_t count, uint16_t address, uint8_t size,
                    const uint32_t* values, bool broadcast = false);

    /**
     * @brief Read different addresses/widths from distinct motors in one request.
     * @param ids Servo IDs (1..DXL_DMA_MAX_REPLIES).
     * @param addresses One starting register address per motor.
     * @param dataLengths One response width per motor (1..4 bytes).
     * @param count Number of motors.
     * @return True if accepted. Retrieve each value with result() or rawResult().
     */
    bool bulkRead(const uint8_t* ids, const uint16_t* addresses, const uint8_t* dataLengths, uint8_t count);

    /**
     * @brief Write different addresses/widths to distinct motors in one broadcast.
     * @param ids Servo IDs, limited by the encoded DMA packet capacity.
     * @param addresses One starting register address per motor.
     * @param dataLengths One value width per motor (1..4 bytes).
     * @param values One raw value per motor.
     * @param count Number of motors.
     * @return True if accepted; completion confirms TX, not application by the servos.
     */
    bool bulkWrite(const uint8_t* ids, const uint16_t* addresses, const uint8_t* dataLengths,
                   const uint32_t* values, uint8_t count);

    /** @brief Start a unicast PING; retrieve its result with pingResult(). */
    bool ping(uint8_t id);

    /** @brief Decode the model number and firmware version after PING. */
    bool pingResult(uint8_t id, DxlPingResult& value) const;

    /**
     * @brief Start FACTORY_RESET for one servo (0xFF all, 0x01 keep ID, 0x02 keep ID and baud).
     * @note This changes persistent settings; the caller must manage rediscovery and torque.
     */
    bool factoryReset(uint8_t id, uint8_t level);

    /** @brief Start a signed Present Current read (XM540, address 126, 2.69 mA/unit). */
    bool getPresentCurrent(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::PresentCurrent);
    }

    /** @brief Submit the same read for one servo. */
    bool getPresentCurrent(uint8_t id) { return getPresentCurrent(&id, 1U); }

    /** @brief Start a signed Present Load read (XL430, address 126, 0.1%/unit). */
    bool getCurrentLoad(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::PresentLoad);
    }

    /** @brief Submit the same read for one servo. */
    bool getCurrentLoad(uint8_t id) { return getCurrentLoad(&id, 1U); }

    /** @brief Start a Moving Status read; retrieve using movingStatusResult(). */
    bool getMovingStatus(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::MovingStatus);
    }

    /** @brief Submit the same read for one servo. */
    bool getMovingStatus(uint8_t id) { return getMovingStatus(&id, 1U); }

    /** @brief Decode Moving Status from a completed request. */
    bool movingStatusResult(uint8_t id, DxlMovingStatus& status) const;

    /** @brief Start a Present Position read (signed encoder counts). */
    bool getPresentPosition(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::PresentPosition);
    }

    /** @brief Submit the same read for one servo. */
    bool getPresentPosition(uint8_t id) { return getPresentPosition(&id, 1U); }

    /** @brief Start a Present Velocity read; retrieve RPM using velocityResult(). */
    bool getPresentVelocityRpm(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::PresentVelocity);
    }

    /** @brief Submit the same read for one servo. */
    bool getPresentVelocityRpm(uint8_t id) { return getPresentVelocityRpm(&id, 1U); }

    /** @brief Convert a completed Present Velocity read into RPM. */
    bool velocityResult(uint8_t id, float& rpm) const;

    /** @brief Start a Hardware Error Status read, including Alert responses. */
    bool getHardwareErrorStatus(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::HardwareError);
    }

    /** @brief Submit the same read for one servo. */
    bool getHardwareErrorStatus(uint8_t id) { return getHardwareErrorStatus(&id, 1U); }

    /** @brief Start a Present Temperature read (degrees Celsius). */
    bool getPresentTemperature(const uint8_t* ids, uint8_t count)
    {
        return startRead(ids, count, DxlRegister::Temperature);
    }

    /** @brief Submit the same read for one servo. */
    bool getPresentTemperature(uint8_t id) { return getPresentTemperature(&id, 1U); }

    /** @brief Set a servo's ID (0..252); disable torque first. */
    bool setID(uint8_t id, uint8_t newID);

    /** @brief Set a servo's baud-rate index (0..7); disable torque first. */
    bool setBaudRate(uint8_t id, uint8_t baudRate);

    /** @brief Set return delay in 2 us units, clamped to 254. */
    bool setReturnDelayTime(uint8_t id, uint8_t delayTime);

    /** @brief Set LED state (address 65). */
    bool setLED(uint8_t id, bool enable);

    /** @brief Turn off a servo LED. */
    bool ledOff(uint8_t id) { return setLED(id, false); }

    /** @brief Set homing offset in encoder counts, clamped to +/-1044479. */
    bool setHomingOffset(uint8_t id, int32_t offset);

    /** @brief Set homing offset in degrees (0.088 degrees/count). */
    bool setHomingOffsetA(uint8_t id, float degrees);

    /** @brief Set single-turn position in counts, clamped to 0..4095. */
    bool setGoalPositionPcm(uint8_t id, uint16_t position);

    /** @brief Set single-turn position in degrees, clamped to 0..360 degrees. */
    bool setGoalPositionAPcm(uint8_t id, float degrees);

    /** @brief Set extended position in counts, clamped to +/-1048575. */
    bool setGoalPositionEpcm(uint8_t id, int32_t position);

    /** @brief Set torque enable for one servo. */
    bool setTorqueEnable(uint8_t id, bool enable);

    /** @brief Set operating mode (0, 1, 3, 4, 5 or 16; model-dependent). */
    bool setOperatingMode(uint8_t id, uint8_t mode);

    /** @brief Set status return level (0..2); use broadcast write if replies are disabled. */
    bool setStatusReturnLevel(uint8_t id, uint8_t level);

    /** @brief Set drive mode bits: auto torque, time-based profile, reverse direction. */
    bool setDriveMode(uint8_t id, bool torqueOnByGoalUpdate, bool timeBasedProfile, bool reverseMode);

    /** @brief Set profile velocity; caller supplies the configured profile type. */
    bool setProfileVelocity(uint8_t id, uint32_t velocity, bool timeBasedProfile);

    /**
     * @brief Set profile acceleration with the previous profile-dependent limits.
     * @param id Servo ID.
     * @param acceleration Raw acceleration or acceleration time.
     * @param timeBasedProfile True if Drive Mode bit 2 is set.
     * @param profileVelocity Current Profile Velocity register value.
     * @note Read those registers asynchronously first if their values are unknown.
     */
    bool setProfileAcceleration(uint8_t id, uint32_t acceleration, bool timeBasedProfile, uint32_t profileVelocity);

    /** @brief Set PWM in raw units, clamped to +/-885. */
    bool setGoalPWM(uint8_t id, int16_t pwm);

    /** @brief Set current in raw units, clamped to +/-2047 (model-dependent). */
    bool setGoalCurrent(uint8_t id, int16_t current);

    /** @brief Set velocity in RPM using the same limit as startVelocity(). */
    bool setGoalVelocityRpm(uint8_t id, float rpm) { return startVelocity(&id, 1U, &rpm); }

    /** @brief Set operating modes for a group (model-dependent). */
    bool setOperatingMode(const uint8_t* ids, uint8_t count, const uint8_t* modes);

    /** @brief Set torque-enable states for a group. */
    bool setTorqueEnable(const uint8_t* ids, uint8_t count, const bool* enabled);

    /** @brief Set LED states for a group. */
    bool setLED(const uint8_t* ids, uint8_t count, const bool* enabled);

    /** @brief Set status return levels for a group (0..2). */
    bool setStatusReturnLevel(const uint8_t* ids, uint8_t count, const uint8_t* levels);

    /** @brief Set distinct new IDs for a group; disable torque first. */
    bool setID(const uint8_t* ids, uint8_t count, const uint8_t* newIDs);

    /** @brief Set baud-rate indices for a group; disable torque first. */
    bool setBaudRate(const uint8_t* ids, uint8_t count, const uint8_t* baudRates);

    /** @brief Set return delays for a group in 2 us units. */
    bool setReturnDelayTime(const uint8_t* ids, uint8_t count, const uint8_t* delays);
    /** @brief Set drive-mode bits for each servo in a group. */
    bool setDriveMode(const uint8_t* ids, uint8_t count, const bool* torqueOnByGoalUpdate,
                      const bool* timeBasedProfile, const bool* reverseMode);

    /** @brief Set group profile velocities using each servo's configured profile type. */
    bool setProfileVelocity(const uint8_t* ids, uint8_t count, const uint32_t* velocities,
                            const bool* timeBasedProfile);

    /** @brief Set group profile accelerations using each servo's profile type and velocity. */
    bool setProfileAcceleration(const uint8_t* ids, uint8_t count, const uint32_t* accelerations,
                                const bool* timeBasedProfile, const uint32_t* profileVelocities);

    /** @brief Set extended positions for a group, clamped to +/-1048575 counts. */
    bool setGoalPositionEpcm(const uint8_t* ids, uint8_t count, const int32_t* positions);

    /** @brief Set single-turn positions for a group, clamped to 0..4095 counts. */
    bool setGoalPositionPcm(const uint8_t* ids, uint8_t count, const uint16_t* positions);

    /** @brief Set homing offsets for a group, clamped to +/-1044479 counts. */
    bool setHomingOffset(const uint8_t* ids, uint8_t count, const int32_t* offsets);

    /** @brief Set group homing offsets from degrees. */
    bool setHomingOffsetA(const uint8_t* ids, uint8_t count, const float* degrees);

    /** @brief Set group single-turn goals from degrees. */
    bool setGoalPositionAPcm(const uint8_t* ids, uint8_t count, const float* degrees);

    /** @brief Set group velocity goals in RPM. */
    bool setGoalVelocityRpm(const uint8_t* ids, uint8_t count, const float* rpm)
    {
        return startVelocity(ids, count, rpm);
    }

    /** @brief Retrieve a raw 1..4-byte result, zero-extended, after completion/failure. */
    bool rawResult(uint8_t id, uint32_t& value) const;

    /** @brief Retrieve the status error byte, even if the device rejected the instruction. */
    bool statusError(uint8_t id, uint8_t& error) const;

    /**
     * @brief Retrieve the last decoded status packet before release().
     * @return True if a structurally valid status was received for this ID.
     * @note A valid status may still contain a nonzero device error.
     */
    bool statusPacket(uint8_t id, DxlStatusPacket& packet) const;

    /** @brief Print completed status packets via Debug, without waiting for UART replies. */
    void printResponse() const;

    /** @brief Submit an explicit SYNC_READ (at least two distinct IDs). */
    bool syncRead(uint16_t address, uint8_t size, const uint8_t* ids, uint8_t count)
    {
        return count >= 2U && startRead(ids, count, address, size);
    }

    /** @brief Submit a SYNC_WRITE (no motor status response). */
    bool syncWrite(uint16_t address, uint8_t size, const uint8_t* ids,
                   const uint32_t* values, uint8_t count)
    {
        return startWrite(ids, count, address, size, values, true);
    }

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
        if (_state != DxlRequestState::Complete && _state != DxlRequestState::Failed)
        {
            return false;
        }
        for (uint8_t i = 0; i < _count; ++i)
        {
            if (_ids[i] == id && sizeof(T) == _widths[i] && (_valid & (1U << i)))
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
    uint8_t _widths[DXL_DMA_MAX_REPLIES] = {};
    uint8_t _errors[DXL_DMA_MAX_REPLIES] = {};
    uint8_t _receivedWidths[DXL_DMA_MAX_REPLIES] = {};
    uint8_t _seen = 0;
    uint8_t _valid = 0;
    uint8_t _allowAlert = 0;
    bool _quiet = false;
    uint32_t _failedAt = 0;
    static void (*_activity)();

    static uint8_t width(DxlRegister reg);
    bool startPacket(const uint8_t* packet, uint16_t length, const uint8_t* ids,
                     uint8_t replies, const uint8_t* widths, uint8_t allowAlert = 0U);
    bool writeValue(uint8_t id, DxlRegister reg, uint32_t value);
    void collect();
};

#endif // DYNAMIXEL_LL_H
