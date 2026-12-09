/**
 * @file DynamixelPerf.h
 * @brief Debug-only polling baseline for the Dynamixel DMA performance comparison.
 */

#ifndef DYNAMIXEL_PERF_H
#define DYNAMIXEL_PERF_H

#ifdef DEBUG
#include <cstdint>

namespace DxlPerf
{
/** @brief Motion command categories matching the DMA benchmark. */
enum class Motion : uint8_t
{
    Traction,
    Arm,
    JointPitch,
    JointRoll,
    Cable,
    Count
};

/** @brief Enable DWT CYCCNT after initialization and start the reporting interval. */
void start();

/** @return True when DWT timing is available and the benchmark is running. */
bool enabled();

/** @brief Begin a polling telemetry cycle, excluding non-Dynamixel peripherals. */
void beginTelemetry();

/** @brief Finalize the telemetry cycle and retain full and partial samples separately. */
void endTelemetry();

/**
 * @brief Associate the next polling transmission with a CAN command.
 * @param kind Motion group, or Count for a non-motion command.
 */
void beginMotion(Motion kind);

/** @brief End motion attribution and count missing TX completion observations. */
void endMotion();

/** @brief Record the start of the polling TX loop for the current motion command. */
void txStart();

/** @brief Record observation of the USART wire-level TC flag. */
void txComplete();

/** @brief Print five-second aggregate timing statistics through LOG_DEBUG. */
void report();

/** @brief Measure a single blocking register transaction, including all polling waits. */
class CallScope
{
  public:
    /**
     * @brief Begin timing a read or write.
     * @param read True for register reads, which also contribute to telemetry.
     */
    explicit CallScope(bool read);

    /** @brief Accumulate elapsed time, including on early error returns. */
    ~CallScope();

    CallScope(const CallScope&) = delete;
    CallScope& operator=(const CallScope&) = delete;

    /**
     * @brief Indicate that all expected read responses were valid.
     * @param valid True for a fully sampled read.
     */
    void complete(bool valid);

  private:
    bool _enabled;
    bool _read;
    bool _valid = false;
    uint32_t _started;
};
} // namespace DxlPerf
#endif // DEBUG
#endif // DYNAMIXEL_PERF_H
