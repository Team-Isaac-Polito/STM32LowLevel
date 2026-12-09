/**
 * @file DynamixelControl.h
 * @brief RESEQ motor control FSMs and arbitration for one Dynamixel bus.
 *
 * The application calls start() after peripheral initialization and tick() from a single foreground context. Each FSM
 * submits a nonblocking request and consumes its result before releasing the bus.
 */

#ifndef DYNAMIXEL_CONTROL_H
#define DYNAMIXEL_CONTROL_H

#include <cstdint>
#include "DynamixelLL.h"
#include "mod_config.h"
#include "definitions.h"

class CanWrapper;

/** @brief RESEQ-specific motor operations and exclusive bus arbitration. */
class DynamixelControl
{
  public:
    /**
     * @brief Bind the application CAN interface and the selected USART bus.
     * @param can CAN interface; must outlive the controller.
     * @param uart USART2 or USART3.
     */
    DynamixelControl(CanWrapper& can, USART_TypeDef* uart);

    // A controller owns its in-flight request and cannot be copied.
    DynamixelControl(const DynamixelControl&) = delete;
    DynamixelControl& operator=(const DynamixelControl&) = delete;

    /**
     * @brief Schedule initial motor configuration after the power-up settling interval.
     * @param now Current HAL tick in milliseconds.
     */
    void start(uint32_t now);

    /**
     * @brief Check whether startup motor configuration and homing have succeeded.
     * @return True when normal motor commands may be accepted.
     */
    bool ready() const;

    /**
     * @brief Service the active transaction and arbitrate the next eligible request.
     * @param now Current HAL tick in milliseconds.
     * @note Does not wait for DMA or servo replies. A requested Flash save remains synchronous.
     */
    void tick(uint32_t now);

    /**
     * @brief Decode a CAN motor command into its mailbox or maintenance request.
     * @param msgId CAN message type identifier.
     * @param msgData CAN-FD payload buffer (at least 64 bytes, as supplied by CanWrapper).
     */
    void command(uint8_t msgId, const uint8_t* msgData);

    /**
     * @brief Invalidate pending motion and request priority velocity stops.
     * @note An outstanding on-wire transaction is allowed to finish; stale results are discarded.
     */
    void stop();

#ifdef DEBUG
    /**
     * @brief Print aggregated DMA performance counters through LOG_DEBUG.
     * @param now Current HAL tick in milliseconds.
     * @note Call outside tick() so USB logging is not part of the measured service time.
     */
    void reportDmaPerformance(uint32_t now);
#endif // DEBUG

  private:
#ifdef MODC_ARM
    /** @brief Physical gripper operating state. */
    enum class BeakState : uint8_t
    {
        Idle,     ///< No active command, motor at last known position
        Gripping, ///< Close command sent, waiting for load/position confirmation
        Holding,  ///< Grip confirmed, maintaining position with hold PWM
        Opening   ///< Open command sent, moving to open position
    };
#endif // MODC_ARM

    /** @brief FSM owning the outstanding bus transaction. */
    enum class Owner : uint8_t
    {
        None,
        Stop,
        Motion,
        Feedback,
        Maintenance,
        Beak,
        Cable
    };

    /** @brief Motor groups available on the configured robot module. */
    enum class Group : uint8_t
    {
        Traction,
        Arm,
        Joint,
        JointRoll,
        Cable,
        End
    };

    /** @brief Latest-value motion mailboxes serviced in round-robin order. */
    enum class Motion : uint8_t
    {
        Traction,
        Arm,
        JointPitch,
        JointRoll,
        Cable,
        Count
    };

    /** @brief Deferred maintenance commands accepted from CAN. */
    enum class MaintenanceCommand : uint8_t
    {
        None,
        RebootTraction,
        RebootArm,
        HomeArm,
        CaptureArmHome,
        CaptureCableHome
    };

    /** @brief Current phase of the maintenance FSM. */
    enum class MaintenanceState : uint8_t
    {
        Idle,
        Configure,
        Verify,
        Reboot,
        RebootDelay,
        HomeRead,
        HomeWrite,
        HomeDelay,
        CaptureRead,
        CaptureWrite,
        TorqueWrite,
        TorqueVerify
    };

    /** @brief Ordered steps of motor configuration and readback. */
    enum class ConfigStep : uint8_t
    {
        Disable,
        ReturnLevel,
        CheckDisabled,
        CheckReturn,
        Drive,
        Mode,
        ProfileVelocity,
        ProfileAcceleration,
        ReadPosition,
        Goal,
        BeakPWM,
        CableCurrent,
        Enable,
        BeakHome,
        Finish
    };

    /** @brief Current register read in a periodic feedback cycle. */
    enum class FeedbackStep : uint8_t
    {
        Idle,
        TractionVelocity,
        TractionErrors,
        ArmVelocity,
        ArmErrors,
        JointPitch,
        JointRoll,
        CablePosition,
        CableLoad
    };

    /** @brief View of a motor ID array; does not own storage. */
    struct MotorGroup
    {
        const uint8_t* ids; ///< Non-owning pointer to motor IDs.
        uint8_t count;      ///< Number of motors.
    };

    /** @brief Persistent state for configuration, reboot, homing and torque operations. */
    struct MaintenanceContext
    {
        MaintenanceState state = MaintenanceState::Idle;   ///< Active maintenance phase.
        ConfigStep step = ConfigStep::Disable;             ///< Current configuration step.
        Group group = Group::Traction;                     ///< Motor group under maintenance.
        bool startup = false;                              ///< Continue through remaining groups during startup.
        bool persist = false;                              ///< Persist captured home positions to Flash.
        uint32_t due = 0U;                                 ///< Earliest tick for the next operation.
        uint32_t homeStarted = 0U;                         ///< Tick at the beginning of homing.
        uint8_t rebootIndex = 0U;                          ///< Index of the motor currently being rebooted.
        int32_t positions[DXL_DMA_MAX_REPLIES] = {};       ///< Captured position values.
        DxlRegister verifyReg = DxlRegister::TorqueEnable; ///< Register selected for readback.
        MotorGroup verifyGroup = {};                       ///< Group selected for readback.
        uint32_t expected[DXL_DMA_MAX_REPLIES] = {};       ///< Expected raw values in group order.
        bool verifyWrite = false;                          ///< A configuration write requires readback.
        float homeVelocity[6] = {};                        ///< Calculated arm homing velocities (RPM).
        bool homeReached = false;                          ///< All arm motors are within home tolerance.
        uint16_t torqueBits = 0U;                          ///< Active CAN torque-enable mask.
    };

#ifdef MODC_ARM
    /** @brief Next asynchronous gripper transaction. */
    enum class BeakIO : uint8_t
    {
        Idle,
        CommandPWM,
        CommandPosition,
        GripLoad,
        GripPosition,
        GripHold,
        OpenPosition,
        OpenGoal,
        OpenPWM,
        HoldLoad,
        HoldTemperature,
        HoldError,
        HoldPWM,
        SafePWM
    };
#endif // MODC_ARM

#ifdef MODC_CABLE_ROL
    /** @brief Next asynchronous cable-compliance transaction. */
    enum class CableIO : uint8_t
    {
        Idle,
        Load,
        Position,
        Error,
        Goal
    };
#endif // MODC_CABLE_ROL

    // Internal FSM operations.
#ifdef MODC_ARM
    /**
     * @brief Load saved arm home positions from Flash.
     * @return True if the magic sentinel is valid; otherwise retain defaults.
     */
    bool loadHomePositions();

    /**
     * @brief Save seven arm home positions and the magic sentinel to Flash.
     * @return True if erase and all writes succeed.
     * @note Flash programming is synchronous.
     */
    bool saveHomePositions();
#endif // MODC_ARM

    /**
     * @brief Get the IDs of a motor group supported by the compiled module.
     * @param group Motor group to look up.
     * @return ID array and count; an empty view if unavailable.
     */
    static MotorGroup motorGroup(Group group);

    /**
     * @brief Find the next available motor group in configuration order.
     * @param group Current motor group.
     * @param includeRoll Whether to include the optional joint-roll motor.
     * @return Next supported group, or Group::End.
     */
    static Group nextGroup(Group group, bool includeRoll);

    /**
     * @brief Limit an extended-position goal to +/-1048575 encoder counts.
     * @param position Requested position before narrowing.
     * @return Position within the allowed range.
     */
    static int32_t clampPosition(int64_t position);

    /**
     * @brief Clamp signed extended-position bits and encode them for a register write.
     * @param raw Raw 32-bit position register value.
     * @return Clamped signed position represented as unsigned bits.
     */
    static uint32_t positionBits(uint32_t raw);

#if defined(MODC_JOINT) || defined(MODC_CABLE_ROL)
    /**
     * @brief Calculate a safe extended-position goal relative to home.
     * @param home Home position in encoder counts.
     * @param offset Requested offset in encoder counts.
     * @param[out] result Clamped position; unchanged if the input is invalid.
     * @return True if the offset is finite and representable.
     */
    static bool positionFromOffset(int32_t home, double offset, int32_t& result);
#endif // defined(MODC_JOINT) || defined(MODC_CABLE_ROL)

    /**
     * @brief Check whether a tick-based deadline has been reached.
     * @param now Current HAL tick in milliseconds.
     * @param deadline Earliest execution tick.
     * @return True when due, including tick rollover for intervals below 2^31 ms.
     */
    static bool deadlineReached(uint32_t now, uint32_t deadline);

    /**
     * @brief Assign the bus owner only when a logical request is accepted.
     * @param who FSM submitting the request.
     * @param accepted Result of the nonblocking submission.
     * @return The submission result.
     */
    bool claimRequest(Owner who, bool accepted);

    /**
     * @brief Submit a register read and assign its owner.
     * @param who Requesting FSM.
     * @param group Target motors.
     * @param reg Register to read.
     * @return True if accepted for completion reporting.
     */
    bool submitRead(Owner who, MotorGroup group, DxlRegister reg);

    /**
     * @brief Submit a register write, clamping extended-position goals.
     * @param who Requesting FSM.
     * @param group Target motors.
     * @param reg Register to write.
     * @param values One raw value per motor.
     * @param broadcast Force a write without status replies.
     * @return True if accepted for completion reporting.
     */
    bool submitWrite(Owner who, MotorGroup group, DxlRegister reg, const uint32_t* values, bool broadcast = false);

    /**
     * @brief Submit a register write for a single-motor group.
     * @param who Requesting FSM.
     * @param group Single target motor.
     * @param reg Register to write.
     * @param value Raw register bits.
     * @return True if accepted for completion reporting.
     */
    bool submitSingleWrite(Owner who, MotorGroup group, DxlRegister reg, uint32_t value);

    /**
     * @brief Retrieve validated values for every motor in a completed group request.
     * @tparam T Integer type matching the register width.
     * @param group Target motors in result order.
     * @param[out] values Destination array of group.count elements.
     * @return True if every motor returned a valid value.
     */
    template <typename T>
    bool getGroupResults(MotorGroup group, T* values) const;

    /**
     * @brief Check whether any velocity-stop request remains pending.
     * @return True while at least one group still needs a stop transmission.
     */
    bool hasPendingStops() const;

    /**
     * @brief Submit the next pending zero-velocity command.
     * @return True if a stop request was accepted.
     */
    bool tryStop();

    /**
     * @brief Check whether maintenance prevents normal operations for a motor group.
     * @param group Motor group requesting bus access.
     * @return True if maintenance affects this group.
     * @note Torque configuration affects all motor groups.
     */
    bool maintenanceAffects(Group group) const;

    /**
     * @brief Submit the next eligible latest-value motion setpoint.
     * @return True if a motion request was accepted.
     */
    bool tryMotion();

    /**
     * @brief Advance to the next telemetry register, skipping unsupported groups.
     */
    void nextFeedback();

    /**
     * @brief Start the next eligible telemetry read or reuse a recent cable sample.
     * @param now Current HAL tick in milliseconds.
     * @return True if a bus request was accepted.
     */
    bool tryFeedback(uint32_t now);

    /**
     * @brief Consume a telemetry result and advance the feedback FSM.
     * @param ok True if the whole request completed successfully.
     */
    void finishFeedback(bool ok);

#ifdef MODC_ARM
    /**
     * @brief Submit the next gripper read or write when due.
     * @param now Current HAL tick in milliseconds.
     * @return True if a bus request was accepted.
     */
    bool tryBeak(uint32_t now);

    /**
     * @brief Process a gripper response and select its next I/O state.
     * @param ok True if the request completed successfully.
     * @param now Current HAL tick in milliseconds.
     */
    void finishBeak(bool ok, uint32_t now);
#endif // MODC_ARM

#ifdef MODC_CABLE_ROL
    /**
     * @brief Submit the next cable-compliance transaction when enabled and due.
     * @param now Current HAL tick in milliseconds.
     * @return True if a bus request was accepted.
     */
    bool tryCable(uint32_t now);

    /**
     * @brief Process cable measurements, calculate goals and advance the compliance FSM.
     * @param ok True if the request completed successfully.
     * @param now Current HAL tick in milliseconds.
     */
    void finishCable(bool ok, uint32_t now);
#endif // MODC_CABLE_ROL

    /**
     * @brief Reset the maintenance context and schedule motor configuration.
     * @param group Motor group to configure.
     * @param now Earliest configuration tick in milliseconds.
     * @param startup True during initial module configuration.
     */
    void beginConfiguration(Group group, uint32_t now, bool startup);

    /**
     * @brief Finish maintenance, or configure the next group during startup.
     * @param now Current HAL tick in milliseconds.
     */
    void finishMaintenance(uint32_t now);

    /**
     * @brief Abort failed maintenance and queue velocity-stop requests.
     */
    void failMaintenance();

    /**
     * @brief Submit a configuration write and remember its expected readback.
     * @param group Target motors.
     * @param reg Register to write.
     * @param values Raw register values in group order.
     * @param verify Whether a readback is required.
     * @return True if the write request was accepted.
     */
    bool configWrite(MotorGroup group, DxlRegister reg, const uint32_t* values, bool verify = true);

    /**
     * @brief Compare completed register readback with the expected configuration.
     * @return True if all required values match.
     */
    bool verifyValues() const;

    /**
     * @brief Advance configuration and schedule its settling interval.
     * @param now Current HAL tick in milliseconds.
     */
    void nextConfigStep(uint32_t now);

    /**
     * @brief Submit or advance the current configuration step.
     * @param now Current HAL tick in milliseconds.
     * @return True if a bus request was accepted.
     */
    bool tryConfiguration(uint32_t now);

#ifdef MODC_CABLE_ROL
    /**
     * @brief Save the cable home position and magic sentinel to Flash.
     * @note Flash programming is synchronous.
     */
    void saveCableHome();
#endif // MODC_CABLE_ROL

    /**
     * @brief Promote a queued maintenance or torque command to the active FSM.
     * @param now Current HAL tick in milliseconds.
     */
    void startPendingMaintenance(uint32_t now);

    /**
     * @brief Map a motor group and index to its CAN torque-mask bit.
     * @param group Motor group.
     * @param index Motor index within the group.
     * @return Bit index in the torque-enable mask.
     */
    static uint8_t torqueBit(Group group, uint8_t index);

    /**
     * @brief Advance an eligible maintenance phase or submit its next transaction.
     * @param now Current HAL tick in milliseconds.
     * @return True if a bus request was accepted.
     */
    bool tryMaintenance(uint32_t now);

    /**
     * @brief Process maintenance completion, readback or failure and advance the FSM.
     * @param ok True if the request completed successfully.
     * @param now Current HAL tick in milliseconds.
     */
    void finishMaintenanceRequest(bool ok, uint32_t now);

    /**
     * @brief Select the next eligible background FSM in round-robin order.
     * @param now Current HAL tick in milliseconds.
     * @return True if a bus request was accepted.
     */
    bool tryBackground(uint32_t now);

#ifdef DEBUG
    /** @brief Timing statistics for one reporting interval (cycles, not milliseconds). */
    struct TimingStats
    {
        uint64_t sum = 0U; ///< Sum of sample durations.
        uint32_t count = 0U; ///< Number of samples.
        uint32_t maximum = 0U; ///< Longest sample.

        /**
         * @brief Accumulate a completed sample.
         * @param cycles Measured duration in core cycles.
         */
        void add(uint32_t cycles);

        /**
         * @brief Calculate the average sample duration in microseconds.
         * @return Average, or zero when no samples exist.
         */
        uint32_t meanUs() const;

        /**
         * @brief Convert the longest sample to microseconds.
         * @return Maximum duration in microseconds.
         */
        uint32_t maxUs() const;
    };

    /** @brief Timestamp associated with the latest accepted CAN motion setpoint. */
    struct MotionTiming
    {
        uint32_t cycle = 0U; ///< Cycle at command() entry.
        uint32_t tick = 0U;  ///< HAL tick, used to reject ambiguous DWT wrap intervals.
    };

    /**
     * @brief Account for one foreground read submission or poll.
     * @param before Snapshot before the operation.
     * @param after Snapshot after the operation.
     * @param telemetry True when processing a telemetry request.
     * @note Subtracts this bus's nested IRQ cycles from foreground elapsed cycles.
     *       Unrelated preempting interrupts and probe overhead can still affect estimates.
     */
    void recordDmaService(const DxlDmaTiming& before, const DxlDmaTiming& after, bool telemetry);

    /**
     * @brief Finalize telemetry timing and separate full, partial and canceled cycles.
     * @param complete True for a naturally ended cycle, false for cancellation.
     */
    void finishTelemetryTiming(bool complete);

    /**
     * @brief Record actual DMA-start and USART-TC latency for an accepted motion request.
     * @param timing Snapshot after request completion.
     */
    void finishMotionTiming(const DxlDmaTiming& timing);

    /**
     * @brief Run the existing arbiter for one step.
     * @param now Current HAL tick in milliseconds.
     * @note Used by the debug timing wrapper; no additional waiting.
     */
    void tickMeasured(uint32_t now);

    static constexpr uint32_t DMA_REPORT_MS = 5000U; ///< USB debug reporting interval.
    static constexpr uint32_t DMA_TIMING_LIMIT_MS = 10000U; ///< Below CYCCNT wrap at 170 MHz.
    USART_TypeDef* _timingUart; ///< USART selected by the controller.
    bool _timingEnabled = false; ///< DWT counter successfully enabled.
    uint32_t _lastDmaReport = 0U; ///< Tick of last report.
    TimingStats _dmaService; ///< Elapsed read-submission and active-poll samples.
    TimingStats _motorTick; ///< Elapsed non-maintenance-completion motor-service steps.
    TimingStats _telemetryCpu; ///< Estimated communication CPU cycles per full telemetry cycle.
    TimingStats _telemetryFg; ///< Foreground read/poll cycles with this bus's IRQ time subtracted.
    TimingStats _telemetryIrq; ///< IRQ handler cycles attributed to full telemetry cycles.
    TimingStats _telemetryPartial; ///< Estimated communication CPU cycles for ended but partial cycles.
    uint32_t _telemetryCanceled = 0U; ///< Aborted telemetry cycles, excluded from timing averages.
    bool _telemetryTimingActive = false; ///< A telemetry cycle is being measured.
    bool _telemetryTimingValid = false; ///< No expected telemetry read was skipped or failed.
    uint64_t _telemetryFgCycles = 0U; ///< Accumulated foreground communication cost for the current cycle.
    uint64_t _telemetryIrqCycles = 0U; ///< Accumulated IRQ cost for the current cycle.
    uint32_t _telemetryIrqStart = 0U; ///< IRQ cycle total before starting the current telemetry request.
    bool _telemetryRequestActive = false; ///< A telemetry request is awaiting completion.
    MotionTiming _motionTiming[static_cast<uint8_t>(Motion::Count)] = {}; ///< Latest command timestamps by motion mailbox.
    MotionTiming _activeMotionTiming; ///< Timestamp of the setpoint owned by the active motion request.
    uint32_t _motionSequenceBefore = 0U; ///< Hardware transaction sequence before motion submission.
    Motion _timedMotion = Motion::Count; ///< Active measured motion group, or Count if none.
    TimingStats _motionStart[static_cast<uint8_t>(Motion::Count)] = {}; ///< Command-entry to TX DMA enable samples by group.
    TimingStats _motionTx[static_cast<uint8_t>(Motion::Count)] = {}; ///< Command-entry to USART TC observation samples by group.
    uint32_t _motionNoTx = 0U; ///< Completed motion requests without a valid measured TC.
    uint32_t _motionSuperseded = 0U; ///< Pending motion values replaced by newer CAN commands.
#endif // DEBUG

    // Bus ownership and traction
    CanWrapper& _can;                    ///< CAN interface supplied by the application.
    DynamixelLL _dxl;                    ///< Exclusive foreground request owner for the selected USART.
    static const uint8_t tractionIds[2]; ///< Traction motor IDs in right/left order.
    float _speedsDxl[2] = {0.0f, 0.0f};  ///< Latest traction velocity setpoints in RPM.
    bool _tractionGoalPending = false;   ///< A traction setpoint is waiting for bus access.
    bool _motorsReady = false;           ///< Startup configuration and homing have succeeded.
    Owner _owner = Owner::None;          ///< FSM currently owning the bus request.
    bool _discardResult = false;         ///< Ignore a superseded request when it finishes.
    bool _stopTraction = false;          ///< Traction zero-velocity request is still pending.
    uint8_t _motionCursor = 0U;          ///< Next motion mailbox to consider.
    uint8_t _backgroundCursor = 0U;      ///< Next background FSM to consider.
    bool _backgroundTurn = false;        ///< Give background work the next eligible turn.

    // Feedback
    FeedbackStep _feedback = FeedbackStep::Idle; ///< Current telemetry step.
    uint32_t _feedbackStarted = 0U;              ///< Start tick of the current telemetry cycle.

#ifdef MODC_JOINT
    bool _rollMissing = false;  ///< Optional joint-roll motor did not respond.
    uint32_t _rollProbeMs = 0U; ///< Last optional joint-roll probe tick.
#endif                          // MODC_JOINT

    // Maintenance
    static constexpr uint32_t MOTOR_POWER_UP_MS = 200U; ///< Initial motor power-up delay.
    static constexpr uint32_t CONFIG_SETTLE_MS = 10U;   ///< Register configuration settling interval.
    static constexpr uint32_t REBOOT_SETTLE_MS = 2000U; ///< Motor reboot settling interval.
    static constexpr uint32_t HOME_TIMEOUT_MS = 5000U;  ///< Maximum arm homing duration.
    static constexpr uint32_t HOME_SAMPLE_MS = 20U;     ///< Homing position sampling interval.

    MaintenanceContext _maintenance;                                   ///< Active maintenance context.
    MaintenanceCommand _pendingMaintenance = MaintenanceCommand::None; ///< Latest queued maintenance command.
    bool _persistHome = false;                                         ///< Save the requested home position to Flash.
    uint16_t _pendingTorqueBits = 0U;                                  ///< Latest CAN torque-enable mask.
    bool _torquePending = false;                                       ///< A torque mask is waiting to be applied.

    // Arm and beak
#ifdef MODC_ARM
    static const uint8_t armMotionMotorIds[6]; ///< Six velocity-controlled arm motor IDs.
    static const uint8_t armIds[7];            ///< All arm motor IDs, including the gripper.
    static const uint8_t beakId[1];            ///< Gripper motor ID.
    float _armVelocityPending[6] = {};         ///< Latest arm velocity setpoints in RPM.
    bool _armVelocityGoalPending = false;      ///< An arm velocity setpoint is waiting for bus access.
    static const int32_t armDefaults[7];       ///< Compiled home positions in extended-position counts.
    int32_t _armPos0Mot1Lr[2] = {armDefaults[0], armDefaults[1]}; ///< Arm base motor home positions.
    int32_t _armPos0Mot2 = armDefaults[2];                        ///< Home position of arm J2.
    int32_t _armPos0Mot3 = armDefaults[3];                        ///< Home position of arm J3.
    int32_t _armPos0Mot4 = armDefaults[4];                        ///< Home position of arm J4.
    int32_t _armPos0Mot5 = armDefaults[5];                        ///< Home position of arm J5.
    int32_t _armPos0Mot6 = armDefaults[6];                        ///< Home position of the gripper.
    BeakState _beakState = BeakState::Idle;                       ///< Physical gripper state.
    uint32_t _beakMotionStartMs = 0U;                             ///< Start tick of current gripper motion.
    uint32_t _beakTempCheckMs = 0U;                               ///< Timestamp of last thermal check in HOLDING
    bool _stopArm = false;                                        ///< Arm zero-velocity request is still pending.
    bool _stopWasArm = false;                                     ///< The active stop belongs to the arm.
    bool _preferArmStop = false;                                  ///< Prefer the arm on the next stop arbitration.
    BeakIO _beakIO = BeakIO::Idle;                                ///< Next gripper I/O operation.
    int32_t _beakCommand = 0;                                     ///< Latest requested gripper command.
    int32_t _activeBeakCommand = 0;                               ///< Gripper command currently being executed.
    bool _beakCommandPending = false;                             ///< New gripper command awaiting execution.
    uint32_t _beakSampleMs = 0U;                                  ///< Last gripper load/position sample tick.
    int16_t _beakLoad = 0;                                        ///< Most recent signed gripper load.
    int16_t _beakPWM = 0;                                         ///< Calculated holding PWM.
    static constexpr uint32_t BEAK_SAMPLE_MS = 10U;               ///< Gripper sampling interval in milliseconds.
#endif                                                            // MODC_ARM

    // Inter-module joint
#ifdef MODC_JOINT
    static const uint8_t jointIds[2];     ///< Differential pitch motor IDs.
    int32_t _jointPos0Mot1Lr[2] = {0, 0}; ///< Home positions of the pitch motors.
    int32_t _jointPos0Mot2 = 0;           ///< Home position of the optional roll motor.
    int32_t _jointPosMot1Lr[2] = {0, 0};  ///< Latest pitch goal positions.
    int32_t _jointPosMot2 = 0;            ///< Latest roll goal position.
    static const uint8_t jointRollId[1];  ///< Optional roll motor ID.
    bool _jointPitchPending = false;      ///< Pitch setpoint awaiting bus access.
    bool _jointRollPending = false;       ///< Roll setpoint awaiting bus access.
#endif                                    // MODC_JOINT

    // Cable roller
#ifdef MODC_CABLE_ROL
    int32_t _cableRolPos0 = 0;                                 ///< Home position (DXL units)
    int32_t _cableRolPos = 0;                                  ///< Current setpoint (DXL units)
    bool _cableRolActive = false;                              ///< True when cable roll has been initialized
    uint32_t _cableRolCtrlMs = 0U;                             ///< Timestamp of last control step
    int16_t _cableRolTargetCurrent = CABLE_ROL_TARGET_CURRENT; ///< Target current (= desired tension)
    bool _cableRolCompliance = false;                          ///< True when active compliance is enabled
    static const uint8_t _cableId[1];                          ///< Cable roller motor ID.
    bool _cablePositionPending = false;                        ///< Cable position setpoint awaiting bus access.
    bool _cableSampleValid = false;                            ///< Cached cable position/load pair is valid.
    uint32_t _cableSampleMs = 0U;                              ///< Tick of the cached cable sample.
    int32_t _cableSamplePosition = 0;                          ///< Cached cable position in encoder counts.
    int16_t _cableSampleLoad = 0;                              ///< Cached signed cable load/current register.
    CableIO _cableIO = CableIO::Idle;                          ///< Next compliance I/O operation.
    int16_t _cableLoad = 0;                                    ///< Current compliance-cycle load sample.
    int32_t _cablePosition = 0;                                ///< Current compliance-cycle position sample.
    int32_t _cableGoal = 0;                                    ///< Calculated next compliance goal position.
#endif                                                         // MODC_CABLE_ROL
};
#endif // DYNAMIXEL_CONTROL_H
