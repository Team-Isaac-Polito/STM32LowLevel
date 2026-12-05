#include "DynamixelControl.h"
#include "main.h"
#include "mod_config.h"
#include "definitions.h"
#include "communication.h"
#include "CanWrapper.h"
#include "DynamixelLL.h"
#include "Debug.h"
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace
{
static CanWrapper* can = nullptr;

// Beak gripper state (MODC_ARM only)
enum class BeakState : uint8_t
{
    IDLE,     ///< No active command, motor at last known position
    GRIPPING, ///< Close command sent, waiting for load/position confirmation
    HOLDING,  ///< Grip confirmed, maintaining position with hold PWM
    OPENING   ///< Open command sent, moving to open position
};

// One foreground owner for the active half-duplex bus.
static DynamixelLL dxl(USART2);

// Traction motors (all modules)
static const uint8_t tractionIds[] = {SERVO_TRACTION_R_ID, SERVO_TRACTION_L_ID};
static float speedsDxl[2] = {0.0f, 0.0f};
static bool tractionGoalPending = false;
static bool motorsReady = false;

#ifdef MODC_ARM
// Arm Dynamixel motors (all on USART2 bus, position control)
static const uint8_t armMotionMotorIds[] = {SERVO_ARM_1A_PITCH_ID,
                                            SERVO_ARM_1B_PITCH_ID,
                                            SERVO_ARM_2_PITCH_ID,
                                            SERVO_ARM_3_ROLL_ID,
                                            SERVO_ARM_4_PITCH_ID,
                                            SERVO_ARM_5_ROLL_ID};
static const uint8_t armIds[] = {SERVO_ARM_1A_PITCH_ID, SERVO_ARM_1B_PITCH_ID,
                                 SERVO_ARM_2_PITCH_ID, SERVO_ARM_3_ROLL_ID,
                                 SERVO_ARM_4_PITCH_ID, SERVO_ARM_5_ROLL_ID, SERVO_ARM_6_BEAK_ID};
static const uint8_t beakId[] = {SERVO_ARM_6_BEAK_ID};
static float armVelocityPending[6] = {};
static bool armVelocityGoalPending = false;

// Arm home positions (DXL ext-pos units) — default from definitions.h ARM_DEFAULT_HOME
static const int32_t armDefaults[] = ARM_DEFAULT_HOME;
static int32_t armPos0Mot1Lr[2] = {armDefaults[0], armDefaults[1]};
static int32_t armPos0Mot2 = armDefaults[2];
static int32_t armPos0Mot3 = armDefaults[3];
static int32_t armPos0Mot4 = armDefaults[4];
static int32_t armPos0Mot5 = armDefaults[5];
static int32_t armPos0Mot6 = armDefaults[6];

// Beak gripper state
static BeakState beakState = BeakState::IDLE;
static uint32_t beakMotionStartMs = 0U;
static uint32_t beakTempCheckMs = 0U; ///< Timestamp of last thermal check in HOLDING

#endif // MODC_ARM

#ifdef MODC_JOINT
// Joint Dynamixel motors (USART2 bus)
static const uint8_t jointIds[] = {SERVO_JOINT_LEFT_ID, SERVO_JOINT_RIGHT_ID};

// Joint home positions
static int32_t jointPos0Mot1Lr[2] = {0, 0};
static int32_t jointPos0Mot2 = 0;

// Joint live setpoint state
static int32_t jointPosMot1Lr[2] = {0, 0};
static int32_t jointPosMot2 = 0;
static const uint8_t jointRollId[] = {SERVO_JOINT_ROLL_ID};
static bool jointPitchPending = false;
static bool jointRollPending = false;
#endif

#ifdef MODC_CABLE_ROL
// Cable roll Dynamixel motor (USART2 bus, ID 10)
static int32_t cableRolPos0 = 0;    ///< Home position (DXL units)
static int32_t cableRolPos = 0;     ///< Current setpoint (DXL units)
static bool cableRolActive = false; ///< True when cable roll has been initialized
// Active compliance state
static uint32_t cableRolCtrlMs = 0U;                             ///< Timestamp of last control step
static int16_t cableRolTargetCurrent = CABLE_ROL_TARGET_CURRENT; ///< Target current (= desired tension)
static bool cableRolCompliance = false;                          ///< True when active compliance is enabled
static const uint8_t cableId[] = {SERVO_CABLE_ROL_ID};
static bool cablePositionPending = false;
static bool cableSampleValid = false;
static uint32_t cableSampleMs = 0U;
static int32_t cableSamplePosition = 0;
static int16_t cableSampleLoad = 0;
#endif

#ifdef MODC_ARM
/**
 * Load arm home positions from the last Flash page (HOME_FLASH_PAGE_ADDR).
 * Returns true and overwrites ARM_pos0_* if the magic sentinel is valid;
 * returns false and leaves the compiled defaults untouched otherwise.
 */
static bool loadHomePositions(void)
{
    const uint32_t* p = reinterpret_cast<const uint32_t*>(HOME_FLASH_PAGE_ADDR);

    if (p[7] != HOME_FLASH_MAGIC)
    {
        LOG_INFO("[Flash] No saved home — using compiled defaults\n");
        return false;
    }

    armPos0Mot1Lr[0] = static_cast<int32_t>(p[0]);
    armPos0Mot1Lr[1] = static_cast<int32_t>(p[1]);
    armPos0Mot2 = static_cast<int32_t>(p[2]);
    armPos0Mot3 = static_cast<int32_t>(p[3]);
    armPos0Mot4 = static_cast<int32_t>(p[4]);
    armPos0Mot5 = static_cast<int32_t>(p[5]);
    armPos0Mot6 = static_cast<int32_t>(p[6]);

    LOG_INFO("[Flash] Home positions loaded from Flash\n");
    return true;
}

/**
 * Write arm home positions to the last Flash page (HOME_FLASH_PAGE_ADDR).
 * Sequence: unlock → page erase → 4 × DWORD writes → lock.
 */
static bool saveHomePositions(void)
{
    // Pack 7 home positions + sentinel into 8-word (32-byte) buffer
    uint32_t buf[8];
    buf[0] = static_cast<uint32_t>(armPos0Mot1Lr[0]);
    buf[1] = static_cast<uint32_t>(armPos0Mot1Lr[1]);
    buf[2] = static_cast<uint32_t>(armPos0Mot2);
    buf[3] = static_cast<uint32_t>(armPos0Mot3);
    buf[4] = static_cast<uint32_t>(armPos0Mot4);
    buf[5] = static_cast<uint32_t>(armPos0Mot5);
    buf[6] = static_cast<uint32_t>(armPos0Mot6);
    buf[7] = HOME_FLASH_MAGIC;

    HAL_FLASH_Unlock();

    // Erase the target page (Bank 2, page 127, 2 KB)
    FLASH_EraseInitTypeDef eraseInit;
    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.Banks = HOME_FLASH_BANK;
    eraseInit.Page = HOME_FLASH_PAGE_NUM;
    eraseInit.NbPages = 1U;
    uint32_t pageError = 0U;

    if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        LOG_WARN("[Flash] Erase failed (page error 0x%08lX)\n", pageError);
        return false;
    }

    // Write 4 DWORDs: each DWORD = two consecutive uint32_t values
    // Little-endian: lower 32 bits → addr+0, upper 32 bits → addr+4
    for (uint32_t i = 0U; i < 4U; i++)
    {
        uint64_t dword = static_cast<uint64_t>(buf[i * 2U]) | (static_cast<uint64_t>(buf[i * 2U + 1U]) << 32U);
        uint32_t addr = HOME_FLASH_PAGE_ADDR + (i * 8U);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, dword) != HAL_OK)
        {
            HAL_FLASH_Lock();
            LOG_WARN("[Flash] Write failed at offset %lu\n", i * 8U);
            return false;
        }
    }

    HAL_FLASH_Lock();
    LOG_INFO("[Flash] Home positions saved to Flash\n");
    return true;
}

#endif // MODC_ARM

// Runtime bus arbitration: exactly one FSM owns the transaction until its
// result is consumed. Nothing in these FSMs waits for a hardware flag.
enum class Owner : uint8_t
{
    None, Stop, Motion, Feedback, Maintenance, Beak, Cable
};
enum class Group : uint8_t
{
    Traction, Arm, Joint, JointRoll, Cable, End
};
enum class Motion : uint8_t
{
    Traction, Arm, JointPitch, JointRoll, Cable, Count
};
enum class MaintenanceCommand : uint8_t
{
    None, RebootTraction, RebootArm, HomeArm, CaptureArmHome, CaptureCableHome
};
enum class MaintenanceState : uint8_t
{
    Idle, Configure, Verify, Reboot, RebootDelay, HomeRead, HomeWrite,
    HomeDelay, CaptureRead, CaptureWrite, TorqueWrite, TorqueVerify
};
enum class ConfigStep : uint8_t
{
    Disable, ReturnLevel, CheckDisabled, CheckReturn, Drive, Mode,
    ProfileVelocity, ProfileAcceleration, ReadPosition, Goal, BeakPWM,
    CableCurrent, Enable, BeakHome, Finish
};
enum class FeedbackStep : uint8_t
{
    Idle, TractionVelocity, TractionErrors, ArmVelocity, ArmErrors,
    JointPitch, JointRoll, CablePosition, CableLoad
};

struct MotorGroup
{
    const uint8_t* ids;
    uint8_t count;
};

static MotorGroup motorGroup(Group group)
{
    switch (group)
    {
        case Group::Traction:
            return {tractionIds, sizeof(tractionIds)};
#ifdef MODC_ARM
        case Group::Arm:
            return {armIds, sizeof(armIds)};
#endif
#ifdef MODC_JOINT
        case Group::Joint:
            return {jointIds, sizeof(jointIds)};
        case Group::JointRoll:
            return {jointRollId, sizeof(jointRollId)};
#endif
#ifdef MODC_CABLE_ROL
        case Group::Cable:
            return {cableId, sizeof(cableId)};
#endif
        default:
            return {nullptr, 0U};
    }
}

static Group nextGroup(Group group, bool includeRoll)
{
    for (uint8_t i = static_cast<uint8_t>(group) + 1U;
         i < static_cast<uint8_t>(Group::End); ++i)
    {
        const auto candidate = static_cast<Group>(i);
        if ((includeRoll || candidate != Group::JointRoll) && motorGroup(candidate).count != 0U)
        {
            return candidate;
        }
    }
    return Group::End;
}

struct MaintenanceContext
{
    MaintenanceState state = MaintenanceState::Idle;
    ConfigStep step = ConfigStep::Disable;
    Group group = Group::Traction;
    bool startup = false;
    bool persist = false;
    uint32_t due = 0U;
    uint32_t homeStarted = 0U;
    uint8_t rebootIndex = 0U;
    int32_t positions[DXL_DMA_MAX_REPLIES] = {};
    DxlRegister verifyReg = DxlRegister::TorqueEnable;
    MotorGroup verifyGroup = {};
    uint32_t expected[DXL_DMA_MAX_REPLIES] = {};
    bool verifyWrite = false;
    float homeVelocity[6] = {};
    bool homeReached = false;
    uint16_t torqueBits = 0U;
};

static MaintenanceContext maintenance;
static MaintenanceCommand pendingMaintenance = MaintenanceCommand::None;
static bool persistHome = false;
static uint16_t pendingTorqueBits = 0U;
static bool torquePending = false;
static Owner owner = Owner::None;
static bool discardResult = false;
static bool stopTraction = false;
#ifdef MODC_ARM
static bool stopArm = false;
#endif
#ifdef MODC_ARM
static bool stopWasArm = false;
static bool preferArmStop = false;
#endif
static uint8_t motionCursor = 0U;
static uint8_t backgroundCursor = 0U;
static bool backgroundTurn = false;
static FeedbackStep feedback = FeedbackStep::Idle;
static uint32_t feedbackStarted = 0U;
#ifdef MODC_JOINT
static bool rollMissing = false;
static uint32_t rollProbeMs = 0U;
#endif

#ifdef MODC_ARM
enum class BeakIO : uint8_t
{
    Idle, CommandPWM, CommandPosition, GripLoad, GripPosition,
    GripHold, OpenPosition, OpenGoal, OpenPWM, HoldLoad,
    HoldTemperature, HoldError, HoldPWM, SafePWM
};
static BeakIO beakIO = BeakIO::Idle;
static int32_t beakCommand = 0;
static int32_t activeBeakCommand = 0;
static bool beakCommandPending = false;
static uint32_t beakSampleMs = 0U;
static int16_t beakLoad = 0;
static int16_t beakPWM = 0;
static constexpr uint32_t BEAK_SAMPLE_MS = 10U;
#endif

#ifdef MODC_CABLE_ROL
enum class CableIO : uint8_t
{
    Idle, Load, Position, Error, Goal
};
static CableIO cableIO = CableIO::Idle;
static int16_t cableLoad = 0;
static int32_t cablePosition = 0;
static int32_t cableGoal = 0;
#endif

// Retain the former extended-position API's motor command limits.
static int32_t clampPosition(int64_t position)
{
    constexpr int32_t limit = 1048575;
    return position > limit ? limit : (position < -limit ? -limit : static_cast<int32_t>(position));
}

static uint32_t positionBits(uint32_t raw)
{
    int32_t position = 0;
    std::memcpy(&position, &raw, sizeof(position));
    return static_cast<uint32_t>(clampPosition(position));
}

#if defined(MODC_JOINT) || defined(MODC_CABLE_ROL)
static bool positionFromOffset(int32_t home, double offset, int32_t& result)
{
    const double limit = static_cast<double>(INT32_MAX) - home;
    const double lower = static_cast<double>(INT32_MIN) - home;
    if (!std::isfinite(offset) || offset > limit || offset < lower)
    {
        return false;
    }
    result = clampPosition(static_cast<int64_t>(home) + static_cast<int64_t>(offset));
    return true;
}

#endif

static bool due(uint32_t now, uint32_t deadline)
{
    return static_cast<int32_t>(now - deadline) >= 0;
}

static bool claim(Owner who, bool accepted)
{
    if (accepted)
    {
        owner = who;
    }
    return accepted;
}

static bool read(Owner who, MotorGroup group, DxlRegister reg)
{
    return claim(who, dxl.startRead(group.ids, group.count, reg));
}

static bool write(Owner who, MotorGroup group, DxlRegister reg, const uint32_t* values,
                  bool broadcast = false)
{
    if (reg == DxlRegister::GoalPosition)
    {
        uint32_t limited[DXL_DMA_MAX_REPLIES] = {};
        for (uint8_t i = 0; i < group.count; ++i)
        {
            limited[i] = positionBits(values[i]);
        }
        return claim(who, dxl.startWrite(group.ids, group.count, reg, limited, broadcast));
    }
    return claim(who, dxl.startWrite(group.ids, group.count, reg, values, broadcast));
}

static bool writeOne(Owner who, MotorGroup group, DxlRegister reg, uint32_t value)
{
    return write(who, group, reg, &value);
}

template <typename T>
static bool results(MotorGroup group, T* values)
{
    bool valid = true;
    for (uint8_t i = 0; i < group.count; ++i)
    {
        valid = dxl.result(group.ids[i], values[i]) && valid;
    }
    return valid;
}

static bool rawResult(uint8_t id, uint32_t& raw)
{
    uint8_t byte = 0;
    uint16_t word = 0;
    if (dxl.result(id, byte))
    {
        raw = byte;
        return true;
    }
    if (dxl.result(id, word))
    {
        raw = word;
        return true;
    }
    return dxl.result(id, raw);
}

static bool stopping()
{
#ifdef MODC_ARM
    return stopTraction || stopArm;
#else
    return stopTraction;
#endif
}

/** @brief Invalidate pending movement; let an on-wire transaction finish safely. */
static void queueStops()
{
    stopTraction = true;
    tractionGoalPending = false;
    speedsDxl[0] = speedsDxl[1] = 0.0f;
#ifdef MODC_ARM
    stopArm = true;
    armVelocityGoalPending = false;
    for (float& rpm : armVelocityPending)
    {
        rpm = 0.0f;
    }
    beakState = BeakState::IDLE;
    beakIO = BeakIO::Idle;
    beakCommandPending = false;
#endif
#ifdef MODC_JOINT
    jointPitchPending = jointRollPending = false;
#endif
#ifdef MODC_CABLE_ROL
    cableRolCompliance = false;
    cablePositionPending = false;
    cableIO = CableIO::Idle;
    cableSampleValid = false;
#endif
    feedback = FeedbackStep::Idle;
    pendingMaintenance = MaintenanceCommand::None;
    torquePending = false;
    if (maintenance.state != MaintenanceState::Idle)
    {
        // An interrupted reconfiguration cannot be assumed safe to use.
        if (maintenance.state == MaintenanceState::Configure ||
            maintenance.state == MaintenanceState::Verify ||
            maintenance.state == MaintenanceState::Reboot ||
            maintenance.state == MaintenanceState::RebootDelay)
        {
            motorsReady = false;
        }
        maintenance.state = MaintenanceState::Idle;
        maintenance.startup = false;
    }
    discardResult = owner != Owner::None && owner != Owner::Stop;
}

static bool tryStop()
{
    static const float zero[6] = {};
#ifdef MODC_ARM
    if (stopArm && (!stopTraction || preferArmStop))
    {
        if (claim(Owner::Stop, dxl.startVelocity(armMotionMotorIds, sizeof(armMotionMotorIds), zero)))
        {
            stopWasArm = true;
            preferArmStop = false;
            return true;
        }
        return false;
    }
#endif
    if (stopTraction && claim(Owner::Stop, dxl.startVelocity(tractionIds, sizeof(tractionIds), zero)))
    {
#ifdef MODC_ARM
        stopWasArm = false;
        preferArmStop = true;
#endif
        return true;
    }
    return false;
}

static bool maintenanceAffects(Group group)
{
    return maintenance.state != MaintenanceState::Idle &&
           (maintenance.group == group ||
            maintenance.state == MaintenanceState::TorqueWrite ||
            maintenance.state == MaintenanceState::TorqueVerify);
}

static bool tryMotion()
{
    if (!motorsReady || stopping() || torquePending)
    {
        return false;
    }
    // Rotate among mailboxes, retaining only the latest setpoint in each.
    constexpr uint8_t count = static_cast<uint8_t>(Motion::Count);
    for (uint8_t n = 0; n < count; ++n)
    {
        const auto kind = static_cast<Motion>((motionCursor + n) % count);
        bool sent = false;
        switch (kind)
        {
            case Motion::Traction:
                if (tractionGoalPending && !maintenanceAffects(Group::Traction))
                {
                    sent = claim(Owner::Motion, dxl.startVelocity(tractionIds, sizeof(tractionIds), speedsDxl));
                    if (sent)
                    {
                        tractionGoalPending = false;
                    }
                }
                break;
#ifdef MODC_ARM
            case Motion::Arm:
                if (armVelocityGoalPending && !maintenanceAffects(Group::Arm))
                {
                    sent = claim(Owner::Motion, dxl.startVelocity(armMotionMotorIds, sizeof(armMotionMotorIds),
                                                                  armVelocityPending));
                    if (sent)
                    {
                        armVelocityGoalPending = false;
                    }
                }
                break;
#endif
#ifdef MODC_JOINT
            case Motion::JointPitch:
                if (jointPitchPending && !maintenanceAffects(Group::Joint))
                {
                    const uint32_t goals[] = {static_cast<uint32_t>(jointPosMot1Lr[0]),
                                              static_cast<uint32_t>(jointPosMot1Lr[1])};
                    sent = write(Owner::Motion, motorGroup(Group::Joint), DxlRegister::GoalPosition, goals);
                    if (sent)
                    {
                        jointPitchPending = false;
                    }
                }
                break;
            case Motion::JointRoll:
                if (jointRollPending && !maintenanceAffects(Group::JointRoll))
                {
                    sent = writeOne(Owner::Motion, motorGroup(Group::JointRoll), DxlRegister::GoalPosition,
                                    static_cast<uint32_t>(jointPosMot2));
                    if (sent)
                    {
                        jointRollPending = false;
                    }
                }
                break;
#endif
#ifdef MODC_CABLE_ROL
            case Motion::Cable:
                if (cablePositionPending && !maintenanceAffects(Group::Cable))
                {
                    sent = writeOne(Owner::Motion, motorGroup(Group::Cable), DxlRegister::GoalPosition,
                                    static_cast<uint32_t>(cableRolPos));
                    if (sent)
                    {
                        cablePositionPending = false;
                    }
                }
                break;
#endif
            default:
                break;
        }
        if (sent)
        {
            motionCursor = (static_cast<uint8_t>(kind) + 1U) % count;
            return true;
        }
    }
    return false;
}

static void nextFeedback()
{
    // Skip capabilities not compiled into this module.
    switch (feedback)
    {
        case FeedbackStep::TractionVelocity:
            feedback = FeedbackStep::TractionErrors;
            break;
        case FeedbackStep::TractionErrors:
#ifdef MODC_ARM
            feedback = FeedbackStep::ArmVelocity;
#elif defined(MODC_JOINT)
            feedback = FeedbackStep::JointPitch;
#else
            feedback = FeedbackStep::Idle;
#endif
            break;
        case FeedbackStep::ArmVelocity:
            feedback = FeedbackStep::ArmErrors;
            break;
        case FeedbackStep::ArmErrors:
            feedback = FeedbackStep::Idle;
            break;
        case FeedbackStep::JointPitch:
            feedback = FeedbackStep::JointRoll;
            break;
        case FeedbackStep::JointRoll:
#ifdef MODC_CABLE_ROL
            feedback = FeedbackStep::CablePosition;
#else
            feedback = FeedbackStep::Idle;
#endif
            break;
        case FeedbackStep::CablePosition:
            feedback = FeedbackStep::CableLoad;
            break;
        default:
            feedback = FeedbackStep::Idle;
            break;
    }
}

static bool tryFeedback(uint32_t now)
{
    if (!motorsReady)
    {
        return false;
    }
    if (feedback == FeedbackStep::Idle)
    {
        if (now - feedbackStarted < DT_TEL)
        {
            return false;
        }
        feedbackStarted = now;
        feedback = FeedbackStep::TractionVelocity;
    }
    // Do not queue missed cycles or query a group being reconfigured.
    switch (feedback)
    {
        case FeedbackStep::TractionVelocity:
        case FeedbackStep::TractionErrors:
            if (maintenanceAffects(Group::Traction))
            {
                nextFeedback();
                return false;
            }
            return read(Owner::Feedback, motorGroup(Group::Traction),
                        feedback == FeedbackStep::TractionVelocity ? DxlRegister::PresentVelocity
                                                                   : DxlRegister::HardwareError);
#ifdef MODC_ARM
        case FeedbackStep::ArmVelocity:
        case FeedbackStep::ArmErrors:
            if (maintenanceAffects(Group::Arm))
            {
                nextFeedback();
                return false;
            }
            return read(Owner::Feedback,
                        feedback == FeedbackStep::ArmVelocity ? MotorGroup{armMotionMotorIds, sizeof(armMotionMotorIds)}
                                                              : motorGroup(Group::Arm),
                        feedback == FeedbackStep::ArmVelocity ? DxlRegister::PresentVelocity
                                                              : DxlRegister::HardwareError);
#endif
#ifdef MODC_JOINT
        case FeedbackStep::JointPitch:
            return read(Owner::Feedback, motorGroup(Group::Joint), DxlRegister::PresentPosition);
        case FeedbackStep::JointRoll:
            if (rollMissing && now - rollProbeMs < 1000U)
            {
                nextFeedback();
                return false;
            }
            rollProbeMs = now;
            return read(Owner::Feedback, motorGroup(Group::JointRoll), DxlRegister::PresentPosition);
#endif
#ifdef MODC_CABLE_ROL
        case FeedbackStep::CablePosition:
        case FeedbackStep::CableLoad:
            if (!cableRolActive || maintenanceAffects(Group::Cable))
            {
                feedback = FeedbackStep::Idle;
                return false;
            }
            if (feedback == FeedbackStep::CablePosition && cableSampleValid &&
                now - cableSampleMs <= DT_TEL)
            {
                float radians = static_cast<float>(cableSamplePosition - cableRolPos0) * DXL_TO_RAD;
                can->sendMessage(CABLE_ROL_FEEDBACK, &radians, 4U);
                can->sendMessage(CABLE_ROL_LOAD_FEEDBACK, &cableSampleLoad, 2U);
                feedback = FeedbackStep::Idle;
                return false;
            }
            return read(Owner::Feedback, motorGroup(Group::Cable),
                        feedback == FeedbackStep::CablePosition ? DxlRegister::PresentPosition
                                                                : DxlRegister::PresentLoad);
#endif
        default:
            feedback = FeedbackStep::Idle;
            return false;
    }
}

static void finishFeedback(bool ok)
{
#ifdef MODC_JOINT
    if (feedback == FeedbackStep::JointRoll)
    {
        rollMissing = !ok;
    }
#endif
    // A missing response cannot be represented as a valid zero measurement
    // in the existing CAN protocol. Omit only the affected feedback frame.
    if (ok)
    {
        switch (feedback)
        {
            case FeedbackStep::TractionVelocity:
            {
                int32_t raw[2] = {};
                if (results(motorGroup(Group::Traction), raw))
                {
                    const float rpm[] = {raw[0] * 0.229f, raw[1] * 0.229f};
                    can->sendMessage(MOTOR_FEEDBACK, rpm, sizeof(rpm));
                }
                break;
            }
            case FeedbackStep::TractionErrors:
            {
                uint8_t errors[2] = {};
                if (results(motorGroup(Group::Traction), errors))
                {
                    can->sendMessage(MOTOR_TRACTION_ERROR_STATUS, errors, sizeof(errors));
                }
                break;
            }
#ifdef MODC_ARM
            case FeedbackStep::ArmVelocity:
            {
                int32_t raw[6] = {};
                if (results({armMotionMotorIds, sizeof(armMotionMotorIds)}, raw))
                {
                    float velocity[6];
                    for (uint8_t i = 0; i < 6U; ++i)
                    {
                        velocity[i] = raw[i] * 0.229f * DXL_RPM_TO_RAD_S;
                    }
                    velocity[4] = -velocity[4];
                    velocity[5] = -velocity[5];
                    can->sendMessage(ARM_VELOCITY_FEEDBACK, velocity, sizeof(velocity));
                }
                break;
            }
            case FeedbackStep::ArmErrors:
            {
                uint8_t errors[7] = {};
                if (results(motorGroup(Group::Arm), errors))
                {
                    can->sendMessage(MOTOR_ARM_ERROR_STATUS, errors, sizeof(errors));
                }
                break;
            }
#endif
#ifdef MODC_JOINT
            case FeedbackStep::JointPitch:
            {
                int32_t pos[2] = {};
                if (results(motorGroup(Group::Joint), pos))
                {
                    const float left = static_cast<float>(pos[0]) - jointPos0Mot1Lr[0];
                    const float right = static_cast<float>(pos[1]) - jointPos0Mot1Lr[1];
                    const float angles[] = {(left + right) * 0.5f * DXL_TO_RAD,
                                            (left - right) * 0.5f * DXL_TO_RAD};
                    can->sendMessage(JOINT_PITCH_1A1B_FEEDBACK, angles, sizeof(angles));
                }
                break;
            }
            case FeedbackStep::JointRoll:
            {
                int32_t pos = 0;
                if (dxl.result(jointRollId[0], pos))
                {
                    float angle = (static_cast<float>(pos) - jointPos0Mot2) * DXL_TO_RAD;
                    can->sendMessage(JOINT_ROLL_2_FEEDBACK, &angle, 4U);
                }
                break;
            }
#endif
#ifdef MODC_CABLE_ROL
            case FeedbackStep::CablePosition:
            {
                int32_t pos = 0;
                if (dxl.result(cableId[0], pos))
                {
                    float radians = (static_cast<float>(pos) - cableRolPos0) * DXL_TO_RAD;
                    can->sendMessage(CABLE_ROL_FEEDBACK, &radians, 4U);
                }
                break;
            }
            case FeedbackStep::CableLoad:
            {
                int16_t load = 0;
                if (dxl.result(cableId[0], load))
                {
                    can->sendMessage(CABLE_ROL_LOAD_FEEDBACK, &load, 2U);
                }
                break;
            }
#endif
            default:
                break;
        }
    }
    nextFeedback();
}

#ifdef MODC_ARM
static bool tryBeak(uint32_t now)
{
    if (!motorsReady || maintenanceAffects(Group::Arm))
    {
        return false;
    }
    const MotorGroup group{beakId, sizeof(beakId)};
    if (beakCommandPending)
    {
        activeBeakCommand = beakCommand;
        beakCommandPending = false;
        beakState = BeakState::IDLE;
        beakIO = BeakIO::CommandPWM;
    }
    if (beakIO == BeakIO::Idle)
    {
        switch (beakState)
        {
            case BeakState::GRIPPING:
            case BeakState::OPENING:
                if (now - beakSampleMs < BEAK_SAMPLE_MS)
                {
                    return false;
                }
                beakSampleMs = now;
                beakIO = beakState == BeakState::GRIPPING ? BeakIO::GripLoad : BeakIO::OpenPosition;
                break;
            case BeakState::HOLDING:
                if (now - beakTempCheckMs < BEAK_HOLD_CTRL_MS)
                {
                    return false;
                }
                beakTempCheckMs = now;
                beakIO = BeakIO::HoldLoad;
                break;
            default:
                return false;
        }
    }
    switch (beakIO)
    {
        case BeakIO::CommandPWM:
        case BeakIO::OpenPWM:
            return writeOne(Owner::Beak, group, DxlRegister::GoalPWM, BEAK_FULL_PWM);
        case BeakIO::CommandPosition:
            return writeOne(Owner::Beak, group, DxlRegister::GoalPosition,
                            static_cast<uint32_t>(activeBeakCommand == 1 ? BEAK_POS_OPEN : BEAK_POS_CLOSE));
        case BeakIO::GripLoad:
        case BeakIO::HoldLoad:
            return read(Owner::Beak, group, DxlRegister::PresentLoad);
        case BeakIO::GripPosition:
        case BeakIO::OpenPosition:
            return read(Owner::Beak, group, DxlRegister::PresentPosition);
        case BeakIO::GripHold:
            return writeOne(Owner::Beak, group, DxlRegister::GoalPWM, BEAK_HOLD_PWM);
        case BeakIO::OpenGoal:
            return writeOne(Owner::Beak, group, DxlRegister::GoalPosition, static_cast<uint32_t>(BEAK_POS_OPEN));
        case BeakIO::HoldTemperature:
            return read(Owner::Beak, group, DxlRegister::Temperature);
        case BeakIO::HoldError:
            return read(Owner::Beak, group, DxlRegister::HardwareError);
        case BeakIO::HoldPWM:
            return writeOne(Owner::Beak, group, DxlRegister::GoalPWM, static_cast<uint16_t>(beakPWM));
        case BeakIO::SafePWM:
            return writeOne(Owner::Beak, group, DxlRegister::GoalPWM, BEAK_HOLD_MIN_PWM);
        default:
            return false;
    }
}

static void finishBeak(bool ok, uint32_t now)
{
    if (beakCommandPending)
    {
        // A newer command supersedes the rest of the old control sequence.
        beakIO = BeakIO::Idle;
        return;
    }
    if (!ok)
    {
        LOG_WARN("[beak] Motor transaction failed; control stopped\n");
        beakState = BeakState::IDLE;
        // Best effort only: do not retry an unacknowledged safety write forever.
        beakIO = beakIO == BeakIO::SafePWM ? BeakIO::Idle : BeakIO::SafePWM;
        return;
    }
    switch (beakIO)
    {
        case BeakIO::CommandPWM:
            beakIO = BeakIO::CommandPosition;
            break;
        case BeakIO::CommandPosition:
            beakState = activeBeakCommand == 1 ? BeakState::OPENING : BeakState::GRIPPING;
            beakMotionStartMs = now;
            beakIO = BeakIO::Idle;
            break;
        case BeakIO::GripLoad:
            if (dxl.result(beakId[0], beakLoad))
            {
                beakIO = BeakIO::GripPosition;
            }
            else
            {
                beakIO = BeakIO::Idle;
            }
            break;
        case BeakIO::GripPosition:
        case BeakIO::OpenPosition:
        {
            int32_t pos = 0;
            const bool valid = dxl.result(beakId[0], pos);
            if (beakIO == BeakIO::GripPosition && valid &&
                (abs(beakLoad) >= BEAK_LOAD_THRESHOLD ||
                 std::fabs(static_cast<float>(pos) - BEAK_POS_CLOSE) <= BEAK_POS_TOLERANCE ||
                 now - beakMotionStartMs > BEAK_TIMEOUT_MS))
            {
                beakIO = BeakIO::GripHold;
            }
            else if (beakIO == BeakIO::OpenPosition && valid &&
                     std::fabs(static_cast<float>(pos) - BEAK_POS_OPEN) <= BEAK_POS_TOLERANCE)
            {
                beakIO = BeakIO::OpenGoal;
            }
            else
            {
                beakIO = BeakIO::Idle;
            }
            break;
        }
        case BeakIO::GripHold:
            beakState = BeakState::HOLDING;
            beakTempCheckMs = now;
            beakIO = BeakIO::Idle;
            break;
        case BeakIO::OpenGoal:
            beakIO = BeakIO::OpenPWM;
            break;
        case BeakIO::OpenPWM:
            beakState = BeakState::IDLE;
            beakIO = BeakIO::Idle;
            break;
        case BeakIO::HoldLoad:
        {
            int16_t load = 0;
            if (dxl.result(beakId[0], load))
            {
                int32_t pwm = BEAK_HOLD_PWM + BEAK_HOLD_KP * (BEAK_HOLD_TARGET_LOAD - abs(load));
                pwm = pwm < BEAK_HOLD_MIN_PWM ? BEAK_HOLD_MIN_PWM : pwm;
                pwm = pwm > BEAK_HOLD_MAX_PWM ? BEAK_HOLD_MAX_PWM : pwm;
                beakPWM = static_cast<int16_t>(pwm);
                beakIO = BeakIO::HoldTemperature;
            }
            else
            {
                beakIO = BeakIO::Idle;
            }
            break;
        }
        case BeakIO::HoldTemperature:
        {
            uint8_t temp = 0U;
            if (!dxl.result(beakId[0], temp) || temp >= BEAK_TEMP_LIMIT)
            {
                beakPWM = BEAK_HOLD_MIN_PWM;
            }
            beakIO = BeakIO::HoldError;
            break;
        }
        case BeakIO::HoldError:
        {
            uint8_t error = 0U;
            if (!dxl.result(beakId[0], error) || error != 0U)
            {
                beakState = BeakState::IDLE;
                beakIO = BeakIO::SafePWM;
                LOG_WARN("[beak] Hardware error; control stopped\n");
            }
            else
            {
                beakIO = BeakIO::HoldPWM;
            }
            break;
        }
        default:
            beakIO = BeakIO::Idle;
            break;
    }
}
#endif

#ifdef MODC_CABLE_ROL
static bool tryCable(uint32_t now)
{
    if (!motorsReady || !cableRolActive || !cableRolCompliance || maintenanceAffects(Group::Cable))
    {
        cableIO = CableIO::Idle;
        return false;
    }
    if (cableIO == CableIO::Idle)
    {
        if (now - cableRolCtrlMs < CABLE_ROL_CTRL_MS)
        {
            return false;
        }
        cableRolCtrlMs = now;
        cableIO = CableIO::Load;
    }
    const auto group = motorGroup(Group::Cable);
    switch (cableIO)
    {
        case CableIO::Load:
            return read(Owner::Cable, group, DxlRegister::PresentLoad);
        case CableIO::Position:
            return read(Owner::Cable, group, DxlRegister::PresentPosition);
        case CableIO::Error:
            return read(Owner::Cable, group, DxlRegister::HardwareError);
        case CableIO::Goal:
            return writeOne(Owner::Cable, group, DxlRegister::GoalPosition, static_cast<uint32_t>(cableGoal));
        default:
            return false;
    }
}

static void finishCable(bool ok, uint32_t now)
{
    if (!cableRolCompliance)
    {
        cableIO = CableIO::Idle;
        return;
    }
    if (!ok)
    {
        cableSampleValid = false;
        cableRolCompliance = false;
        cableIO = CableIO::Idle;
        LOG_WARN("[CableRol] Transaction failed; compliance disabled\n");
        return;
    }
    switch (cableIO)
    {
        case CableIO::Load:
            cableIO = dxl.result(cableId[0], cableLoad) ? CableIO::Position : CableIO::Idle;
            break;
        case CableIO::Position:
            if (dxl.result(cableId[0], cablePosition))
            {
                cableSamplePosition = cablePosition;
                cableSampleLoad = cableLoad;
                cableSampleMs = now;
                cableSampleValid = true;
                cableIO = CableIO::Error;
            }
            else
            {
                cableIO = CableIO::Idle;
            }
            break;
        case CableIO::Error:
        {
            uint8_t error = 0U;
            if (!dxl.result(cableId[0], error) || error != 0U)
            {
                cableRolCompliance = false;
                cableIO = CableIO::Idle;
                break;
            }
            const float deviation = static_cast<float>(cablePosition) - cableRolPos;
            const float currentError = cableRolTargetCurrent - abs(cableLoad);
            // Use a wider accumulator so extreme position differences cannot
            // overflow before the per-step adjustment limit is applied.
            const int64_t positionAdjustment = static_cast<int64_t>(CABLE_ROL_KP_POS * deviation);
            const int64_t currentAdjustment = static_cast<int64_t>(CABLE_ROL_KP * currentError);
            int64_t adjustment = positionAdjustment + currentAdjustment;
            adjustment = adjustment > CABLE_ROL_MAX_ADJUST ? CABLE_ROL_MAX_ADJUST : adjustment;
            adjustment = adjustment < -CABLE_ROL_MAX_ADJUST ? -CABLE_ROL_MAX_ADJUST : adjustment;
            const int64_t goal = static_cast<int64_t>(cableRolPos) + adjustment;
            cableGoal = clampPosition(goal);
            cableIO = CableIO::Goal;
            break;
        }
        case CableIO::Goal:
            cableRolPos = cableGoal;
            cableIO = CableIO::Idle;
            break;
        default:
            cableIO = CableIO::Idle;
            break;
    }
}
#endif

static void beginConfiguration(Group group, uint32_t now, bool startup)
{
    maintenance = {};
    maintenance.group = group;
    maintenance.startup = startup;
    maintenance.state = MaintenanceState::Configure;
    maintenance.due = now;
}

static void startMotorInitialization(uint32_t now)
{
    beginConfiguration(Group::Traction, now + 200U, true);
}

static void finishMaintenance(uint32_t now)
{
    if (maintenance.startup)
    {
        const Group next = nextGroup(maintenance.group, false);
        if (next != Group::End)
        {
            beginConfiguration(next, now, true);
            return;
        }
        motorsReady = true;
        feedbackStarted = now;
        LOG_INFO("[DXL] Motor initialization complete\n");
    }
    maintenance = {};
}

static void failMaintenance()
{
    LOG_WARN("[DXL] Maintenance transaction failed; motion stops queued\n");
    if (maintenance.startup || maintenance.state == MaintenanceState::TorqueWrite ||
        maintenance.state == MaintenanceState::TorqueVerify)
    {
        motorsReady = false;
    }
    queueStops();
}

// Group writes do not have status packets. During configuration, read back
// each critical register before progressing to the next stage.
static bool configWrite(MotorGroup group, DxlRegister reg, const uint32_t* values, bool verify = true)
{
    if (!write(Owner::Maintenance, group, reg, values, true))
    {
        return false;
    }
    maintenance.verifyReg = reg;
    maintenance.verifyGroup = group;
    for (uint8_t i = 0; i < group.count; ++i)
    {
        maintenance.expected[i] = reg == DxlRegister::GoalPosition ? positionBits(values[i]) : values[i];
    }
    maintenance.verifyWrite = verify;
    return true;
}

static bool verifyValues()
{
    for (uint8_t i = 0; i < maintenance.verifyGroup.count; ++i)
    {
        uint32_t actual = 0;
        if (!rawResult(maintenance.verifyGroup.ids[i], actual) || actual != maintenance.expected[i])
        {
            return false;
        }
    }
    return true;
}

static void nextConfigStep(uint32_t now)
{
    maintenance.step = static_cast<ConfigStep>(static_cast<uint8_t>(maintenance.step) + 1U);
    maintenance.due = now + 10U;
    maintenance.state = MaintenanceState::Configure;
    maintenance.verifyWrite = false;
}

static bool tryConfiguration(uint32_t now)
{
    const Group kind = maintenance.group;
    MotorGroup group = motorGroup(kind);
    uint32_t value[DXL_DMA_MAX_REPLIES] = {};
    switch (maintenance.step)
    {
        case ConfigStep::Disable:
            return configWrite(group, DxlRegister::TorqueEnable, value, false);
        case ConfigStep::ReturnLevel:
            for (uint8_t i = 0; i < group.count; ++i)
            {
                value[i] = 2U;
            }
            return configWrite(group, DxlRegister::StatusReturnLevel, value, false);
        case ConfigStep::CheckDisabled:
        case ConfigStep::CheckReturn:
            maintenance.verifyReg = maintenance.step == ConfigStep::CheckDisabled ? DxlRegister::TorqueEnable
                                                                                 : DxlRegister::StatusReturnLevel;
            maintenance.verifyGroup = group;
            for (uint8_t i = 0; i < group.count; ++i)
            {
                maintenance.expected[i] = maintenance.step == ConfigStep::CheckDisabled ? 0U : 2U;
            }
            if (read(Owner::Maintenance, group, maintenance.verifyReg))
            {
                maintenance.state = MaintenanceState::Verify;
                return true;
            }
            return false;
        case ConfigStep::Drive:
            if (kind == Group::Cable)
            {
                nextConfigStep(now);
                return false;
            }
            if (kind == Group::Traction)
            {
                value[0] = 1U; // Right motor is mounted in reverse.
            }
            return configWrite(group, DxlRegister::DriveMode, value);
        case ConfigStep::Mode:
            for (uint8_t i = 0; i < group.count; ++i)
            {
                value[i] = kind == Group::Traction || kind == Group::Arm ? 1U : (kind == Group::Cable ? 5U : 4U);
            }
            if (kind == Group::Arm)
            {
                value[group.count - 1U] = 4U;
            }
            return configWrite(group, DxlRegister::OperatingMode, value);
        case ConfigStep::ProfileVelocity:
            if (kind != Group::Joint && kind != Group::Cable)
            {
                nextConfigStep(now);
                return false;
            }
            for (uint8_t i = 0; i < group.count; ++i)
            {
#ifdef MODC_JOINT
                value[i] = JOINT_PROFILE_VELOCITY;
#endif
#ifdef MODC_CABLE_ROL
                if (kind == Group::Cable)
                {
                    value[i] = CABLE_ROL_PROFILE_VELOCITY;
                }
#endif
            }
            return configWrite(group, DxlRegister::ProfileVelocity, value);
        case ConfigStep::ProfileAcceleration:
            if (kind == Group::Arm)
            {
                --group.count; // Beak uses its own profile.
            }
            for (uint8_t i = 0; i < group.count; ++i)
            {
#ifdef MODC_JOINT
                if (kind == Group::Joint)
                {
                    value[i] = JOINT_PROFILE_ACCELERATION;
                }
#endif
#ifdef MODC_CABLE_ROL
                if (kind == Group::Cable)
                {
                    value[i] = CABLE_ROL_PROFILE_ACCELERATION;
                }
#endif
            }
            return configWrite(group, DxlRegister::ProfileAcceleration, value);
        case ConfigStep::ReadPosition:
            if (kind == Group::Traction)
            {
                nextConfigStep(now);
                return false;
            }
            return read(Owner::Maintenance, group, DxlRegister::PresentPosition);
        case ConfigStep::Goal:
            if (kind == Group::Arm)
            {
                --group.count;
            }
            if (kind == Group::Traction || kind == Group::Arm)
            {
                return configWrite(group, DxlRegister::GoalVelocity, value);
            }
            for (uint8_t i = 0; i < group.count; ++i)
            {
                value[i] = static_cast<uint32_t>(maintenance.positions[i]);
            }
            return configWrite(group, DxlRegister::GoalPosition, value);
        case ConfigStep::BeakPWM:
#ifdef MODC_ARM
            if (kind == Group::Arm)
            {
                return configWrite({beakId, sizeof(beakId)}, DxlRegister::GoalPWM, value);
            }
#endif
            nextConfigStep(now);
            return false;
        case ConfigStep::CableCurrent:
#ifdef MODC_CABLE_ROL
            if (kind == Group::Cable)
            {
                value[0] = CABLE_ROL_HOLD_CURRENT;
                return configWrite(group, DxlRegister::GoalCurrent, value);
            }
#endif
            nextConfigStep(now);
            return false;
        case ConfigStep::Enable:
            for (uint8_t i = 0; i < group.count; ++i)
            {
                value[i] = 1U;
            }
            return configWrite(group, DxlRegister::TorqueEnable, value);
        case ConfigStep::BeakHome:
#ifdef MODC_ARM
            if (kind == Group::Arm)
            {
                armPos0Mot1Lr[0] = armDefaults[0];
                armPos0Mot1Lr[1] = armDefaults[1];
                armPos0Mot2 = armDefaults[2];
                armPos0Mot3 = armDefaults[3];
                armPos0Mot4 = armDefaults[4];
                armPos0Mot5 = armDefaults[5];
                armPos0Mot6 = armDefaults[6];
                (void)loadHomePositions();
                value[0] = static_cast<uint32_t>(armPos0Mot6);
                return configWrite({beakId, sizeof(beakId)}, DxlRegister::GoalPosition, value);
            }
#endif
            nextConfigStep(now);
            return false;
        case ConfigStep::Finish:
#ifdef MODC_ARM
            if (kind == Group::Arm)
            {
                maintenance.state = MaintenanceState::HomeRead;
                maintenance.homeStarted = now;
                return false;
            }
#endif
#ifdef MODC_JOINT
            if (kind == Group::Joint)
            {
                jointPos0Mot1Lr[0] = maintenance.positions[0];
                jointPos0Mot1Lr[1] = maintenance.positions[1];
            }
#endif
#ifdef MODC_CABLE_ROL
            if (kind == Group::Cable)
            {
                cableRolPos0 = cableRolPos = maintenance.positions[0];
                cableRolActive = true;
                cableRolCtrlMs = now;
            }
#endif
            finishMaintenance(now);
            return false;
    }
    return false;
}

#ifdef MODC_CABLE_ROL
static void saveCableHome()
{
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef eraseInit = {};
    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.Banks = HOME_FLASH_BANK;
    eraseInit.Page = HOME_FLASH_PAGE_NUM;
    eraseInit.NbPages = 1U;
    uint32_t pageError = 0U;
    const uint64_t data = static_cast<uint64_t>(static_cast<uint32_t>(cableRolPos0)) |
                          (static_cast<uint64_t>(HOME_FLASH_MAGIC) << 32U);
    if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK ||
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, HOME_FLASH_PAGE_ADDR + 32U, data) != HAL_OK)
    {
        LOG_WARN("[Flash] Cable roll home save failed\n");
    }
    HAL_FLASH_Lock();
}
#endif

static void startPendingMaintenance(uint32_t now)
{
    if (maintenance.state != MaintenanceState::Idle)
    {
        return;
    }
    if (torquePending && (motorsReady || pendingTorqueBits == 0U))
    {
        maintenance = {};
        maintenance.state = MaintenanceState::TorqueWrite;
        maintenance.group = Group::Traction;
        maintenance.torqueBits = pendingTorqueBits;
        torquePending = false;
        return;
    }
    const MaintenanceCommand command = pendingMaintenance;
    if (!motorsReady || command == MaintenanceCommand::None)
    {
        return;
    }
    pendingMaintenance = MaintenanceCommand::None;
    maintenance = {};
    maintenance.persist = persistHome;
    maintenance.due = now;
    switch (command)
    {
        case MaintenanceCommand::RebootTraction:
            tractionGoalPending = false;
            maintenance.group = Group::Traction;
            maintenance.state = MaintenanceState::Reboot;
            break;
#ifdef MODC_ARM
        case MaintenanceCommand::RebootArm:
        case MaintenanceCommand::HomeArm:
        case MaintenanceCommand::CaptureArmHome:
            armVelocityGoalPending = false;
            beakCommandPending = false;
            beakIO = BeakIO::Idle;
            beakState = BeakState::IDLE;
            maintenance.group = Group::Arm;
            maintenance.state = command == MaintenanceCommand::RebootArm ? MaintenanceState::Reboot :
                                (command == MaintenanceCommand::HomeArm ? MaintenanceState::HomeRead :
                                                                         MaintenanceState::CaptureRead);
            maintenance.homeStarted = now;
            break;
#endif
#ifdef MODC_CABLE_ROL
        case MaintenanceCommand::CaptureCableHome:
            cableRolCompliance = false;
            cablePositionPending = false;
            cableIO = CableIO::Idle;
            maintenance.group = Group::Cable;
            maintenance.state = MaintenanceState::CaptureRead;
            break;
#endif
        default:
            break;
    }
}

static uint8_t torqueBit(Group group, uint8_t index)
{
    switch (group)
    {
        case Group::Traction:
            return index;
        case Group::Arm:
        case Group::Joint:
            return 2U + index;
        case Group::JointRoll:
            return 4U;
        case Group::Cable:
            return 5U;
        default:
            return 0U;
    }
}

static bool tryMaintenance(uint32_t now)
{
    if (maintenance.state == MaintenanceState::Idle)
    {
        return false;
    }
    if (!due(now, maintenance.due))
    {
        return false;
    }
    const MotorGroup group = motorGroup(maintenance.group);
    switch (maintenance.state)
    {
        case MaintenanceState::Configure:
            return tryConfiguration(now);
        case MaintenanceState::Verify:
            return read(Owner::Maintenance, maintenance.verifyGroup, maintenance.verifyReg);
        case MaintenanceState::Reboot:
            return claim(Owner::Maintenance, dxl.startReboot(group.ids[maintenance.rebootIndex]));
        case MaintenanceState::RebootDelay:
            beginConfiguration(maintenance.group, now, false);
            return false;
#ifdef MODC_ARM
        case MaintenanceState::HomeDelay:
            maintenance.state = MaintenanceState::HomeRead;
            return false;
        case MaintenanceState::HomeRead:
            if (now - maintenance.homeStarted >= 5000U)
            {
                failMaintenance();
                return false;
            }
            return read(Owner::Maintenance, {armMotionMotorIds, sizeof(armMotionMotorIds)}, DxlRegister::PresentPosition);
        case MaintenanceState::HomeWrite:
            if (now - maintenance.homeStarted >= 5000U && !maintenance.homeReached)
            {
                failMaintenance();
                return false;
            }
            return claim(Owner::Maintenance, dxl.startVelocity(armMotionMotorIds, sizeof(armMotionMotorIds),
                                                               maintenance.homeVelocity));
#endif
        case MaintenanceState::CaptureRead:
            return read(Owner::Maintenance, group, DxlRegister::PresentPosition);
#ifdef MODC_CABLE_ROL
        case MaintenanceState::CaptureWrite:
            return writeOne(Owner::Maintenance, group, DxlRegister::GoalPosition,
                            static_cast<uint32_t>(maintenance.positions[0]));
#endif
        case MaintenanceState::TorqueWrite:
        {
            uint32_t values[DXL_DMA_MAX_REPLIES] = {};
            for (uint8_t i = 0; i < group.count; ++i)
            {
                values[i] = (maintenance.torqueBits >> torqueBit(maintenance.group, i)) & 1U;
            }
            return configWrite(group, DxlRegister::TorqueEnable, values);
        }
        case MaintenanceState::TorqueVerify:
            return read(Owner::Maintenance, maintenance.verifyGroup, DxlRegister::TorqueEnable);
        default:
            return false;
    }
}

static void finishMaintenanceRequest(bool ok, uint32_t now)
{
    const auto group = motorGroup(maintenance.group);
    // A reboot may reset a servo before its status packet is transmitted.
    // Configuration/readback after the settling deadline verifies recovery.
    if (maintenance.state == MaintenanceState::Reboot)
    {
        if (++maintenance.rebootIndex == group.count)
        {
            maintenance.state = MaintenanceState::RebootDelay;
            maintenance.due = now + 2000U;
        }
        return;
    }
    if (maintenance.state == MaintenanceState::TorqueVerify)
    {
        if (!ok || !verifyValues())
        {
            LOG_WARN("[DXL] Torque readback failed for group %u\n", static_cast<unsigned>(maintenance.group));
            // The roll servo may be absent on the current joint hardware.
            if (maintenance.group != Group::JointRoll)
            {
                if (maintenance.torqueBits != 0U)
                {
                    failMaintenance();
                    return;
                }
                motorsReady = false;
            }
        }
        const Group next = nextGroup(maintenance.group, true);
        if (next == Group::End)
        {
            finishMaintenance(now);
        }
        else
        {
            maintenance.group = next;
            maintenance.state = MaintenanceState::TorqueWrite;
        }
        return;
    }
    if (!ok)
    {
        if (maintenance.state == MaintenanceState::TorqueWrite && maintenance.torqueBits == 0U)
        {
            // Continue trying the other motors even when a bus write fails.
            LOG_WARN("[DXL] Torque-off transmission failed for group %u\n", static_cast<unsigned>(maintenance.group));
            motorsReady = false;
            const Group next = nextGroup(maintenance.group, true);
            if (next == Group::End)
            {
                finishMaintenance(now);
            }
            else
            {
                maintenance.group = next;
            }
        }
        else
        {
            failMaintenance();
        }
        return;
    }
    switch (maintenance.state)
    {
        case MaintenanceState::Configure:
            if (maintenance.step == ConfigStep::ReadPosition &&
                !results(group, maintenance.positions))
            {
                failMaintenance();
                return;
            }
            if (maintenance.verifyWrite)
            {
                maintenance.state = MaintenanceState::Verify;
                maintenance.due = now + 10U;
            }
            else
            {
                nextConfigStep(now);
            }
            break;
        case MaintenanceState::Verify:
            if (!verifyValues())
            {
                failMaintenance();
                return;
            }
            nextConfigStep(now);
            break;
#ifdef MODC_ARM
        case MaintenanceState::HomeRead:
        {
            int32_t pos[6] = {};
            if (!results({armMotionMotorIds, sizeof(armMotionMotorIds)}, pos))
            {
                failMaintenance();
                return;
            }
            const int32_t home[] = {armPos0Mot1Lr[0], armPos0Mot1Lr[1], armPos0Mot2,
                                    armPos0Mot3, armPos0Mot4, armPos0Mot5};
            maintenance.homeReached = true;
            for (uint8_t i = 0; i < 6U; ++i)
            {
                const float error = static_cast<float>(home[i]) - pos[i];
                const bool reached = std::fabs(error) <= ARM_HOME_POS_TOLERANCE;
                maintenance.homeReached = maintenance.homeReached && reached;
                maintenance.homeVelocity[i] = reached ? 0.0f : error * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S;
            }
            maintenance.state = MaintenanceState::HomeWrite;
            break;
        }
        case MaintenanceState::HomeWrite:
            if (maintenance.homeReached)
            {
                LOG_INFO("[ARM_HOME] Homing complete\n");
                finishMaintenance(now);
            }
            else
            {
                maintenance.state = MaintenanceState::HomeDelay;
                maintenance.due = now + 20U;
            }
            break;
#endif
        case MaintenanceState::CaptureRead:
            if (!results(group, maintenance.positions))
            {
                failMaintenance();
                return;
            }
#ifdef MODC_ARM
            if (maintenance.group == Group::Arm)
            {
                armPos0Mot1Lr[0] = maintenance.positions[0];
                armPos0Mot1Lr[1] = maintenance.positions[1];
                armPos0Mot2 = maintenance.positions[2];
                armPos0Mot3 = maintenance.positions[3];
                armPos0Mot4 = maintenance.positions[4];
                armPos0Mot5 = maintenance.positions[5];
                armPos0Mot6 = maintenance.positions[6];
                if (maintenance.persist)
                {
                    (void)saveHomePositions();
                }
                finishMaintenance(now);
                break;
            }
#endif
#ifdef MODC_CABLE_ROL
            maintenance.state = MaintenanceState::CaptureWrite;
#endif
            break;
#ifdef MODC_CABLE_ROL
        case MaintenanceState::CaptureWrite:
            cableRolPos0 = cableRolPos = maintenance.positions[0];
            cableSampleValid = false;
            if (maintenance.persist)
            {
                saveCableHome();
            }
            finishMaintenance(now);
            break;
#endif
        case MaintenanceState::TorqueWrite:
            maintenance.state = MaintenanceState::TorqueVerify;
            break;
        default:
            break;
    }
}

static bool tryBackground(uint32_t now)
{
    if (stopping())
    {
        return false;
    }
    // Four bounded foreground FSMs; a rotating cursor prevents a continuous
    // velocity stream or high-rate controller from starving telemetry.
    for (uint8_t n = 0; n < 4U; ++n)
    {
        const uint8_t slot = (backgroundCursor + n) % 4U;
        bool sent = false;
        switch (slot)
        {
            case 0:
                sent = tryMaintenance(now);
                break;
            case 1:
                sent = tryFeedback(now);
                break;
#ifdef MODC_ARM
            case 2:
                sent = tryBeak(now);
                break;
#endif
#ifdef MODC_CABLE_ROL
            case 3:
                sent = tryCable(now);
                break;
#endif
            default:
                break;
        }
        if (stopping())
        {
            return false;
        }
        if (sent)
        {
            backgroundCursor = (slot + 1U) % 4U;
            return true;
        }
    }
    return false;
}

/** @brief Service and arbitrate the bus once; every path returns to main. */
static void tickDynamixel(uint32_t now)
{
    const DxlRequestState state = dxl.poll();
    if (state == DxlRequestState::Complete || state == DxlRequestState::Failed)
    {
        const bool ok = state == DxlRequestState::Complete;
        if (!discardResult)
        {
            switch (owner)
            {
                case Owner::Stop:
                    if (ok)
                    {
#ifdef MODC_ARM
                        if (stopWasArm)
                        {
                            stopArm = false;
                        }
                        else
#endif
                        {
                            stopTraction = false;
                        }
                    }
                    break;
                case Owner::Motion:
                    if (!ok)
                    {
                        queueStops();
                        LOG_WARN("[DXL] Motion transmission failed\n");
                    }
                    break;
                case Owner::Feedback:
                    finishFeedback(ok);
                    break;
                case Owner::Maintenance:
                    finishMaintenanceRequest(ok, now);
                    break;
#ifdef MODC_ARM
                case Owner::Beak:
                    finishBeak(ok, now);
                    break;
#endif
#ifdef MODC_CABLE_ROL
                case Owner::Cable:
                    finishCable(ok, now);
                    break;
#endif
                default:
                    break;
            }
        }
        dxl.release();
        owner = Owner::None;
        discardResult = false;
    }
    if (owner != Owner::None || !dxl.ready())
    {
        return;
    }

    // Explicit all-torque-off commands must not be starved by failed
    // velocity-stop transmissions. Never enable torque from this path.
    if (torquePending && pendingTorqueBits == 0U)
    {
        startPendingMaintenance(now);
    }
    if ((maintenance.state == MaintenanceState::TorqueWrite ||
         maintenance.state == MaintenanceState::TorqueVerify) && maintenance.torqueBits == 0U)
    {
        (void)tryMaintenance(now);
        return;
    }

    // Stops always precede new motion or telemetry, including after failure.
    if (stopping())
    {
        (void)tryStop();
        return;
    }

    startPendingMaintenance(now);
    if (!motorsReady || maintenance.state == MaintenanceState::TorqueWrite ||
        maintenance.state == MaintenanceState::TorqueVerify)
    {
        (void)tryMaintenance(now);
        return;
    }
    if (backgroundTurn && tryBackground(now))
    {
        backgroundTurn = false;
        return;
    }
    if (tryMotion())
    {
        backgroundTurn = true;
        return;
    }
    if (tryBackground(now))
    {
        backgroundTurn = false;
    }
}

/**
 * Dispatch incoming CAN setpoint message. Populated fully in Issue #11.
 * @param msgId     CAN message type identifier (bits[23:16] of extended ID).
 * @param msgData   CAN-FD payload.
 */
static void handleSetpoint(uint8_t msgId, const uint8_t* msgData)
{
    switch (msgId)
    {
        // Traction motors — all modules
        case MOTOR_SETPOINT:
        {
            if (maintenanceAffects(Group::Traction) || torquePending)
            {
                break;
            }
            // Payload layout: bytes[0:3]=right RPM, bytes[4:7]=left RPM.
            // speeds_dxl[0]=left, speeds_dxl[1]=right (matches traction sync-write order).
            memcpy(&speedsDxl[0], msgData, 4);     // right → index 0 → motor 212
            memcpy(&speedsDxl[1], msgData + 4, 4); // left  → index 1 → motor 114

            if (!std::isfinite(speedsDxl[0]) || !std::isfinite(speedsDxl[1]))
            {
                queueStops();
                break;
            }
            float coeff =
                ((speedsDxl[0] + speedsDxl[1]) < 0.0f) ? TRACTION_VELOCITY_COEFF_REV : TRACTION_VELOCITY_COEFF;
            speedsDxl[0] *= coeff;
            speedsDxl[1] *= coeff;

            // Send the newest setpoint when the DMA bus becomes free.
            tractionGoalPending = true;
            LOG_DEBUG("[CAN] MOTOR_SETPOINT: L=%.1f R=%.1f RPM\n", speedsDxl[0], speedsDxl[1]);
            break;
        }

#ifdef MODC_ARM // Robotic arm — MODC_ARM modules only (J1a, J1b, J2, J3, J4, J5 = velocity control, J6 beak = position control)
        case ARM_VELOCITY_SETPOINT:
        {
            if (maintenanceAffects(Group::Arm) || torquePending)
            {
                break;
            }
            float jointVelocity[6];
            memcpy(jointVelocity, msgData, sizeof(jointVelocity));
            for (float value : jointVelocity)
            {
                if (!std::isfinite(value))
                {
                    queueStops();
                    return;
                }
            }

            // The first two values are the differential base joints. Convert
            // them to the two physical motor velocities before the sync write.
            float armVelocityRpm[6] = {-(jointVelocity[0] + jointVelocity[1]) / DXL_RPM_TO_RAD_S,
                                       (jointVelocity[0] - jointVelocity[1]) / DXL_RPM_TO_RAD_S,
                                       jointVelocity[2] / DXL_RPM_TO_RAD_S,
                                       jointVelocity[3] / DXL_RPM_TO_RAD_S,
                                       -jointVelocity[4] / DXL_RPM_TO_RAD_S,
                                       -jointVelocity[5] / DXL_RPM_TO_RAD_S};
            memcpy(armVelocityPending, armVelocityRpm, sizeof(armVelocityPending));
            armVelocityGoalPending = true;
            break;
        }

        case ARM_ROLL_6_SETPOINT:
        {
            if (maintenanceAffects(Group::Arm) || torquePending)
            {
                break;
            }
            int32_t cmd;
            memcpy(&cmd, msgData, 4);
            if (cmd == 0 || cmd == 1)
            {
                beakCommand = cmd;
                beakCommandPending = true;
            }
            break;
        }

        case RESET_ARM:
            pendingMaintenance = MaintenanceCommand::HomeArm;
            break;

        case REBOOT_ARM:
            pendingMaintenance = MaintenanceCommand::RebootArm;
            break;

        case SET_HOME:
            persistHome = msgData[0] == 1U;
            pendingMaintenance = MaintenanceCommand::CaptureArmHome;
            break;
#endif // MODC_ARM

#ifdef MODC_CABLE_ROL
        case SET_HOME:
            persistHome = msgData[0] == 1U;
            cableRolCompliance = false;
            cablePositionPending = false;
            pendingMaintenance = MaintenanceCommand::CaptureCableHome;
            break;
#endif // MODC_CABLE_ROL

#ifdef MODC_JOINT // Inter-module joint — MODC_JOINT modules only
        case JOINT_PITCH_1A1B_SETPOINT:
        {
            if (maintenanceAffects(Group::Joint) || torquePending)
            {
                break;
            }
            float theta, phi;
            memcpy(&theta, msgData, 4);
            memcpy(&phi, msgData + 4, 4);
            if (!std::isfinite(theta) || !std::isfinite(phi))
            {
                break;
            }

            int32_t goals[2];
            if (positionFromOffset(jointPos0Mot1Lr[0], (static_cast<double>(theta) + phi) * RAD_TO_DXL, goals[0]) &&
                positionFromOffset(jointPos0Mot1Lr[1], (static_cast<double>(theta) - phi) * RAD_TO_DXL, goals[1]))
            {
                std::memcpy(jointPosMot1Lr, goals, sizeof(goals));
                jointPitchPending = true;
            }
            break;
        }

        case JOINT_ROLL_2_SETPOINT:
        {
            if (maintenanceAffects(Group::JointRoll) || torquePending)
            {
                break;
            }
            float val;
            memcpy(&val, msgData, 4);
            if (!std::isfinite(val))
            {
                break;
            }
            if (positionFromOffset(jointPos0Mot2, static_cast<double>(val) * RAD_TO_DXL, jointPosMot2))
            {
                jointRollPending = true;
                rollMissing = false;
            }
            break;
        }
#endif // MODC_JOINT

#ifdef MODC_CABLE_ROL // Cable roll — MOD3 only
        case CABLE_ROL_SETPOINT:
        {
            if (!cableRolActive || maintenanceAffects(Group::Cable) || torquePending)
            {
                break;
            }
            float positionRad;
            memcpy(&positionRad, msgData, 4);
            if (!std::isfinite(positionRad))
            {
                break;
            }
            int32_t goalPos = 0;
            if (!positionFromOffset(cableRolPos0, static_cast<double>(positionRad) * CABLE_ROL_RAD_TO_DXL, goalPos))
            {
                break;
            }
            cableRolPos = goalPos;
            cablePositionPending = true;
            LOG_DEBUG("[CAN] CABLE_ROL_SETPOINT: %.2f rad (%d DXL)\n", positionRad, cableRolPos);
            // Position command disables compliance (user takes manual control)
            cableRolCompliance = false;
            cableIO = CableIO::Idle;
            break;
        }

        case CABLE_ROL_COMPLIANCE_CTRL:
        {
            if (!cableRolActive || maintenanceAffects(Group::Cable) || torquePending)
            {
                break;
            }
            // msgData[0]: 0 = disable, 1 = enable
            // msgData[1:2]: target current (int16, little-endian) — proxy for desired tension
            uint8_t enable = msgData[0];
            int16_t targetCurrent = (int16_t)((uint16_t)msgData[1] | ((uint16_t)msgData[2] << 8U));

            if (enable && targetCurrent > 0)
            {
                cableRolCompliance = true;
                cableRolTargetCurrent = targetCurrent;
                cableRolCtrlMs = HAL_GetTick();
                LOG_INFO("[CableRol] Compliance ON, target current = %d (~%.0f mA)\n",
                         targetCurrent,
                         (float)targetCurrent * 2.69f);
            }
            else
            {
                cableRolCompliance = false;
                LOG_INFO("[CableRol] Compliance OFF\n");
            }
            break;
        }
#endif // MODC_CABLE_ROL

        // Traction reboot — all modules
        case MOTOR_TRACTION_REBOOT:
            pendingMaintenance = MaintenanceCommand::RebootTraction;
            break;

        // Torque enable/disable — all modules
        case TORQUE_ENABLE_DISABLE:
        {
            uint16_t bits = 0U;
            memcpy(&bits, msgData, 2U);
            if (!motorsReady && bits != 0U)
            {
                break;
            }
            // Torque changes are barriers: do not send older queued motion.
            queueStops();
            pendingTorqueBits = motorsReady ? bits : 0U;
            torquePending = true;
            break;
        }


        default:
            LOG_DEBUG("[CAN] Unknown msg_id: 0x%02X\n", msgId);
            break;
    }
}
} // namespace

void MotorControl::start(CanWrapper& canWrapper, uint32_t now)
{
    can = &canWrapper;
    startMotorInitialization(now);
}

bool MotorControl::ready()
{
    return motorsReady;
}

void MotorControl::tick(uint32_t now)
{
    tickDynamixel(now);
}

void MotorControl::command(uint8_t msgId, const uint8_t* msgData)
{
    if (msgData && (motorsReady || msgId == TORQUE_ENABLE_DISABLE))
    {
        handleSetpoint(msgId, msgData);
    }
}

void MotorControl::stop()
{
    queueStops();
}
