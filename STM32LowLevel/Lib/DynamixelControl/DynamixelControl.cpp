#include "DynamixelControl.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

#include "main.h"
#include "communication.h"
#include "CanWrapper.h"
#include "Debug.h"

const uint8_t DynamixelControl::tractionIds[2] = {SERVO_TRACTION_R_ID, SERVO_TRACTION_L_ID};

#ifdef MODC_ARM
const uint8_t DynamixelControl::armMotionMotorIds[6] = {SERVO_ARM_1A_PITCH_ID,
                                                        SERVO_ARM_1B_PITCH_ID,
                                                        SERVO_ARM_2_PITCH_ID,
                                                        SERVO_ARM_3_ROLL_ID,
                                                        SERVO_ARM_4_PITCH_ID,
                                                        SERVO_ARM_5_ROLL_ID};

const uint8_t DynamixelControl::armIds[7] = {SERVO_ARM_1A_PITCH_ID,
                                             SERVO_ARM_1B_PITCH_ID,
                                             SERVO_ARM_2_PITCH_ID,
                                             SERVO_ARM_3_ROLL_ID,
                                             SERVO_ARM_4_PITCH_ID,
                                             SERVO_ARM_5_ROLL_ID,
                                             SERVO_ARM_6_BEAK_ID};

const uint8_t DynamixelControl::beakId[1] = {SERVO_ARM_6_BEAK_ID};

const int32_t DynamixelControl::armDefaults[7] = ARM_DEFAULT_HOME;
#endif // MODC_ARM

#ifdef MODC_JOINT
const uint8_t DynamixelControl::jointIds[2] = {SERVO_JOINT_LEFT_ID, SERVO_JOINT_RIGHT_ID};

const uint8_t DynamixelControl::jointRollId[1] = {SERVO_JOINT_ROLL_ID};
#endif // MODC_JOINT

#ifdef MODC_CABLE_ROL
const uint8_t DynamixelControl::_cableId[1] = {SERVO_CABLE_ROL_ID};
#endif // MODC_CABLE_ROL

DynamixelControl::DynamixelControl(CanWrapper& can, USART_TypeDef* uart)
#ifdef DEBUG
    : _timingUart(uart), _can(can), _dxl(uart)
#else
    : _can(can), _dxl(uart)
#endif // DEBUG
{}

bool DynamixelControl::ready() const
{
    return _motorsReady;
}

#ifdef MODC_ARM
// Arm home-position storage.
bool DynamixelControl::loadHomePositions()
{
    const uint32_t* p = reinterpret_cast<const uint32_t*>(HOME_FLASH_PAGE_ADDR);

    if (p[7] != HOME_FLASH_MAGIC)
    {
        LOG_INFO("[Flash] No saved home — using compiled defaults\n");
        return false;
    }

    _armPos0Mot1Lr[0] = static_cast<int32_t>(p[0]);
    _armPos0Mot1Lr[1] = static_cast<int32_t>(p[1]);
    _armPos0Mot2 = static_cast<int32_t>(p[2]);
    _armPos0Mot3 = static_cast<int32_t>(p[3]);
    _armPos0Mot4 = static_cast<int32_t>(p[4]);
    _armPos0Mot5 = static_cast<int32_t>(p[5]);
    _armPos0Mot6 = static_cast<int32_t>(p[6]);

    LOG_INFO("[Flash] Home positions loaded from Flash\n");
    return true;
}

bool DynamixelControl::saveHomePositions()
{
    // Pack 7 home positions + sentinel into 8-word (32-byte) buffer
    uint32_t buf[8];
    buf[0] = static_cast<uint32_t>(_armPos0Mot1Lr[0]);
    buf[1] = static_cast<uint32_t>(_armPos0Mot1Lr[1]);
    buf[2] = static_cast<uint32_t>(_armPos0Mot2);
    buf[3] = static_cast<uint32_t>(_armPos0Mot3);
    buf[4] = static_cast<uint32_t>(_armPos0Mot4);
    buf[5] = static_cast<uint32_t>(_armPos0Mot5);
    buf[6] = static_cast<uint32_t>(_armPos0Mot6);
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

// Motor groups and request helpers.
DynamixelControl::MotorGroup DynamixelControl::motorGroup(Group group)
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
            return {_cableId, sizeof(_cableId)};
#endif
        default:
            return {nullptr, 0U};
    }
}

DynamixelControl::Group DynamixelControl::nextGroup(Group group, bool includeRoll)
{
    for (uint8_t i = static_cast<uint8_t>(group) + 1U; i < static_cast<uint8_t>(Group::End); ++i)
    {
        const auto candidate = static_cast<Group>(i);
        if ((includeRoll || candidate != Group::JointRoll) && motorGroup(candidate).count != 0U)
        {
            return candidate;
        }
    }
    return Group::End;
}

int32_t DynamixelControl::clampPosition(int64_t position)
{
    constexpr int32_t POSITION_LIMIT = 1048575;
    return position > POSITION_LIMIT ? POSITION_LIMIT
                                     : (position < -POSITION_LIMIT ? -POSITION_LIMIT : static_cast<int32_t>(position));
}

uint32_t DynamixelControl::positionBits(uint32_t raw)
{
    int32_t position = 0;
    std::memcpy(&position, &raw, sizeof(position));
    return static_cast<uint32_t>(clampPosition(position));
}

#if defined(MODC_JOINT) || defined(MODC_CABLE_ROL)
bool DynamixelControl::positionFromOffset(int32_t home, double offset, int32_t& result)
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
#endif // defined(MODC_JOINT) || defined(MODC_CABLE_ROL)

bool DynamixelControl::deadlineReached(uint32_t now, uint32_t deadline)
{
    return static_cast<int32_t>(now - deadline) >= 0;
}

bool DynamixelControl::claimRequest(Owner who, bool accepted)
{
    if (accepted)
    {
        _owner = who;
    }
    return accepted;
}

bool DynamixelControl::submitRead(Owner who, MotorGroup group, DxlRegister reg)
{
#ifdef DEBUG
    const DxlDmaTiming before = dxlDmaTiming(_timingUart);
    const bool accepted = claimRequest(who, _dxl.startRead(group.ids, group.count, reg));
    if (_timingEnabled)
    {
        const bool telemetry = who == Owner::Feedback && _telemetryTimingActive;
        recordDmaService(before, dxlDmaTiming(_timingUart), telemetry);
        if (telemetry && accepted)
        {
            _telemetryIrqStart = before.irqCycles;
            _telemetryRequestActive = true;
        }
    }
    return accepted;
#else
    return claimRequest(who, _dxl.startRead(group.ids, group.count, reg));
#endif // DEBUG
}

bool DynamixelControl::submitWrite(Owner who, MotorGroup group, DxlRegister reg, const uint32_t* values, bool broadcast)
{
    if (reg == DxlRegister::GoalPosition)
    {
        uint32_t limited[DXL_DMA_MAX_REPLIES] = {};
        for (uint8_t i = 0; i < group.count; ++i)
        {
            limited[i] = positionBits(values[i]);
        }
        return claimRequest(who, _dxl.startWrite(group.ids, group.count, reg, limited, broadcast));
    }
    return claimRequest(who, _dxl.startWrite(group.ids, group.count, reg, values, broadcast));
}

bool DynamixelControl::submitSingleWrite(Owner who, MotorGroup group, DxlRegister reg, uint32_t value)
{
    return submitWrite(who, group, reg, &value);
}

template <typename T>
bool DynamixelControl::getGroupResults(MotorGroup group, T* values) const
{
    bool valid = true;
    for (uint8_t i = 0; i < group.count; ++i)
    {
        valid = _dxl.result(group.ids[i], values[i]) && valid;
    }
    return valid;
}

// Motion and stop arbitration.
bool DynamixelControl::hasPendingStops() const
{
#ifdef MODC_ARM
    return _stopTraction || _stopArm;
#else
    return _stopTraction;
#endif
}

void DynamixelControl::stop()
{
#ifdef DEBUG
    finishTelemetryTiming(false);
#endif // DEBUG
    _stopTraction = true;
    _tractionGoalPending = false;
    _speedsDxl[0] = _speedsDxl[1] = 0.0f;
#ifdef MODC_ARM
    _stopArm = true;
    _armVelocityGoalPending = false;
    for (float& rpm : _armVelocityPending)
    {
        rpm = 0.0f;
    }
    _beakState = BeakState::Idle;
    _beakIO = BeakIO::Idle;
    _beakCommandPending = false;
#endif
#ifdef MODC_JOINT
    _jointPitchPending = _jointRollPending = false;
#endif
#ifdef MODC_CABLE_ROL
    _cableRolCompliance = false;
    _cablePositionPending = false;
    _cableIO = CableIO::Idle;
    _cableSampleValid = false;
#endif
    _feedback = FeedbackStep::Idle;
    _pendingMaintenance = MaintenanceCommand::None;
    _torquePending = false;
    if (_maintenance.state != MaintenanceState::Idle)
    {
        // An interrupted reconfiguration cannot be assumed safe to use.
        if (_maintenance.state == MaintenanceState::Configure || _maintenance.state == MaintenanceState::Verify ||
            _maintenance.state == MaintenanceState::Reboot || _maintenance.state == MaintenanceState::RebootDelay)
        {
            _motorsReady = false;
        }
        _maintenance.state = MaintenanceState::Idle;
        _maintenance.startup = false;
    }
    _discardResult = _owner != Owner::None && _owner != Owner::Stop;
}

bool DynamixelControl::tryStop()
{
    static const float zero[6] = {};
#ifdef MODC_ARM
    if (_stopArm && (!_stopTraction || _preferArmStop))
    {
        if (claimRequest(Owner::Stop, _dxl.startVelocity(armMotionMotorIds, sizeof(armMotionMotorIds), zero)))
        {
            _stopWasArm = true;
            _preferArmStop = false;
            return true;
        }
        return false;
    }
#endif
    if (_stopTraction && claimRequest(Owner::Stop, _dxl.startVelocity(tractionIds, sizeof(tractionIds), zero)))
    {
#ifdef MODC_ARM
        _stopWasArm = false;
        _preferArmStop = true;
#endif
        return true;
    }
    return false;
}

bool DynamixelControl::maintenanceAffects(Group group) const
{
    return _maintenance.state != MaintenanceState::Idle &&
           (_maintenance.group == group || _maintenance.state == MaintenanceState::TorqueWrite ||
            _maintenance.state == MaintenanceState::TorqueVerify);
}

bool DynamixelControl::tryMotion()
{
    if (!_motorsReady || hasPendingStops() || _torquePending)
    {
        return false;
    }
    // Rotate among mailboxes, retaining only the latest setpoint in each.
    constexpr uint8_t MOTION_COUNT = static_cast<uint8_t>(Motion::Count);
#ifdef DEBUG
    const uint32_t sequenceBefore = dxlDmaTiming(_timingUart).sequence;
#endif // DEBUG
    for (uint8_t n = 0; n < MOTION_COUNT; ++n)
    {
        const auto kind = static_cast<Motion>((_motionCursor + n) % MOTION_COUNT);
        bool sent = false;
        switch (kind)
        {
            case Motion::Traction:
                if (_tractionGoalPending && !maintenanceAffects(Group::Traction))
                {
                    sent =
                        claimRequest(Owner::Motion, _dxl.startVelocity(tractionIds, sizeof(tractionIds), _speedsDxl));
                    if (sent)
                    {
                        _tractionGoalPending = false;
                    }
                }
                break;
#ifdef MODC_ARM
            case Motion::Arm:
                if (_armVelocityGoalPending && !maintenanceAffects(Group::Arm))
                {
                    sent = claimRequest(
                        Owner::Motion,
                        _dxl.startVelocity(armMotionMotorIds, sizeof(armMotionMotorIds), _armVelocityPending));
                    if (sent)
                    {
                        _armVelocityGoalPending = false;
                    }
                }
                break;
#endif
#ifdef MODC_JOINT
            case Motion::JointPitch:
                if (_jointPitchPending && !maintenanceAffects(Group::Joint))
                {
                    const uint32_t goals[] = {static_cast<uint32_t>(_jointPosMot1Lr[0]),
                                              static_cast<uint32_t>(_jointPosMot1Lr[1])};
                    sent = submitWrite(Owner::Motion, motorGroup(Group::Joint), DxlRegister::GoalPosition, goals);
                    if (sent)
                    {
                        _jointPitchPending = false;
                    }
                }
                break;
            case Motion::JointRoll:
                if (_jointRollPending && !maintenanceAffects(Group::JointRoll))
                {
                    sent = submitSingleWrite(Owner::Motion,
                                             motorGroup(Group::JointRoll),
                                             DxlRegister::GoalPosition,
                                             static_cast<uint32_t>(_jointPosMot2));
                    if (sent)
                    {
                        _jointRollPending = false;
                    }
                }
                break;
#endif
#ifdef MODC_CABLE_ROL
            case Motion::Cable:
                if (_cablePositionPending && !maintenanceAffects(Group::Cable))
                {
                    sent = submitSingleWrite(Owner::Motion,
                                             motorGroup(Group::Cable),
                                             DxlRegister::GoalPosition,
                                             static_cast<uint32_t>(_cableRolPos));
                    if (sent)
                    {
                        _cablePositionPending = false;
                    }
                }
                break;
#endif
            default:
                break;
        }
        if (sent)
        {
            _motionCursor = (static_cast<uint8_t>(kind) + 1U) % MOTION_COUNT;
#ifdef DEBUG
            if (_timingEnabled)
            {
                _activeMotionTiming = _motionTiming[static_cast<uint8_t>(kind)];
                _motionSequenceBefore = sequenceBefore;
                _timedMotion = kind;
            }
#endif // DEBUG
            return true;
        }
    }
    return false;
}

// Periodic telemetry FSM.
void DynamixelControl::nextFeedback()
{
    // Skip capabilities not compiled into this module.
    switch (_feedback)
    {
        case FeedbackStep::TractionVelocity:
            _feedback = FeedbackStep::TractionErrors;
            break;
        case FeedbackStep::TractionErrors:
#ifdef MODC_ARM
            _feedback = FeedbackStep::ArmVelocity;
#elif defined(MODC_JOINT)
            _feedback = FeedbackStep::JointPitch;
#else
            _feedback = FeedbackStep::Idle;
#endif
            break;
        case FeedbackStep::ArmVelocity:
            _feedback = FeedbackStep::ArmErrors;
            break;
        case FeedbackStep::ArmErrors:
            _feedback = FeedbackStep::Idle;
            break;
        case FeedbackStep::JointPitch:
            _feedback = FeedbackStep::JointRoll;
            break;
        case FeedbackStep::JointRoll:
#ifdef MODC_CABLE_ROL
            _feedback = FeedbackStep::CablePosition;
#else
            _feedback = FeedbackStep::Idle;
#endif
            break;
        case FeedbackStep::CablePosition:
            _feedback = FeedbackStep::CableLoad;
            break;
        default:
            _feedback = FeedbackStep::Idle;
            break;
    }
#ifdef DEBUG
    if (_feedback == FeedbackStep::Idle)
    {
        finishTelemetryTiming(true);
    }
#endif // DEBUG
}

bool DynamixelControl::tryFeedback(uint32_t now)
{
    if (!_motorsReady)
    {
        return false;
    }
    if (_feedback == FeedbackStep::Idle)
    {
        if (now - _feedbackStarted < DT_TEL)
        {
            return false;
        }
        _feedbackStarted = now;
        _feedback = FeedbackStep::TractionVelocity;
#ifdef DEBUG
        if (_timingEnabled)
        {
            _telemetryTimingActive = true;
            _telemetryTimingValid = true;
            _telemetryFgCycles = 0U;
            _telemetryIrqCycles = 0U;
            _telemetryRequestActive = false;
        }
#endif // DEBUG
    }
    // Do not queue missed cycles or query a group being reconfigured.
    switch (_feedback)
    {
        case FeedbackStep::TractionVelocity:
        case FeedbackStep::TractionErrors:
            if (maintenanceAffects(Group::Traction))
            {
#ifdef DEBUG
                _telemetryTimingValid = false;
#endif // DEBUG
                nextFeedback();
                return false;
            }
            return submitRead(Owner::Feedback,
                              motorGroup(Group::Traction),
                              _feedback == FeedbackStep::TractionVelocity ? DxlRegister::PresentVelocity
                                                                          : DxlRegister::HardwareError);
#ifdef MODC_ARM
        case FeedbackStep::ArmVelocity:
        case FeedbackStep::ArmErrors:
            if (maintenanceAffects(Group::Arm))
            {
#ifdef DEBUG
                _telemetryTimingValid = false;
#endif // DEBUG
                nextFeedback();
                return false;
            }
            return submitRead(
                Owner::Feedback,
                _feedback == FeedbackStep::ArmVelocity ? MotorGroup{armMotionMotorIds, sizeof(armMotionMotorIds)}
                                                       : motorGroup(Group::Arm),
                _feedback == FeedbackStep::ArmVelocity ? DxlRegister::PresentVelocity : DxlRegister::HardwareError);
#endif
#ifdef MODC_JOINT
        case FeedbackStep::JointPitch:
            return submitRead(Owner::Feedback, motorGroup(Group::Joint), DxlRegister::PresentPosition);
        case FeedbackStep::JointRoll:
            if (_rollMissing && now - _rollProbeMs < 1000U)
            {
#ifdef DEBUG
                _telemetryTimingValid = false;
#endif // DEBUG
                nextFeedback();
                return false;
            }
            _rollProbeMs = now;
            return submitRead(Owner::Feedback, motorGroup(Group::JointRoll), DxlRegister::PresentPosition);
#endif
#ifdef MODC_CABLE_ROL
        case FeedbackStep::CablePosition:
        case FeedbackStep::CableLoad:
            if (!_cableRolActive || maintenanceAffects(Group::Cable))
            {
                _feedback = FeedbackStep::Idle;
#ifdef DEBUG
                _telemetryTimingValid = false;
                finishTelemetryTiming(true);
#endif // DEBUG
                return false;
            }
            if (_feedback == FeedbackStep::CablePosition && _cableSampleValid && now - _cableSampleMs <= DT_TEL)
            {
                float radians = static_cast<float>(_cableSamplePosition - _cableRolPos0) * DXL_TO_RAD;
                _can.sendMessage(CABLE_ROL_FEEDBACK, &radians, 4U);
                _can.sendMessage(CABLE_ROL_LOAD_FEEDBACK, &_cableSampleLoad, 2U);
                _feedback = FeedbackStep::Idle;
#ifdef DEBUG
                _telemetryTimingValid = false;
                finishTelemetryTiming(true);
#endif // DEBUG
                return false;
            }
            return submitRead(Owner::Feedback,
                              motorGroup(Group::Cable),
                              _feedback == FeedbackStep::CablePosition ? DxlRegister::PresentPosition
                                                                       : DxlRegister::PresentLoad);
#endif
        default:
            _feedback = FeedbackStep::Idle;
#ifdef DEBUG
            _telemetryTimingValid = false;
            finishTelemetryTiming(true);
#endif // DEBUG
            return false;
    }
}

void DynamixelControl::finishFeedback(bool ok)
{
#ifdef DEBUG
    _telemetryTimingValid = _telemetryTimingValid && ok;
#endif // DEBUG
#ifdef MODC_JOINT
    if (_feedback == FeedbackStep::JointRoll)
    {
        _rollMissing = !ok;
    }
#endif
    // A missing response cannot be represented as a valid zero measurement
    // in the existing CAN protocol. Omit only the affected feedback frame.
    if (ok)
    {
        switch (_feedback)
        {
            case FeedbackStep::TractionVelocity:
            {
                int32_t raw[2] = {};
                if (getGroupResults(motorGroup(Group::Traction), raw))
                {
                    const float rpm[] = {raw[0] * 0.229f, raw[1] * 0.229f};
                    _can.sendMessage(MOTOR_FEEDBACK, rpm, sizeof(rpm));
                }
                break;
            }
            case FeedbackStep::TractionErrors:
            {
                uint8_t errors[2] = {};
                if (getGroupResults(motorGroup(Group::Traction), errors))
                {
                    _can.sendMessage(MOTOR_TRACTION_ERROR_STATUS, errors, sizeof(errors));
                }
                break;
            }
#ifdef MODC_ARM
            case FeedbackStep::ArmVelocity:
            {
                int32_t raw[6] = {};
                if (getGroupResults({armMotionMotorIds, sizeof(armMotionMotorIds)}, raw))
                {
                    float velocity[6];
                    for (uint8_t i = 0; i < 6U; ++i)
                    {
                        velocity[i] = raw[i] * 0.229f * DXL_RPM_TO_RAD_S;
                    }
                    velocity[4] = -velocity[4];
                    velocity[5] = -velocity[5];
                    _can.sendMessage(ARM_VELOCITY_FEEDBACK, velocity, sizeof(velocity));
                }
                break;
            }
            case FeedbackStep::ArmErrors:
            {
                uint8_t errors[7] = {};
                if (getGroupResults(motorGroup(Group::Arm), errors))
                {
                    _can.sendMessage(MOTOR_ARM_ERROR_STATUS, errors, sizeof(errors));
                }
                break;
            }
#endif
#ifdef MODC_JOINT
            case FeedbackStep::JointPitch:
            {
                int32_t pos[2] = {};
                if (getGroupResults(motorGroup(Group::Joint), pos))
                {
                    const float left = static_cast<float>(pos[0]) - _jointPos0Mot1Lr[0];
                    const float right = static_cast<float>(pos[1]) - _jointPos0Mot1Lr[1];
                    const float angles[] = {(left + right) * 0.5f * DXL_TO_RAD, (left - right) * 0.5f * DXL_TO_RAD};
                    _can.sendMessage(JOINT_PITCH_1A1B_FEEDBACK, angles, sizeof(angles));
                }
                break;
            }
            case FeedbackStep::JointRoll:
            {
                int32_t pos = 0;
                if (_dxl.result(jointRollId[0], pos))
                {
                    float angle = (static_cast<float>(pos) - _jointPos0Mot2) * DXL_TO_RAD;
                    _can.sendMessage(JOINT_ROLL_2_FEEDBACK, &angle, 4U);
                }
                break;
            }
#endif
#ifdef MODC_CABLE_ROL
            case FeedbackStep::CablePosition:
            {
                int32_t pos = 0;
                if (_dxl.result(_cableId[0], pos))
                {
                    float radians = (static_cast<float>(pos) - _cableRolPos0) * DXL_TO_RAD;
                    _can.sendMessage(CABLE_ROL_FEEDBACK, &radians, 4U);
                }
                break;
            }
            case FeedbackStep::CableLoad:
            {
                int16_t load = 0;
                if (_dxl.result(_cableId[0], load))
                {
                    _can.sendMessage(CABLE_ROL_LOAD_FEEDBACK, &load, 2U);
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
// Gripper FSM.
bool DynamixelControl::tryBeak(uint32_t now)
{
    if (!_motorsReady || maintenanceAffects(Group::Arm))
    {
        return false;
    }
    const MotorGroup group{beakId, sizeof(beakId)};
    if (_beakCommandPending)
    {
        _activeBeakCommand = _beakCommand;
        _beakCommandPending = false;
        _beakState = BeakState::Idle;
        _beakIO = BeakIO::CommandPWM;
    }
    if (_beakIO == BeakIO::Idle)
    {
        switch (_beakState)
        {
            case BeakState::Gripping:
            case BeakState::Opening:
                if (now - _beakSampleMs < BEAK_SAMPLE_MS)
                {
                    return false;
                }
                _beakSampleMs = now;
                _beakIO = _beakState == BeakState::Gripping ? BeakIO::GripLoad : BeakIO::OpenPosition;
                break;
            case BeakState::Holding:
                if (now - _beakTempCheckMs < BEAK_HOLD_CTRL_MS)
                {
                    return false;
                }
                _beakTempCheckMs = now;
                _beakIO = BeakIO::HoldLoad;
                break;
            default:
                return false;
        }
    }
    switch (_beakIO)
    {
        case BeakIO::CommandPWM:
        case BeakIO::OpenPWM:
            return submitSingleWrite(Owner::Beak, group, DxlRegister::GoalPWM, BEAK_FULL_PWM);
        case BeakIO::CommandPosition:
            return submitSingleWrite(Owner::Beak,
                                     group,
                                     DxlRegister::GoalPosition,
                                     static_cast<uint32_t>(_activeBeakCommand == 1 ? BEAK_POS_OPEN : BEAK_POS_CLOSE));
        case BeakIO::GripLoad:
        case BeakIO::HoldLoad:
            return submitRead(Owner::Beak, group, DxlRegister::PresentLoad);
        case BeakIO::GripPosition:
        case BeakIO::OpenPosition:
            return submitRead(Owner::Beak, group, DxlRegister::PresentPosition);
        case BeakIO::GripHold:
            return submitSingleWrite(Owner::Beak, group, DxlRegister::GoalPWM, BEAK_HOLD_PWM);
        case BeakIO::OpenGoal:
            return submitSingleWrite(
                Owner::Beak, group, DxlRegister::GoalPosition, static_cast<uint32_t>(BEAK_POS_OPEN));
        case BeakIO::HoldTemperature:
            return submitRead(Owner::Beak, group, DxlRegister::Temperature);
        case BeakIO::HoldError:
            return submitRead(Owner::Beak, group, DxlRegister::HardwareError);
        case BeakIO::HoldPWM:
            return submitSingleWrite(Owner::Beak, group, DxlRegister::GoalPWM, static_cast<uint16_t>(_beakPWM));
        case BeakIO::SafePWM:
            return submitSingleWrite(Owner::Beak, group, DxlRegister::GoalPWM, BEAK_HOLD_MIN_PWM);
        default:
            return false;
    }
}

void DynamixelControl::finishBeak(bool ok, uint32_t now)
{
    if (_beakCommandPending)
    {
        // A newer command supersedes the rest of the old control sequence.
        _beakIO = BeakIO::Idle;
        return;
    }
    if (!ok)
    {
        LOG_WARN("[beak] Motor transaction failed; control stopped\n");
        _beakState = BeakState::Idle;
        // Best effort only: do not retry an unacknowledged safety write forever.
        _beakIO = _beakIO == BeakIO::SafePWM ? BeakIO::Idle : BeakIO::SafePWM;
        return;
    }
    switch (_beakIO)
    {
        case BeakIO::CommandPWM:
            _beakIO = BeakIO::CommandPosition;
            break;
        case BeakIO::CommandPosition:
            _beakState = _activeBeakCommand == 1 ? BeakState::Opening : BeakState::Gripping;
            _beakMotionStartMs = now;
            _beakIO = BeakIO::Idle;
            break;
        case BeakIO::GripLoad:
            if (_dxl.result(beakId[0], _beakLoad))
            {
                _beakIO = BeakIO::GripPosition;
            }
            else
            {
                _beakIO = BeakIO::Idle;
            }
            break;
        case BeakIO::GripPosition:
        case BeakIO::OpenPosition:
        {
            int32_t pos = 0;
            const bool valid = _dxl.result(beakId[0], pos);
            if (_beakIO == BeakIO::GripPosition && valid &&
                (std::abs(_beakLoad) >= BEAK_LOAD_THRESHOLD ||
                 std::fabs(static_cast<float>(pos) - BEAK_POS_CLOSE) <= BEAK_POS_TOLERANCE ||
                 now - _beakMotionStartMs > BEAK_TIMEOUT_MS))
            {
                _beakIO = BeakIO::GripHold;
            }
            else if (_beakIO == BeakIO::OpenPosition && valid &&
                     std::fabs(static_cast<float>(pos) - BEAK_POS_OPEN) <= BEAK_POS_TOLERANCE)
            {
                _beakIO = BeakIO::OpenGoal;
            }
            else
            {
                _beakIO = BeakIO::Idle;
            }
            break;
        }
        case BeakIO::GripHold:
            _beakState = BeakState::Holding;
            _beakTempCheckMs = now;
            _beakIO = BeakIO::Idle;
            break;
        case BeakIO::OpenGoal:
            _beakIO = BeakIO::OpenPWM;
            break;
        case BeakIO::OpenPWM:
            _beakState = BeakState::Idle;
            _beakIO = BeakIO::Idle;
            break;
        case BeakIO::HoldLoad:
        {
            int16_t load = 0;
            if (_dxl.result(beakId[0], load))
            {
                int32_t pwm = BEAK_HOLD_PWM + BEAK_HOLD_KP * (BEAK_HOLD_TARGET_LOAD - std::abs(load));
                pwm = pwm < BEAK_HOLD_MIN_PWM ? BEAK_HOLD_MIN_PWM : pwm;
                pwm = pwm > BEAK_HOLD_MAX_PWM ? BEAK_HOLD_MAX_PWM : pwm;
                _beakPWM = static_cast<int16_t>(pwm);
                _beakIO = BeakIO::HoldTemperature;
            }
            else
            {
                _beakIO = BeakIO::Idle;
            }
            break;
        }
        case BeakIO::HoldTemperature:
        {
            uint8_t temp = 0U;
            if (!_dxl.result(beakId[0], temp) || temp >= BEAK_TEMP_LIMIT)
            {
                _beakPWM = BEAK_HOLD_MIN_PWM;
            }
            _beakIO = BeakIO::HoldError;
            break;
        }
        case BeakIO::HoldError:
        {
            uint8_t error = 0U;
            if (!_dxl.result(beakId[0], error) || error != 0U)
            {
                _beakState = BeakState::Idle;
                _beakIO = BeakIO::SafePWM;
                LOG_WARN("[beak] Hardware error; control stopped\n");
            }
            else
            {
                _beakIO = BeakIO::HoldPWM;
            }
            break;
        }
        default:
            _beakIO = BeakIO::Idle;
            break;
    }
}
#endif // MODC_ARM

#ifdef MODC_CABLE_ROL
// Cable-roller compliance FSM.
bool DynamixelControl::tryCable(uint32_t now)
{
    if (!_motorsReady || !_cableRolActive || !_cableRolCompliance || maintenanceAffects(Group::Cable))
    {
        _cableIO = CableIO::Idle;
        return false;
    }
    if (_cableIO == CableIO::Idle)
    {
        if (now - _cableRolCtrlMs < CABLE_ROL_CTRL_MS)
        {
            return false;
        }
        _cableRolCtrlMs = now;
        _cableIO = CableIO::Load;
    }
    const auto group = motorGroup(Group::Cable);
    switch (_cableIO)
    {
        case CableIO::Load:
            return submitRead(Owner::Cable, group, DxlRegister::PresentLoad);
        case CableIO::Position:
            return submitRead(Owner::Cable, group, DxlRegister::PresentPosition);
        case CableIO::Error:
            return submitRead(Owner::Cable, group, DxlRegister::HardwareError);
        case CableIO::Goal:
            return submitSingleWrite(Owner::Cable, group, DxlRegister::GoalPosition, static_cast<uint32_t>(_cableGoal));
        default:
            return false;
    }
}

void DynamixelControl::finishCable(bool ok, uint32_t now)
{
    if (!_cableRolCompliance)
    {
        _cableIO = CableIO::Idle;
        return;
    }
    if (!ok)
    {
        _cableSampleValid = false;
        _cableRolCompliance = false;
        _cableIO = CableIO::Idle;
        LOG_WARN("[CableRol] Transaction failed; compliance disabled\n");
        return;
    }
    switch (_cableIO)
    {
        case CableIO::Load:
            _cableIO = _dxl.result(_cableId[0], _cableLoad) ? CableIO::Position : CableIO::Idle;
            break;
        case CableIO::Position:
            if (_dxl.result(_cableId[0], _cablePosition))
            {
                _cableSamplePosition = _cablePosition;
                _cableSampleLoad = _cableLoad;
                _cableSampleMs = now;
                _cableSampleValid = true;
                _cableIO = CableIO::Error;
            }
            else
            {
                _cableIO = CableIO::Idle;
            }
            break;
        case CableIO::Error:
        {
            uint8_t error = 0U;
            if (!_dxl.result(_cableId[0], error) || error != 0U)
            {
                _cableRolCompliance = false;
                _cableIO = CableIO::Idle;
                break;
            }
            const float deviation = static_cast<float>(_cablePosition) - _cableRolPos;
            const float currentError = _cableRolTargetCurrent - std::abs(_cableLoad);
            // Use a wider accumulator so extreme position differences cannot
            // overflow before the per-step adjustment limit is applied.
            const int64_t positionAdjustment = static_cast<int64_t>(CABLE_ROL_KP_POS * deviation);
            const int64_t currentAdjustment = static_cast<int64_t>(CABLE_ROL_KP * currentError);
            int64_t adjustment = positionAdjustment + currentAdjustment;
            adjustment = adjustment > CABLE_ROL_MAX_ADJUST ? CABLE_ROL_MAX_ADJUST : adjustment;
            adjustment = adjustment < -CABLE_ROL_MAX_ADJUST ? -CABLE_ROL_MAX_ADJUST : adjustment;
            const int64_t goal = static_cast<int64_t>(_cableRolPos) + adjustment;
            _cableGoal = clampPosition(goal);
            _cableIO = CableIO::Goal;
            break;
        }
        case CableIO::Goal:
            _cableRolPos = _cableGoal;
            _cableIO = CableIO::Idle;
            break;
        default:
            _cableIO = CableIO::Idle;
            break;
    }
}
#endif // MODC_CABLE_ROL

// Configuration and maintenance FSM.
void DynamixelControl::beginConfiguration(Group group, uint32_t now, bool startup)
{
    _maintenance = {};
    _maintenance.group = group;
    _maintenance.startup = startup;
    _maintenance.state = MaintenanceState::Configure;
    _maintenance.due = now;
}

void DynamixelControl::start(uint32_t now)
{
#ifdef DEBUG
    // Enable the Cortex-M4 cycle counter once after clock initialization.
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0U)
    {
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        _timingEnabled = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
    }
    _lastDmaReport = now;
    LOG_DEBUG("[DXL perf] DWT=%u core_hz=%lu\n",
              static_cast<unsigned>(_timingEnabled), static_cast<unsigned long>(SystemCoreClock));
#endif // DEBUG
    beginConfiguration(Group::Traction, now + MOTOR_POWER_UP_MS, true);
}

void DynamixelControl::finishMaintenance(uint32_t now)
{
    if (_maintenance.startup)
    {
        const Group next = nextGroup(_maintenance.group, false);
        if (next != Group::End)
        {
            beginConfiguration(next, now, true);
            return;
        }
        _motorsReady = true;
        _feedbackStarted = now;
        LOG_INFO("[DXL] Motor initialization complete\n");
    }
    _maintenance = {};
}

void DynamixelControl::failMaintenance()
{
    LOG_WARN("[DXL] Maintenance transaction failed; motion stops queued\n");
    if (_maintenance.startup || _maintenance.state == MaintenanceState::TorqueWrite ||
        _maintenance.state == MaintenanceState::TorqueVerify)
    {
        _motorsReady = false;
    }
    stop();
}

bool DynamixelControl::configWrite(MotorGroup group, DxlRegister reg, const uint32_t* values, bool verify)
{
    if (!submitWrite(Owner::Maintenance, group, reg, values, true))
    {
        return false;
    }
    _maintenance.verifyReg = reg;
    _maintenance.verifyGroup = group;
    for (uint8_t i = 0; i < group.count; ++i)
    {
        _maintenance.expected[i] = reg == DxlRegister::GoalPosition ? positionBits(values[i]) : values[i];
    }
    _maintenance.verifyWrite = verify;
    return true;
}

bool DynamixelControl::verifyValues() const
{
    for (uint8_t i = 0; i < _maintenance.verifyGroup.count; ++i)
    {
        uint32_t actual = 0;
        if (!_dxl.rawResult(_maintenance.verifyGroup.ids[i], actual) || actual != _maintenance.expected[i])
        {
            return false;
        }
    }
    return true;
}

void DynamixelControl::nextConfigStep(uint32_t now)
{
    _maintenance.step = static_cast<ConfigStep>(static_cast<uint8_t>(_maintenance.step) + 1U);
    _maintenance.due = now + CONFIG_SETTLE_MS;
    _maintenance.state = MaintenanceState::Configure;
    _maintenance.verifyWrite = false;
}

bool DynamixelControl::tryConfiguration(uint32_t now)
{
    const Group kind = _maintenance.group;
    MotorGroup group = motorGroup(kind);
    uint32_t value[DXL_DMA_MAX_REPLIES] = {};
    switch (_maintenance.step)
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
            _maintenance.verifyReg = _maintenance.step == ConfigStep::CheckDisabled ? DxlRegister::TorqueEnable
                                                                                    : DxlRegister::StatusReturnLevel;
            _maintenance.verifyGroup = group;
            for (uint8_t i = 0; i < group.count; ++i)
            {
                _maintenance.expected[i] = _maintenance.step == ConfigStep::CheckDisabled ? 0U : 2U;
            }
            if (submitRead(Owner::Maintenance, group, _maintenance.verifyReg))
            {
                _maintenance.state = MaintenanceState::Verify;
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
            return submitRead(Owner::Maintenance, group, DxlRegister::PresentPosition);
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
                value[i] = static_cast<uint32_t>(_maintenance.positions[i]);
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
                _armPos0Mot1Lr[0] = armDefaults[0];
                _armPos0Mot1Lr[1] = armDefaults[1];
                _armPos0Mot2 = armDefaults[2];
                _armPos0Mot3 = armDefaults[3];
                _armPos0Mot4 = armDefaults[4];
                _armPos0Mot5 = armDefaults[5];
                _armPos0Mot6 = armDefaults[6];
                (void)loadHomePositions();
                value[0] = static_cast<uint32_t>(_armPos0Mot6);
                return configWrite({beakId, sizeof(beakId)}, DxlRegister::GoalPosition, value);
            }
#endif
            nextConfigStep(now);
            return false;
        case ConfigStep::Finish:
#ifdef MODC_ARM
            if (kind == Group::Arm)
            {
                _maintenance.state = MaintenanceState::HomeRead;
                _maintenance.homeStarted = now;
                return false;
            }
#endif
#ifdef MODC_JOINT
            if (kind == Group::Joint)
            {
                _jointPos0Mot1Lr[0] = _maintenance.positions[0];
                _jointPos0Mot1Lr[1] = _maintenance.positions[1];
            }
#endif
#ifdef MODC_CABLE_ROL
            if (kind == Group::Cable)
            {
                _cableRolPos0 = _cableRolPos = _maintenance.positions[0];
                _cableRolActive = true;
                _cableRolCtrlMs = now;
            }
#endif
            finishMaintenance(now);
            return false;
    }
    return false;
}

#ifdef MODC_CABLE_ROL
void DynamixelControl::saveCableHome()
{
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef eraseInit = {};
    eraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
    eraseInit.Banks = HOME_FLASH_BANK;
    eraseInit.Page = HOME_FLASH_PAGE_NUM;
    eraseInit.NbPages = 1U;
    uint32_t pageError = 0U;
    const uint64_t data =
        static_cast<uint64_t>(static_cast<uint32_t>(_cableRolPos0)) | (static_cast<uint64_t>(HOME_FLASH_MAGIC) << 32U);
    if (HAL_FLASHEx_Erase(&eraseInit, &pageError) != HAL_OK ||
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, HOME_FLASH_PAGE_ADDR + 32U, data) != HAL_OK)
    {
        LOG_WARN("[Flash] Cable roll home save failed\n");
    }
    HAL_FLASH_Lock();
}
#endif // MODC_CABLE_ROL

void DynamixelControl::startPendingMaintenance(uint32_t now)
{
    if (_maintenance.state != MaintenanceState::Idle)
    {
        return;
    }
    if (_torquePending && (_motorsReady || _pendingTorqueBits == 0U))
    {
        _maintenance = {};
        _maintenance.state = MaintenanceState::TorqueWrite;
        _maintenance.group = Group::Traction;
        _maintenance.torqueBits = _pendingTorqueBits;
        _torquePending = false;
        return;
    }
    const MaintenanceCommand command = _pendingMaintenance;
    if (!_motorsReady || command == MaintenanceCommand::None)
    {
        return;
    }
    _pendingMaintenance = MaintenanceCommand::None;
    _maintenance = {};
    _maintenance.persist = _persistHome;
    _maintenance.due = now;
    switch (command)
    {
        case MaintenanceCommand::RebootTraction:
            _tractionGoalPending = false;
            _maintenance.group = Group::Traction;
            _maintenance.state = MaintenanceState::Reboot;
            break;
#ifdef MODC_ARM
        case MaintenanceCommand::RebootArm:
        case MaintenanceCommand::HomeArm:
        case MaintenanceCommand::CaptureArmHome:
            _armVelocityGoalPending = false;
            _beakCommandPending = false;
            _beakIO = BeakIO::Idle;
            _beakState = BeakState::Idle;
            _maintenance.group = Group::Arm;
            _maintenance.state = command == MaintenanceCommand::RebootArm
                                     ? MaintenanceState::Reboot
                                     : (command == MaintenanceCommand::HomeArm ? MaintenanceState::HomeRead
                                                                               : MaintenanceState::CaptureRead);
            _maintenance.homeStarted = now;
            break;
#endif
#ifdef MODC_CABLE_ROL
        case MaintenanceCommand::CaptureCableHome:
            _cableRolCompliance = false;
            _cablePositionPending = false;
            _cableIO = CableIO::Idle;
            _maintenance.group = Group::Cable;
            _maintenance.state = MaintenanceState::CaptureRead;
            break;
#endif
        default:
            break;
    }
}

uint8_t DynamixelControl::torqueBit(Group group, uint8_t index)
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

bool DynamixelControl::tryMaintenance(uint32_t now)
{
    if (_maintenance.state == MaintenanceState::Idle)
    {
        return false;
    }
    if (!deadlineReached(now, _maintenance.due))
    {
        return false;
    }
    const MotorGroup group = motorGroup(_maintenance.group);
    switch (_maintenance.state)
    {
        case MaintenanceState::Configure:
            return tryConfiguration(now);
        case MaintenanceState::Verify:
            return submitRead(Owner::Maintenance, _maintenance.verifyGroup, _maintenance.verifyReg);
        case MaintenanceState::Reboot:
            return claimRequest(Owner::Maintenance, _dxl.startReboot(group.ids[_maintenance.rebootIndex]));
        case MaintenanceState::RebootDelay:
            beginConfiguration(_maintenance.group, now, false);
            return false;
#ifdef MODC_ARM
        case MaintenanceState::HomeDelay:
            _maintenance.state = MaintenanceState::HomeRead;
            return false;
        case MaintenanceState::HomeRead:
            if (now - _maintenance.homeStarted >= HOME_TIMEOUT_MS)
            {
                failMaintenance();
                return false;
            }
            return submitRead(
                Owner::Maintenance, {armMotionMotorIds, sizeof(armMotionMotorIds)}, DxlRegister::PresentPosition);
        case MaintenanceState::HomeWrite:
            if (now - _maintenance.homeStarted >= HOME_TIMEOUT_MS && !_maintenance.homeReached)
            {
                failMaintenance();
                return false;
            }
            return claimRequest(
                Owner::Maintenance,
                _dxl.startVelocity(armMotionMotorIds, sizeof(armMotionMotorIds), _maintenance.homeVelocity));
#endif
        case MaintenanceState::CaptureRead:
            return submitRead(Owner::Maintenance, group, DxlRegister::PresentPosition);
#ifdef MODC_CABLE_ROL
        case MaintenanceState::CaptureWrite:
            return submitSingleWrite(
                Owner::Maintenance, group, DxlRegister::GoalPosition, static_cast<uint32_t>(_maintenance.positions[0]));
#endif
        case MaintenanceState::TorqueWrite:
        {
            uint32_t values[DXL_DMA_MAX_REPLIES] = {};
            for (uint8_t i = 0; i < group.count; ++i)
            {
                values[i] = (_maintenance.torqueBits >> torqueBit(_maintenance.group, i)) & 1U;
            }
            return configWrite(group, DxlRegister::TorqueEnable, values);
        }
        case MaintenanceState::TorqueVerify:
            return submitRead(Owner::Maintenance, _maintenance.verifyGroup, DxlRegister::TorqueEnable);
        default:
            return false;
    }
}

void DynamixelControl::finishMaintenanceRequest(bool ok, uint32_t now)
{
    const auto group = motorGroup(_maintenance.group);
    // A reboot may reset a servo before its status packet is transmitted.
    // Configuration/readback after the settling deadline verifies recovery.
    if (_maintenance.state == MaintenanceState::Reboot)
    {
        if (++_maintenance.rebootIndex == group.count)
        {
            _maintenance.state = MaintenanceState::RebootDelay;
            _maintenance.due = now + REBOOT_SETTLE_MS;
        }
        return;
    }
    if (_maintenance.state == MaintenanceState::TorqueVerify)
    {
        if (!ok || !verifyValues())
        {
            LOG_WARN("[DXL] Torque readback failed for group %u\n", static_cast<unsigned>(_maintenance.group));
            // The roll servo may be absent on the current joint hardware.
            if (_maintenance.group != Group::JointRoll)
            {
                if (_maintenance.torqueBits != 0U)
                {
                    failMaintenance();
                    return;
                }
                _motorsReady = false;
            }
        }
        const Group next = nextGroup(_maintenance.group, true);
        if (next == Group::End)
        {
            finishMaintenance(now);
        }
        else
        {
            _maintenance.group = next;
            _maintenance.state = MaintenanceState::TorqueWrite;
        }
        return;
    }
    if (!ok)
    {
        if (_maintenance.state == MaintenanceState::TorqueWrite && _maintenance.torqueBits == 0U)
        {
            // Continue trying the other motors even when a bus write fails.
            LOG_WARN("[DXL] Torque-off transmission failed for group %u\n", static_cast<unsigned>(_maintenance.group));
            _motorsReady = false;
            const Group next = nextGroup(_maintenance.group, true);
            if (next == Group::End)
            {
                finishMaintenance(now);
            }
            else
            {
                _maintenance.group = next;
            }
        }
        else
        {
            failMaintenance();
        }
        return;
    }
    switch (_maintenance.state)
    {
        case MaintenanceState::Configure:
            if (_maintenance.step == ConfigStep::ReadPosition && !getGroupResults(group, _maintenance.positions))
            {
                failMaintenance();
                return;
            }
            if (_maintenance.verifyWrite)
            {
                _maintenance.state = MaintenanceState::Verify;
                _maintenance.due = now + CONFIG_SETTLE_MS;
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
            if (!getGroupResults({armMotionMotorIds, sizeof(armMotionMotorIds)}, pos))
            {
                failMaintenance();
                return;
            }
            const int32_t home[] = {
                _armPos0Mot1Lr[0], _armPos0Mot1Lr[1], _armPos0Mot2, _armPos0Mot3, _armPos0Mot4, _armPos0Mot5};
            _maintenance.homeReached = true;
            for (uint8_t i = 0; i < 6U; ++i)
            {
                const float error = static_cast<float>(home[i]) - pos[i];
                const bool reached = std::fabs(error) <= ARM_HOME_POS_TOLERANCE;
                _maintenance.homeReached = _maintenance.homeReached && reached;
                _maintenance.homeVelocity[i] =
                    reached ? 0.0f : error * DXL_TO_RAD / ARM_HOME_TIME_SEC / DXL_RPM_TO_RAD_S;
            }
            _maintenance.state = MaintenanceState::HomeWrite;
            break;
        }
        case MaintenanceState::HomeWrite:
            if (_maintenance.homeReached)
            {
                LOG_INFO("[ARM_HOME] Homing complete\n");
                finishMaintenance(now);
            }
            else
            {
                _maintenance.state = MaintenanceState::HomeDelay;
                _maintenance.due = now + HOME_SAMPLE_MS;
            }
            break;
#endif
        case MaintenanceState::CaptureRead:
            if (!getGroupResults(group, _maintenance.positions))
            {
                failMaintenance();
                return;
            }
#ifdef MODC_ARM
            if (_maintenance.group == Group::Arm)
            {
                _armPos0Mot1Lr[0] = _maintenance.positions[0];
                _armPos0Mot1Lr[1] = _maintenance.positions[1];
                _armPos0Mot2 = _maintenance.positions[2];
                _armPos0Mot3 = _maintenance.positions[3];
                _armPos0Mot4 = _maintenance.positions[4];
                _armPos0Mot5 = _maintenance.positions[5];
                _armPos0Mot6 = _maintenance.positions[6];
                if (_maintenance.persist)
                {
                    (void)saveHomePositions();
                }
                finishMaintenance(now);
                break;
            }
#endif
#ifdef MODC_CABLE_ROL
            _maintenance.state = MaintenanceState::CaptureWrite;
#endif
            break;
#ifdef MODC_CABLE_ROL
        case MaintenanceState::CaptureWrite:
            _cableRolPos0 = _cableRolPos = _maintenance.positions[0];
            _cableSampleValid = false;
            if (_maintenance.persist)
            {
                saveCableHome();
            }
            finishMaintenance(now);
            break;
#endif
        case MaintenanceState::TorqueWrite:
            _maintenance.state = MaintenanceState::TorqueVerify;
            break;
        default:
            break;
    }
}

// Foreground bus arbitration.
bool DynamixelControl::tryBackground(uint32_t now)
{
    if (hasPendingStops())
    {
        return false;
    }
    // Four bounded foreground FSMs; a rotating cursor prevents a continuous
    // velocity stream or high-rate controller from starving telemetry.
    for (uint8_t n = 0; n < 4U; ++n)
    {
        const uint8_t slot = (_backgroundCursor + n) % 4U;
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
        if (hasPendingStops())
        {
            return false;
        }
        if (sent)
        {
            _backgroundCursor = (slot + 1U) % 4U;
            return true;
        }
    }
    return false;
}

#ifdef DEBUG
void DynamixelControl::tick(uint32_t now)
{
    const uint32_t started = DWT->CYCCNT;
    // Maintenance completion may perform synchronous Flash persistence; exclude it
    // from the ordinary motor-service latency statistic.
    const bool maintenance = _owner == Owner::Maintenance;
    tickMeasured(now);
    if (_timingEnabled && !maintenance)
    {
        _motorTick.add(DWT->CYCCNT - started);
    }
}

void DynamixelControl::tickMeasured(uint32_t now)
#else
void DynamixelControl::tick(uint32_t now)
#endif // DEBUG
{
#ifdef DEBUG
    const bool measuring = _timingEnabled && _owner != Owner::None;
    const DxlDmaTiming before = measuring ? dxlDmaTiming(_timingUart) : DxlDmaTiming{};
#endif // DEBUG
    const DxlRequestState state = _dxl.poll();
#ifdef DEBUG
    if (measuring)
    {
        const DxlDmaTiming after = dxlDmaTiming(_timingUart);
        const bool telemetry = _owner == Owner::Feedback && _telemetryTimingActive;
        recordDmaService(before, after, telemetry);
        if (state == DxlRequestState::Complete || state == DxlRequestState::Failed)
        {
            if (telemetry && _telemetryRequestActive)
            {
                _telemetryIrqCycles += after.irqCycles - _telemetryIrqStart;
                _telemetryRequestActive = false;
            }
            if (_owner == Owner::Motion)
            {
                finishMotionTiming(after);
            }
        }
    }
#endif // DEBUG
    if (state == DxlRequestState::Complete || state == DxlRequestState::Failed)
    {
        const bool ok = state == DxlRequestState::Complete;
        if (!_discardResult)
        {
            switch (_owner)
            {
                case Owner::Stop:
                    if (ok)
                    {
#ifdef MODC_ARM
                        if (_stopWasArm)
                        {
                            _stopArm = false;
                        }
                        else
#endif
                        {
                            _stopTraction = false;
                        }
                    }
                    break;
                case Owner::Motion:
                    if (!ok)
                    {
                        stop();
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
        _dxl.release();
        _owner = Owner::None;
        _discardResult = false;
    }
    if (_owner != Owner::None || !_dxl.ready())
    {
        return;
    }

    // Explicit all-torque-off commands must not be starved by failed
    // velocity-stop transmissions. Never enable torque from this path.
    if (_torquePending && _pendingTorqueBits == 0U)
    {
        startPendingMaintenance(now);
    }
    if ((_maintenance.state == MaintenanceState::TorqueWrite || _maintenance.state == MaintenanceState::TorqueVerify) &&
        _maintenance.torqueBits == 0U)
    {
        (void)tryMaintenance(now);
        return;
    }

    // Stops always precede new motion or telemetry, including after failure.
    if (hasPendingStops())
    {
        (void)tryStop();
        return;
    }

    startPendingMaintenance(now);
    if (!_motorsReady || _maintenance.state == MaintenanceState::TorqueWrite ||
        _maintenance.state == MaintenanceState::TorqueVerify)
    {
        (void)tryMaintenance(now);
        return;
    }
    if (_backgroundTurn && tryBackground(now))
    {
        _backgroundTurn = false;
        return;
    }
    if (tryMotion())
    {
        _backgroundTurn = true;
        return;
    }
    if (tryBackground(now))
    {
        _backgroundTurn = false;
    }
}

// CAN command handling.
void DynamixelControl::command(uint8_t msgId, const uint8_t* msgData)
{
#ifdef DEBUG
    // This is the foreground CAN dequeue/dispatch boundary, not the CAN wire arrival.
    const MotionTiming commandTiming = {DWT->CYCCNT, HAL_GetTick()};
#endif // DEBUG
    if (!msgData || (!_motorsReady && msgId != TORQUE_ENABLE_DISABLE))
    {
        return;
    }

    switch (msgId)
    {
        // Traction motors — all modules
        case MOTOR_SETPOINT:
        {
            if (maintenanceAffects(Group::Traction) || _torquePending)
            {
                break;
            }
            // Payload layout: bytes[0:3]=right RPM, bytes[4:7]=left RPM.
            // speeds_dxl[0]=left, speeds_dxl[1]=right (matches traction sync-write order).
            std::memcpy(&_speedsDxl[0], msgData, 4);     // right → index 0 → motor 212
            std::memcpy(&_speedsDxl[1], msgData + 4, 4); // left  → index 1 → motor 114

            if (!std::isfinite(_speedsDxl[0]) || !std::isfinite(_speedsDxl[1]))
            {
                stop();
                break;
            }
            float coeff =
                ((_speedsDxl[0] + _speedsDxl[1]) < 0.0f) ? TRACTION_VELOCITY_COEFF_REV : TRACTION_VELOCITY_COEFF;
            _speedsDxl[0] *= coeff;
            _speedsDxl[1] *= coeff;

            // Send the newest setpoint when the DMA bus becomes free.
#ifdef DEBUG
            if (_timingEnabled)
            {
                _motionSuperseded += _tractionGoalPending ? 1U : 0U;
                _motionTiming[static_cast<uint8_t>(Motion::Traction)] = commandTiming;
            }
#endif // DEBUG
            _tractionGoalPending = true;
            LOG_DEBUG("[CAN] MOTOR_SETPOINT: L=%.1f R=%.1f RPM\n", _speedsDxl[0], _speedsDxl[1]);
            break;
        }

#ifdef MODC_ARM // Robotic arm — MODC_ARM modules only (J1a, J1b, J2, J3, J4, J5 = velocity control, J6 beak = position control)
        case ARM_VELOCITY_SETPOINT:
        {
            if (maintenanceAffects(Group::Arm) || _torquePending)
            {
                break;
            }
            float jointVelocity[6];
            std::memcpy(jointVelocity, msgData, sizeof(jointVelocity));
            for (float value : jointVelocity)
            {
                if (!std::isfinite(value))
                {
                    stop();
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
            std::memcpy(_armVelocityPending, armVelocityRpm, sizeof(_armVelocityPending));
#ifdef DEBUG
            if (_timingEnabled)
            {
                _motionSuperseded += _armVelocityGoalPending ? 1U : 0U;
                _motionTiming[static_cast<uint8_t>(Motion::Arm)] = commandTiming;
            }
#endif // DEBUG
            _armVelocityGoalPending = true;
            break;
        }

        case ARM_ROLL_6_SETPOINT:
        {
            if (maintenanceAffects(Group::Arm) || _torquePending)
            {
                break;
            }
            int32_t cmd;
            std::memcpy(&cmd, msgData, 4);
            if (cmd == 0 || cmd == 1)
            {
                _beakCommand = cmd;
                _beakCommandPending = true;
            }
            break;
        }

        case RESET_ARM:
            _pendingMaintenance = MaintenanceCommand::HomeArm;
            break;

        case REBOOT_ARM:
            _pendingMaintenance = MaintenanceCommand::RebootArm;
            break;

        case SET_HOME:
            _persistHome = msgData[0] == 1U;
            _pendingMaintenance = MaintenanceCommand::CaptureArmHome;
            break;
#endif // MODC_ARM

#ifdef MODC_CABLE_ROL
        case SET_HOME:
            _persistHome = msgData[0] == 1U;
            _cableRolCompliance = false;
            _cablePositionPending = false;
            _pendingMaintenance = MaintenanceCommand::CaptureCableHome;
            break;
#endif // MODC_CABLE_ROL

#ifdef MODC_JOINT // Inter-module joint — MODC_JOINT modules only
        case JOINT_PITCH_1A1B_SETPOINT:
        {
            if (maintenanceAffects(Group::Joint) || _torquePending)
            {
                break;
            }
            float theta, phi;
            std::memcpy(&theta, msgData, 4);
            std::memcpy(&phi, msgData + 4, 4);
            if (!std::isfinite(theta) || !std::isfinite(phi))
            {
                break;
            }

            int32_t goals[2];
            if (positionFromOffset(_jointPos0Mot1Lr[0], (static_cast<double>(theta) + phi) * RAD_TO_DXL, goals[0]) &&
                positionFromOffset(_jointPos0Mot1Lr[1], (static_cast<double>(theta) - phi) * RAD_TO_DXL, goals[1]))
            {
                std::memcpy(_jointPosMot1Lr, goals, sizeof(goals));
#ifdef DEBUG
                if (_timingEnabled)
                {
                    _motionSuperseded += _jointPitchPending ? 1U : 0U;
                    _motionTiming[static_cast<uint8_t>(Motion::JointPitch)] = commandTiming;
                }
#endif // DEBUG
                _jointPitchPending = true;
            }
            break;
        }

        case JOINT_ROLL_2_SETPOINT:
        {
            if (maintenanceAffects(Group::JointRoll) || _torquePending)
            {
                break;
            }
            float val;
            std::memcpy(&val, msgData, 4);
            if (!std::isfinite(val))
            {
                break;
            }
            if (positionFromOffset(_jointPos0Mot2, static_cast<double>(val) * RAD_TO_DXL, _jointPosMot2))
            {
#ifdef DEBUG
                if (_timingEnabled)
                {
                    _motionSuperseded += _jointRollPending ? 1U : 0U;
                    _motionTiming[static_cast<uint8_t>(Motion::JointRoll)] = commandTiming;
                }
#endif // DEBUG
                _jointRollPending = true;
                _rollMissing = false;
            }
            break;
        }
#endif // MODC_JOINT

#ifdef MODC_CABLE_ROL // Cable roll — MOD3 only
        case CABLE_ROL_SETPOINT:
        {
            if (!_cableRolActive || maintenanceAffects(Group::Cable) || _torquePending)
            {
                break;
            }
            float positionRad;
            std::memcpy(&positionRad, msgData, 4);
            if (!std::isfinite(positionRad))
            {
                break;
            }
            int32_t goalPos = 0;
            if (!positionFromOffset(_cableRolPos0, static_cast<double>(positionRad) * CABLE_ROL_RAD_TO_DXL, goalPos))
            {
                break;
            }
            _cableRolPos = goalPos;
#ifdef DEBUG
            if (_timingEnabled)
            {
                _motionSuperseded += _cablePositionPending ? 1U : 0U;
                _motionTiming[static_cast<uint8_t>(Motion::Cable)] = commandTiming;
            }
#endif // DEBUG
            _cablePositionPending = true;
            LOG_DEBUG("[CAN] CABLE_ROL_SETPOINT: %.2f rad (%d DXL)\n", positionRad, _cableRolPos);
            // Position command disables compliance (user takes manual control)
            _cableRolCompliance = false;
            _cableIO = CableIO::Idle;
            break;
        }

        case CABLE_ROL_COMPLIANCE_CTRL:
        {
            if (!_cableRolActive || maintenanceAffects(Group::Cable) || _torquePending)
            {
                break;
            }
            // msgData[0]: 0 = disable, 1 = enable
            // msgData[1:2]: target current (int16, little-endian) — proxy for desired tension
            uint8_t enable = msgData[0];
            int16_t targetCurrent = (int16_t)((uint16_t)msgData[1] | ((uint16_t)msgData[2] << 8U));

            if (enable && targetCurrent > 0)
            {
                _cableRolCompliance = true;
                _cableRolTargetCurrent = targetCurrent;
                _cableRolCtrlMs = HAL_GetTick();
                LOG_INFO("[CableRol] Compliance ON, target current = %d (~%.0f mA)\n",
                         targetCurrent,
                         (float)targetCurrent * 2.69f);
            }
            else
            {
                _cableRolCompliance = false;
                LOG_INFO("[CableRol] Compliance OFF\n");
            }
            break;
        }
#endif // MODC_CABLE_ROL

        // Traction reboot — all modules
        case MOTOR_TRACTION_REBOOT:
            _pendingMaintenance = MaintenanceCommand::RebootTraction;
            break;

        // Torque enable/disable — all modules
        case TORQUE_ENABLE_DISABLE:
        {
            uint16_t bits = 0U;
            std::memcpy(&bits, msgData, 2U);
            if (!_motorsReady && bits != 0U)
            {
                break;
            }
            // Torque changes are barriers: do not send older queued motion.
            stop();
            _pendingTorqueBits = _motorsReady ? bits : 0U;
            _torquePending = true;
            break;
        }

        default:
            LOG_DEBUG("[CAN] Unknown msg_id: 0x%02X\n", msgId);
            break;
    }
}

#ifdef DEBUG
void DynamixelControl::TimingStats::add(uint32_t cycles)
{
    sum += cycles;
    ++count;
    if (cycles > maximum)
    {
        maximum = cycles;
    }
}

uint32_t DynamixelControl::TimingStats::meanUs() const
{
    const uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
    return count != 0U && cyclesPerUs != 0U ? static_cast<uint32_t>(sum / count / cyclesPerUs) : 0U;
}

uint32_t DynamixelControl::TimingStats::maxUs() const
{
    const uint32_t cyclesPerUs = SystemCoreClock / 1000000U;
    return cyclesPerUs != 0U ? maximum / cyclesPerUs : 0U;
}

void DynamixelControl::recordDmaService(const DxlDmaTiming& before, const DxlDmaTiming& after, bool telemetry)
{
    const uint32_t elapsed = after.cycle - before.cycle;
    const uint32_t irq = after.irqCycles - before.irqCycles;
    const uint32_t foreground = irq < elapsed ? elapsed - irq : 0U;
    _dmaService.add(elapsed);
    if (telemetry)
    {
        _telemetryFgCycles += foreground;
    }
}

void DynamixelControl::finishTelemetryTiming(bool complete)
{
    if (!_telemetryTimingActive)
    {
        return;
    }
    // Keep naturally ended partial cycles visible, but separate from full-cycle
    // averages. A canceled cycle may still own an unfinished DMA request.
    const uint64_t total = _telemetryFgCycles + _telemetryIrqCycles;
    if (complete && total <= UINT32_MAX)
    {
        if (_telemetryTimingValid)
        {
            _telemetryFg.add(static_cast<uint32_t>(_telemetryFgCycles));
            _telemetryIrq.add(static_cast<uint32_t>(_telemetryIrqCycles));
            _telemetryCpu.add(static_cast<uint32_t>(total));
        }
        else
        {
            _telemetryPartial.add(static_cast<uint32_t>(total));
        }
    }
    else
    {
        ++_telemetryCanceled;
    }
    _telemetryTimingActive = false;
    _telemetryRequestActive = false;
}

void DynamixelControl::finishMotionTiming(const DxlDmaTiming& timing)
{
    if (_timedMotion == Motion::Count)
    {
        return;
    }
    // Reject intervals that could span a DWT wrap. The hardware sequence also
    // prevents a failed DMA admission from reusing the previous TC timestamp.
    if (timing.sequence != _motionSequenceBefore &&
        HAL_GetTick() - _activeMotionTiming.tick < DMA_TIMING_LIMIT_MS)
    {
        const uint8_t index = static_cast<uint8_t>(_timedMotion);
        _motionStart[index].add(timing.txStartCycle - _activeMotionTiming.cycle);
        if (timing.txComplete)
        {
            _motionTx[index].add(timing.txCompleteCycle - _activeMotionTiming.cycle);
        }
        else
        {
            ++_motionNoTx;
        }
    }
    else
    {
        ++_motionNoTx;
    }
    _timedMotion = Motion::Count;
}

void DynamixelControl::reportDmaPerformance(uint32_t now)
{
    if (!_timingEnabled || now - _lastDmaReport < DMA_REPORT_MS)
    {
        return;
    }
    _lastDmaReport = now;
    // Keep individual lines below Debug's 128-byte formatting buffer.
    LOG_DEBUG("[DXL perf] telemetry full n=%lu cpu_us avg=%lu max=%lu\n",
              static_cast<unsigned long>(_telemetryCpu.count),
              static_cast<unsigned long>(_telemetryCpu.meanUs()),
              static_cast<unsigned long>(_telemetryCpu.maxUs()));
    LOG_DEBUG("[DXL perf] telemetry partial n=%lu cpu_us avg=%lu max=%lu canceled=%lu\n",
              static_cast<unsigned long>(_telemetryPartial.count),
              static_cast<unsigned long>(_telemetryPartial.meanUs()),
              static_cast<unsigned long>(_telemetryPartial.maxUs()),
              static_cast<unsigned long>(_telemetryCanceled));
    LOG_DEBUG("[DXL perf] telemetry fg_us avg=%lu irq_us avg=%lu\n",
              static_cast<unsigned long>(_telemetryFg.meanUs()),
              static_cast<unsigned long>(_telemetryIrq.meanUs()));
    LOG_DEBUG("[DXL perf] read/poll n=%lu elapsed_us avg=%lu max=%lu\n",
              static_cast<unsigned long>(_dmaService.count),
              static_cast<unsigned long>(_dmaService.meanUs()),
              static_cast<unsigned long>(_dmaService.maxUs()));
    LOG_DEBUG("[DXL perf] motor_tick_no_maint_completion n=%lu elapsed_us max=%lu\n",
              static_cast<unsigned long>(_motorTick.count),
              static_cast<unsigned long>(_motorTick.maxUs()));
    const char* const names[] = {"traction", "arm", "joint_pitch", "joint_roll", "cable"};
    for (uint8_t i = 0; i < static_cast<uint8_t>(Motion::Count); ++i)
    {
        if (_motionStart[i].count != 0U || _motionTx[i].count != 0U)
        {
            LOG_DEBUG("[DXL perf] %s start n=%lu avg=%lu max=%lu us; TC n=%lu avg=%lu max=%lu us\n",
                      names[i],
                      static_cast<unsigned long>(_motionStart[i].count),
                      static_cast<unsigned long>(_motionStart[i].meanUs()),
                      static_cast<unsigned long>(_motionStart[i].maxUs()),
                      static_cast<unsigned long>(_motionTx[i].count),
                      static_cast<unsigned long>(_motionTx[i].meanUs()),
                      static_cast<unsigned long>(_motionTx[i].maxUs()));
        }
        _motionStart[i] = {};
        _motionTx[i] = {};
    }
    LOG_DEBUG("[DXL perf] superseded=%lu no_tc_or_expired=%lu\n",
              static_cast<unsigned long>(_motionSuperseded),
              static_cast<unsigned long>(_motionNoTx));
    _dmaService = {};
    _motorTick = {};
    _telemetryCpu = {};
    _telemetryFg = {};
    _telemetryIrq = {};
    _telemetryPartial = {};
    _telemetryCanceled = 0U;
    _motionSuperseded = 0U;
    _motionNoTx = 0U;
}
#endif // DEBUG
