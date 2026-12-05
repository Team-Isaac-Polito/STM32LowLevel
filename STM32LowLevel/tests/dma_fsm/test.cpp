#include "DynamixelLL.h"
#include "stm32g4xx_ll_crc.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

#ifdef TEST_CONTROL
#include "DynamixelControl.h"
#include "CanWrapper.h"
#include "mod_config.h"
#include "definitions.h"
#include "communication.h"
#include <sys/mman.h>
#endif

namespace
{
uint32_t tick = 0U;
struct MockBus
{
    DxlDmaState state = DXL_DMA_IDLE;
    std::vector<uint8_t> packet;
    std::deque<std::vector<uint8_t>> frames;
    uint32_t started = 0U;
    uint32_t timeout = 0U;
    uint8_t expected = 0U;
    bool reject = false;
    bool hold = false;
    unsigned starts = 0U;
};

MockBus buses[2];
bool autoComplete = false;
int missingId = -1;
uint32_t registers[253][147] = {};
unsigned velocityWrites = 0U;
unsigned zeroVelocityWrites = 0U;
unsigned rebootWrites = 0U;

MockBus& bus(USART_TypeDef* uart)
{
    assert(uart == USART2 || uart == USART3);
    return buses[uart == USART2 ? 0U : 1U];
}

void crc(std::vector<uint8_t>& packet)
{
    LL_CRC_ResetCRCCalculationUnit(CRC);
    for (uint8_t byte : packet)
    {
        LL_CRC_FeedData8(CRC, byte);
    }
    const auto value = LL_CRC_ReadData16(CRC);
    packet.push_back(static_cast<uint8_t>(value));
    packet.push_back(static_cast<uint8_t>(value >> 8U));
}

std::vector<uint8_t> status(uint8_t id, uint8_t error, uint32_t value, uint8_t width)
{
    std::vector<uint8_t> payload = {0x55U, error};
    for (uint8_t i = 0; i < width; ++i)
    {
        payload.push_back(static_cast<uint8_t>(value >> (8U * i)));
    }
    std::vector<uint8_t> frame = {0xFFU, 0xFFU, 0xFDU, 0U, id, 0U, 0U};
    for (unsigned i = 0; i < payload.size(); ++i)
    {
        frame.push_back(payload[i]);
        if (i >= 2U && payload[i - 2U] == 0xFFU && payload[i - 1U] == 0xFFU && payload[i] == 0xFDU)
        {
            frame.push_back(0xFDU);
        }
    }
    const auto length = frame.size() - 7U + 2U;
    frame[5] = static_cast<uint8_t>(length);
    frame[6] = static_cast<uint8_t>(length >> 8U);
    crc(frame);
    return frame;
}

std::vector<uint8_t> unstuff(const std::vector<uint8_t>& packet)
{
    std::vector<uint8_t> body;
    for (unsigned i = 7U; i < packet.size() - 2U; ++i)
    {
        body.push_back(packet[i]);
        const unsigned n = body.size();
        if (n >= 3U && body[n - 3U] == 0xFFU && body[n - 2U] == 0xFFU && body[n - 1U] == 0xFDU)
        {
            assert(i + 1U < packet.size() - 2U && packet[i + 1U] == 0xFDU);
            ++i;
        }
    }
    return body;
}

uint32_t unpack(const std::vector<uint8_t>& bytes, unsigned offset, uint8_t width)
{
    uint32_t value = 0U;
    for (uint8_t i = 0; i < width; ++i)
    {
        value |= static_cast<uint32_t>(bytes.at(offset + i)) << (8U * i);
    }
    return value;
}

void applyWrite(uint8_t id, uint16_t address, uint32_t value)
{
    assert(id < 253U && address < 147U);
    if (id == missingId)
    {
        return;
    }
    registers[id][address] = value;
    if (address == 104U)
    {
        ++velocityWrites;
        if (value == 0U)
        {
            ++zeroVelocityWrites;
        }
    }
}

void autoRespond(MockBus& b)
{
    const auto body = unstuff(b.packet);
    const uint8_t instruction = body.at(0);
    const uint8_t id = b.packet[4];
    if (instruction == 0x08U)
    {
        ++rebootWrites;
        if (id != missingId)
        {
            b.frames.push_back(status(id, 0U, 0U, 0U));
        }
    }
    else
    {
        const auto address = static_cast<uint16_t>(unpack(body, 1U, 2U));
        assert(address < 147U);
        if (instruction == 0x02U || instruction == 0x82U)
        {
            const uint8_t width = body.at(3);
            if (instruction == 0x02U && id != missingId)
            {
                b.frames.push_back(status(id, 0U, registers[id][address], width));
            }
            else if (instruction == 0x82U)
            {
                // Return out of order to exercise ID-based result association.
                for (unsigned i = body.size(); i-- > 5U;)
                {
                    const uint8_t motor = body[i];
                    if (motor != missingId)
                    {
                        b.frames.push_back(status(motor, 0U, registers[motor][address], width));
                    }
                }
            }
        }
        else if (instruction == 0x03U)
        {
            applyWrite(id, address, unpack(body, 3U, static_cast<uint8_t>(body.size() - 3U)));
            if (id != missingId)
            {
                b.frames.push_back(status(id, 0U, 0U, 0U));
            }
        }
        else
        {
            assert(instruction == 0x83U);
            const uint8_t width = body.at(3);
            for (unsigned i = 5U; i < body.size(); i += width + 1U)
            {
                applyWrite(body[i], address, unpack(body, i + 1U, width));
            }
        }
    }
    b.state = b.frames.size() == b.expected ? DXL_DMA_COMPLETE : DXL_DMA_RECEIVING;
}
} // namespace

uint32_t HAL_GetTick() { return tick; }

extern "C" bool dxlDmaStart(USART_TypeDef* uart, const uint8_t* packet, uint16_t length,
                            uint8_t replies, uint32_t timeout)
{
    auto& b = bus(uart);
    if (b.reject)
    {
        b.reject = false;
        return false;
    }
    assert(b.state == DXL_DMA_IDLE);
    b.packet.assign(packet, packet + length);
    const uint16_t field = static_cast<uint16_t>(packet[5] | (packet[6] << 8U));
    assert(field + 7U == length);
    std::vector<uint8_t> check(packet, packet + length - 2U);
    crc(check);
    assert(check == b.packet);
    b.frames.clear();
    b.expected = replies;
    b.started = tick;
    b.timeout = timeout;
    b.state = DXL_DMA_SENDING;
    ++b.starts;
    return true;
}

extern "C" DxlDmaState dxlDmaService(USART_TypeDef* uart)
{
    auto& b = bus(uart);
    if (autoComplete && b.state == DXL_DMA_SENDING && !b.hold && tick - b.started >= 1U)
    {
        autoRespond(b);
    }
    if ((b.state == DXL_DMA_SENDING || b.state == DXL_DMA_RECEIVING) && tick - b.started >= b.timeout)
    {
        b.state = DXL_DMA_ERROR;
    }
    return b.state;
}

extern "C" bool dxlDmaReadFrame(USART_TypeDef* uart, uint8_t* frame, uint16_t* length)
{
    auto& b = bus(uart);
    if (b.frames.empty() || b.state == DXL_DMA_ERROR)
    {
        return false;
    }
    *length = static_cast<uint16_t>(b.frames.front().size());
    std::memcpy(frame, b.frames.front().data(), *length);
    b.frames.pop_front();
    if (b.frames.empty() && b.state == DXL_DMA_COMPLETE)
    {
        b.state = DXL_DMA_IDLE;
    }
    return true;
}

extern "C" void dxlDmaCancel(USART_TypeDef* uart)
{
    auto& b = bus(uart);
    b.state = DXL_DMA_IDLE;
    b.frames.clear();
}

static void testTransport()
{
    DynamixelLL a(USART2);
    DynamixelLL b(USART3);
    const uint8_t ids[] = {7U, 9U};
    assert(a.startRead(ids, 2U, DxlRegister::PresentPosition));
    assert(a.poll() == DxlRequestState::Pending);
    assert(!a.startRead(ids, 2U, DxlRegister::PresentPosition));
    a.release(); // Pending requests must not be released.
    assert(!a.ready());
    assert(b.startRead(ids, 1U, DxlRegister::Temperature));

    bus(USART2).frames.push_back(status(9U, 0U, 123U, 4U));
    bus(USART2).state = DXL_DMA_RECEIVING;
    assert(a.poll() == DxlRequestState::Pending);
    int32_t position = -1;
    assert(!a.result(9U, position) && position == -1);

    bus(USART2).frames.push_back(status(7U, 0U, 0x00FDFFFFU, 4U));
    bus(USART2).state = DXL_DMA_COMPLETE;
    assert(a.poll() == DxlRequestState::Complete);
    assert(a.result(7U, position) && position == 0x00FDFFFF);
    assert(a.result(9U, position) && position == 123);
    a.release();
    assert(a.ready());

    bus(USART3).frames.push_back(status(7U, 0U, 42U, 1U));
    bus(USART3).state = DXL_DMA_COMPLETE;
    assert(b.poll() == DxlRequestState::Complete);
    uint8_t temp = 0U;
    assert(b.result(7U, temp) && temp == 42U);
    b.release();

    const uint32_t values[] = {0x00FDFFFFU, 1U};
    assert(a.startWrite(ids, 2U, DxlRegister::GoalPosition, values));
    const auto body = unstuff(bus(USART2).packet);
    assert(body[0] == 0x83U && unpack(body, 6U, 4U) == values[0]);
    assert(bus(USART2).expected == 0U);
    bus(USART2).state = DXL_DMA_COMPLETE;
    assert(a.poll() == DxlRequestState::Complete);
    a.release();

    assert(a.startRead(ids, 1U, DxlRegister::HardwareError));
    bus(USART2).frames.push_back(status(7U, 0x80U, 0x20U, 1U));
    bus(USART2).state = DXL_DMA_COMPLETE;
    assert(a.poll() == DxlRequestState::Complete);
    uint8_t error = 0U;
    assert(a.result(7U, error) && error == 0x20U);
    a.release();

    assert(a.startRead(ids, 2U, DxlRegister::PresentPosition));
    bus(USART2).frames.push_back(status(9U, 0U, 77U, 4U));
    bus(USART2).state = DXL_DMA_RECEIVING;
    assert(a.poll() == DxlRequestState::Pending);
    tick += bus(USART2).timeout;
    assert(a.poll() == DxlRequestState::Failed);
    assert(a.result(9U, position) && position == 77);
    assert(!a.result(7U, position));
    a.release();
    assert(!a.ready());
    tick += 2U;
    assert(a.ready());

    bus(USART2).reject = true;
    assert(a.startRead(ids, 1U, DxlRegister::Temperature));
    assert(a.poll() == DxlRequestState::Failed);
    a.release();
    tick += 2U;
    assert(a.ready());

    // Reject a duplicate group without touching DMA or creating a task.
    const uint8_t duplicate[] = {7U, 7U};
    const auto starts = bus(USART2).starts;
    assert(!a.startRead(duplicate, 2U, DxlRegister::PresentPosition));
    assert(bus(USART2).starts == starts);
    std::puts("Nonblocking protocol tests passed");
}

#ifdef TEST_CONTROL
static unsigned canFrames[256] = {};
bool CanWrapper::sendMessage(uint8_t type, const void* data, uint8_t length)
{
    assert(data && length > 0U);
    ++canFrames[type];
    return true;
}

static void advance(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; ++i)
    {
        ++tick;
        MotorControl::tick(tick);
    }
}

static void testControl()
{
    autoComplete = true;
#ifdef MODC_ARM
    // Map a mock blank home page at the address expected by firmware.
    void* page = mmap(reinterpret_cast<void*>(0x0807F000UL), 4096U,
                      PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    assert(page != MAP_FAILED);
    std::memset(page, 0xFF, 4096U);
    const uint8_t ids[] = {SERVO_ARM_1A_PITCH_ID, SERVO_ARM_1B_PITCH_ID,
                           SERVO_ARM_2_PITCH_ID, SERVO_ARM_3_ROLL_ID,
                           SERVO_ARM_4_PITCH_ID, SERVO_ARM_5_ROLL_ID, SERVO_ARM_6_BEAK_ID};
    const int32_t home[] = ARM_DEFAULT_HOME;
    for (unsigned i = 0; i < sizeof(ids); ++i)
    {
        registers[ids[i]][132] = static_cast<uint32_t>(home[i]);
    }
#endif
#ifdef MODC_JOINT
    missingId = SERVO_JOINT_ROLL_ID; // Not installed on the current hardware.
#endif
    CanWrapper can;
    MotorControl::start(can, tick);
    for (unsigned i = 0; i < 2500U && !MotorControl::ready(); ++i)
    {
        advance(1U);
    }
    assert(MotorControl::ready());
    assert(registers[SERVO_TRACTION_R_ID][64] == 1U);
    assert(registers[SERVO_TRACTION_R_ID][10] == 1U);
    advance(200U);
    assert(canFrames[MOTOR_FEEDBACK] != 0U && canFrames[MOTOR_TRACTION_ERROR_STATUS] != 0U);
#ifdef MODC_ARM
    assert(canFrames[ARM_VELOCITY_FEEDBACK] != 0U && canFrames[MOTOR_ARM_ERROR_STATUS] != 0U);
#endif
#ifdef MODC_JOINT
    assert(canFrames[JOINT_PITCH_1A1B_FEEDBACK] != 0U);
    assert(canFrames[JOINT_ROLL_2_FEEDBACK] == 0U);
#endif
    const float rpm[] = {10.0f, 10.0f};
    MotorControl::command(MOTOR_SETPOINT, reinterpret_cast<const uint8_t*>(rpm));
    advance(100U);
    assert(registers[SERVO_TRACTION_R_ID][104] != 0U);

    // In-flight reads remain owned, but a stop command invalidates queued motion.
    const auto before = zeroVelocityWrites;
    MotorControl::stop();
    advance(100U);
    assert(zeroVelocityWrites > before);
    assert(registers[SERVO_TRACTION_R_ID][104] == 0U);

#ifdef MODC_ARM
    const int32_t open = 1;
    MotorControl::command(ARM_ROLL_6_SETPOINT, reinterpret_cast<const uint8_t*>(&open));
    advance(100U);
    assert(registers[SERVO_ARM_6_BEAK_ID][116] == static_cast<uint32_t>(BEAK_POS_OPEN));
#endif
#ifdef MODC_CABLE_ROL
    registers[SERVO_CABLE_ROL_ID][132] = 20U;
    registers[SERVO_CABLE_ROL_ID][126] = 100U;
    const uint8_t compliance[] = {1U, 200U, 0U};
    MotorControl::command(CABLE_ROL_COMPLIANCE_CTRL, compliance);
    advance(100U);
    assert(registers[SERVO_CABLE_ROL_ID][116] != 0U);
#endif

    // A reboot suspends only that FSM; telemetry for unaffected groups can run.
    uint8_t payload[4] = {};
    MotorControl::command(MOTOR_TRACTION_REBOOT, payload);
    advance(100U);
    assert(rebootWrites >= 2U);
    const auto starts = bus(USART2).starts;
    advance(200U);
    assert(MotorControl::ready() && bus(USART2).starts >= starts);
    advance(2300U);
    assert(MotorControl::ready());

    // All-torque-off takes priority over ordinary control and is acknowledged
    // by readback for installed motors.
    MotorControl::command(TORQUE_ENABLE_DISABLE, payload);
    advance(300U);
    assert(registers[SERVO_TRACTION_R_ID][64] == 0U);
    assert(registers[SERVO_TRACTION_L_ID][64] == 0U);
    std::puts("Application FSM smoke test passed");
}
#endif

int main()
{
    testTransport();
#ifdef TEST_CONTROL
    testControl();
#endif
}
