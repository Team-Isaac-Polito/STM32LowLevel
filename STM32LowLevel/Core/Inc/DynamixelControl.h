#ifndef DYNAMIXEL_CONTROL_H
#define DYNAMIXEL_CONTROL_H

#include <cstdint>

class CanWrapper;

/**
 * @brief RESEQ motor control FSMs for the bare-metal foreground loop.
 * @note All functions must be called from the same foreground context.
 *       The transport does not depend on these FSMs or on an RTOS.
 */
namespace MotorControl
{
/** @brief Start the motor power-up/configuration sequence without waiting. */
void start(CanWrapper& can, uint32_t now);
/** @brief True after configuration and startup homing have succeeded. */
bool ready();
/** @brief Service one bus transaction and advance eligible FSMs. */
void tick(uint32_t now);
/** @brief Process a CAN command into the corresponding latest-value mailbox. */
void command(uint8_t msgId, const uint8_t* msgData);
/** @brief Invalidate pending movement and prioritize velocity stop requests. */
void stop();
}

#endif // DYNAMIXEL_CONTROL_H
