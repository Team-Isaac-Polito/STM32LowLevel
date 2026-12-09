#include "DynamixelDMA.h"
#include "stm32g4xx_ll_dma.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_crc.h"
#include "stm32g4xx_ll_usart.h"
#include "stm32g4xx_hal.h"
#include <cstring>

namespace
{
constexpr uint16_t RX_CAPACITY = 256;
constexpr uint8_t HEADER[4] = {0xFF, 0xFF, 0xFD, 0x00};
constexpr uint8_t STATUS_INST = 0x55;
constexpr uint8_t SYNC_READ_INST = 0x82;
constexpr uint8_t BULK_READ_INST = 0x92;

/** @brief One CRC-validated status frame, retained until consumed by foreground code. */
struct RawFrame
{
    uint16_t length;
    uint8_t bytes[DXL_DMA_MAX_FRAME];
};
/** @brief Per-USART hardware mapping, owned buffers and transaction state. */
struct Bus
{
    USART_TypeDef* uart;                       ///< USART peripheral.
    uint32_t txCh;                             ///< TX DMA1 channel.
    uint32_t rxCh;                             ///< RX DMA1 channel.
    GPIO_TypeDef* dirPort;                     ///< Half-duplex transceiver direction port.
    uint32_t dirPin;                           ///< Half-duplex transceiver direction pin.
    alignas(4) uint8_t tx[DXL_DMA_MAX_PACKET]; ///< Owned TX packet; remains valid until DMA completes.
    alignas(4) uint8_t rx[RX_CAPACITY];        ///< Circular DMA RX buffer.
    RawFrame replies[DXL_DMA_MAX_REPLIES];     ///< Validated status frames awaiting foreground consumption.
    volatile DxlDmaState state;                ///< Shared transaction state.
    volatile bool fault;                       ///< ISR/foreground transport error latch.
    volatile bool rxReady;                     ///< New RX event pending foreground parsing.
    volatile uint32_t wraps;                   ///< Number of complete RX buffer revolutions.
    uint32_t consumed;                         ///< Total RX bytes consumed by the parser.
    uint32_t started;                          ///< Transaction start tick.
    uint32_t timeout;                          ///< Total transaction timeout in milliseconds.
    uint16_t frameLength;                      ///< Bytes currently assembled in scratch.
    uint16_t frameTarget;                      ///< Expected total frame length, once known.
    uint8_t scratch[DXL_DMA_MAX_FRAME];        ///< Packet under assembly.
    uint8_t expected;                          ///< Expected status reply count.
    uint8_t expectedIds[DXL_DMA_MAX_REPLIES];  ///< Expected responder IDs.
    uint8_t received;                          ///< Validated status frames captured.
    uint8_t read;                              ///< Status frames consumed by foreground.
#ifdef DEBUG
    volatile uint32_t irqCycles;              ///< Cumulative cycles in this bus's IRQ handlers.
    uint32_t sequence;                        ///< Hardware transaction sequence.
    uint32_t txStartCycle;                    ///< TX DMA request enable timestamp.
    volatile uint32_t txCompleteCycle;         ///< USART TC observation timestamp.
    volatile bool txComplete;                  ///< Valid TC timestamp for the current sequence.
#endif // DEBUG
};

// These are the two independent hardware buses, not two implementations.
Bus buses[2] = {{USART2, LL_DMA_CHANNEL_1, LL_DMA_CHANNEL_2, GPIOA, LL_GPIO_PIN_1},
                {USART3, LL_DMA_CHANNEL_3, LL_DMA_CHANNEL_4, GPIOB, LL_GPIO_PIN_14}};

/**
 * @brief Find the transport context associated with a USART.
 * @param uart USART peripheral.
 * @return Matching bus, or nullptr for an unsupported USART.
 */
Bus* findBus(USART_TypeDef* uart)
{
    for (auto& bus : buses)
    {
        if (bus.uart == uart)
        {
            return &bus;
        }
    }
    return nullptr;
}

/**
 * @brief Clear all TX DMA flags for the selected channel.
 * @param b Bus context.
 */
void clearTxFlags(Bus& b)
{
    if (b.uart == USART2)
    {
        LL_DMA_ClearFlag_GI1(DMA1);
    }
    else
    {
        LL_DMA_ClearFlag_GI3(DMA1);
    }
}

/**
 * @brief Clear all RX DMA flags before arming reception.
 * @param b Bus context.
 */
void clearRxFlags(Bus& b)
{
    if (b.uart == USART2)
    {
        LL_DMA_ClearFlag_GI2(DMA1);
    }
    else
    {
        LL_DMA_ClearFlag_GI4(DMA1);
    }
}

/**
 * @brief Read the TX DMA transfer-error flag.
 * @param b Bus context.
 * @return True if TE is set.
 */
bool txError(Bus& b)
{
    return b.uart == USART2 ? LL_DMA_IsActiveFlag_TE1(DMA1) : LL_DMA_IsActiveFlag_TE3(DMA1);
}

/**
 * @brief Read the TX DMA transfer-complete flag.
 * @param b Bus context.
 * @return True if TC is set.
 */
bool txComplete(Bus& b)
{
    return b.uart == USART2 ? LL_DMA_IsActiveFlag_TC1(DMA1) : LL_DMA_IsActiveFlag_TC3(DMA1);
}

/**
 * @brief Read the RX DMA transfer-error flag.
 * @param b Bus context.
 * @return True if TE is set.
 */
bool rxError(Bus& b)
{
    return b.uart == USART2 ? LL_DMA_IsActiveFlag_TE2(DMA1) : LL_DMA_IsActiveFlag_TE4(DMA1);
}

/**
 * @brief Read the RX DMA transfer-complete flag.
 * @param b Bus context.
 * @return True if TC is set.
 */
bool rxComplete(Bus& b)
{
    return b.uart == USART2 ? LL_DMA_IsActiveFlag_TC2(DMA1) : LL_DMA_IsActiveFlag_TC4(DMA1);
}

/**
 * @brief Read the RX DMA half-transfer flag.
 * @param b Bus context.
 * @return True if HT is set.
 */
bool rxHalf(Bus& b)
{
    return b.uart == USART2 ? LL_DMA_IsActiveFlag_HT2(DMA1) : LL_DMA_IsActiveFlag_HT4(DMA1);
}

/**
 * @brief Disable TX DMA requests, channel and completion/error interrupts.
 * @param b Bus context.
 */
void stopTx(Bus& b)
{
    LL_USART_DisableDMAReq_TX(b.uart);
    LL_USART_DisableIT_TC(b.uart);
    LL_DMA_DisableIT_TC(DMA1, b.txCh);
    LL_DMA_DisableIT_TE(DMA1, b.txCh);
    LL_DMA_DisableChannel(DMA1, b.txCh);
    clearTxFlags(b);
}

/**
 * @brief Disable RX DMA requests, channel and reception interrupts.
 * @param b Bus context.
 */
void stopRx(Bus& b)
{
    LL_USART_DisableDMAReq_RX(b.uart);
    LL_USART_DisableIT_IDLE(b.uart);
    LL_USART_DisableIT_ERROR(b.uart);
    LL_DMA_DisableIT_HT(DMA1, b.rxCh);
    LL_DMA_DisableIT_TC(DMA1, b.rxCh);
    LL_DMA_DisableIT_TE(DMA1, b.rxCh);
    LL_DMA_DisableChannel(DMA1, b.rxCh);
    clearRxFlags(b);
}

/**
 * @brief Reset RX accounting and arm circular DMA and USART receive interrupts.
 * @param b Bus context.
 */
void startRx(Bus& b)
{
    stopRx(b);
    b.wraps = 0;
    b.rxReady = false;
    b.consumed = 0;
    b.frameLength = 0;
    b.frameTarget = 0;
    LL_DMA_SetMode(DMA1, b.rxCh, LL_DMA_MODE_CIRCULAR);
    LL_DMA_ConfigAddresses(DMA1,
                           b.rxCh,
                           LL_USART_DMA_GetRegAddr(b.uart, LL_USART_DMA_REG_DATA_RECEIVE),
                           reinterpret_cast<uint32_t>(b.rx),
                           LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_SetDataLength(DMA1, b.rxCh, RX_CAPACITY);
    clearRxFlags(b);
    LL_USART_RequestRxDataFlush(b.uart);
    LL_USART_ClearFlag_ORE(b.uart);
    LL_USART_ClearFlag_FE(b.uart);
    LL_USART_ClearFlag_NE(b.uart);
    LL_USART_ClearFlag_IDLE(b.uart);
    LL_DMA_EnableIT_HT(DMA1, b.rxCh);
    LL_DMA_EnableIT_TC(DMA1, b.rxCh);
    LL_DMA_EnableIT_TE(DMA1, b.rxCh);
    LL_DMA_EnableChannel(DMA1, b.rxCh);
    LL_USART_EnableDMAReq_RX(b.uart);
    LL_USART_EnableIT_IDLE(b.uart);
    LL_USART_EnableIT_ERROR(b.uart);
}

/**
 * @brief Stop the active transaction and mark a transport error.
 * @param b Bus context.
 * @note Preserves the caller's interrupt mask and returns the transceiver to RX.
 */
void fail(Bus& b)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    stopTx(b);
    stopRx(b);
    LL_GPIO_ResetOutputPin(b.dirPort, b.dirPin);
    b.fault = true;
    b.state = DxlDmaError;
    __set_PRIMASK(primask);
}

// Retry if TC changes across the CNDTR read or the counter is reloading.
/**
 * @brief Take a bounded snapshot of the circular DMA producer count.
 * @param b Bus context.
 * @return Total bytes produced; marks the bus faulty if a stable snapshot is unavailable.
 */
uint32_t produced(Bus& b)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t total = 0U;
    bool stable = false;
    for (uint8_t attempt = 0; attempt < 4U; ++attempt)
    {
        const bool before = rxComplete(b);
        const uint32_t remaining = LL_DMA_GetDataLength(DMA1, b.rxCh);
        const bool after = rxComplete(b);
        if (rxError(b) || (after && rxHalf(b)))
        {
            break;
        }
        if (before == after && remaining != 0U && remaining <= RX_CAPACITY)
        {
            total = (b.wraps + (after ? 1U : 0U)) * RX_CAPACITY + RX_CAPACITY - remaining;
            stable = true;
            break;
        }
    }
    if (!stable)
    {
        b.fault = true;
    }
    __set_PRIMASK(primask);
    return total;
}

// Incremental framing; no CPU read of USART RDR while RX DMA is active.
// Decode only complete responses; malformed/echo frames do not consume
// one of the expected reply slots.
/**
 * @brief Check status instruction, responder ID, duplicate ID and packet CRC.
 * @param b Bus context containing the assembled frame.
 * @return True if the status frame can be accepted.
 */
bool validStatus(Bus& b)
{
    if (b.scratch[7] != STATUS_INST)
    {
        return false;
    }
    const uint8_t id = b.scratch[4];
    bool requested = false;
    for (uint8_t i = 0; i < b.expected; ++i)
    {
        if (b.expectedIds[i] == id)
        {
            requested = true;
        }
    }
    if (!requested)
    {
        return false;
    }
    for (uint8_t i = 0; i < b.received; ++i)
    {
        if (b.replies[i].bytes[4] == id)
        {
            return false;
        }
    }

    LL_CRC_ResetCRCCalculationUnit(CRC);
    for (uint16_t i = 0; i < b.frameLength - 2U; ++i)
    {
        LL_CRC_FeedData8(CRC, b.scratch[i]);
    }
    const uint16_t computed = static_cast<uint16_t>(LL_CRC_ReadData16(CRC));
    const uint16_t transmitted = static_cast<uint16_t>(b.scratch[b.frameLength - 2U]) |
                                 (static_cast<uint16_t>(b.scratch[b.frameLength - 1U]) << 8);
    return transmitted == computed;
}

/**
 * @brief Advance the packet framing state by one already-received byte.
 * @param b Bus context.
 * @param value Next RX byte.
 */
void acceptByte(Bus& b, uint8_t value)
{
    if (b.frameLength < 4)
    {
        if (value == HEADER[b.frameLength])
        {
            b.scratch[b.frameLength++] = value;
        }
        else
        {
            b.frameLength = (value == 0xFF) ? 1 : 0;
            if (b.frameLength)
            {
                b.scratch[0] = value;
            }
        }
        return;
    }
    if (b.frameLength >= DXL_DMA_MAX_FRAME)
    {
        b.fault = true;
        return;
    }
    b.scratch[b.frameLength++] = value;
    if (b.frameLength == 7)
    {
        const uint32_t size = 7U + static_cast<uint32_t>(b.scratch[5]) + (static_cast<uint32_t>(b.scratch[6]) << 8);
        if (size < 11U || size > DXL_DMA_MAX_FRAME)
        {
            b.frameLength = 0;
            b.frameTarget = 0;
            return;
        }
        b.frameTarget = static_cast<uint16_t>(size);
    }
    if (b.frameTarget != 0 && b.frameLength == b.frameTarget)
    {
        if (validStatus(b))
        {
            if (b.received >= b.expected || b.received >= DXL_DMA_MAX_REPLIES)
            {
                b.fault = true;
                return;
            }
            auto& response = b.replies[b.received++];
            response.length = b.frameLength;
            memcpy(response.bytes, b.scratch, b.frameLength);
        }
        b.frameLength = 0;
        b.frameTarget = 0;
    }
}

/**
 * @brief Handle TX DMA completion/error and arm USART TC after the final byte.
 * @param uart USART peripheral.
 */
void txIrq(USART_TypeDef* uart)
{
    Bus* b = findBus(uart);
    if (!b || b->state != DxlDmaSending)
    {
        return;
    }
    const bool error = txError(*b);
    const bool done = txComplete(*b);
    clearTxFlags(*b);
    if (error)
    {
        fail(*b);
    }
    else if (done)
    {
        // DMA TC precedes USART TC: leave direction asserted.
        LL_USART_DisableDMAReq_TX(uart);
        LL_DMA_DisableIT_TC(DMA1, b->txCh);
        // Arm UART TC only after DMA provided the final byte to TDR.
        LL_USART_EnableIT_TC(uart);
    }
}

/**
 * @brief Handle RX half-transfer/wrap/error and notify foreground parsing.
 * @param uart USART peripheral.
 */
void rxIrq(USART_TypeDef* uart)
{
    Bus* b = findBus(uart);
    if (!b || b->state != DxlDmaReceiving)
    {
        return;
    }
    const bool error = rxError(*b);
    const bool half = rxHalf(*b);
    const bool complete = rxComplete(*b);
    if (error || (half && complete))
    {
        fail(*b);
        return;
    }
    // Acknowledge only observed flags; a new TC must not be erased by HT.
    if (half)
    {
        if (uart == USART2)
        {
            LL_DMA_ClearFlag_HT2(DMA1);
        }
        else
        {
            LL_DMA_ClearFlag_HT4(DMA1);
        }
    }
    if (complete)
    {
        if (uart == USART2)
        {
            LL_DMA_ClearFlag_TC2(DMA1);
        }
        else
        {
            LL_DMA_ClearFlag_TC4(DMA1);
        }
        ++b->wraps;
    }
    b->rxReady = true;
}

/**
 * @brief Handle wire-level TX completion, RX idle detection and USART errors.
 * @param uart USART peripheral.
 */
void uartIrq(USART_TypeDef* uart)
{
    Bus* b = findBus(uart);
    if (!b)
    {
        return;
    }
    if (LL_USART_IsEnabledIT_TC(uart) && LL_USART_IsActiveFlag_TC(uart))
    {
        LL_USART_ClearFlag_TC(uart);
        if (b->state == DxlDmaSending)
        {
#ifdef DEBUG
            b->txCompleteCycle = DWT->CYCCNT;
            b->txComplete = true;
#endif // DEBUG
            stopTx(*b);
            if (b->expected != 0)
            {
                startRx(*b);
                LL_GPIO_ResetOutputPin(b->dirPort, b->dirPin);
                b->state = DxlDmaReceiving;
            }
            else
            {
                LL_GPIO_ResetOutputPin(b->dirPort, b->dirPin);
                b->state = DxlDmaComplete;
            }
        }
    }
    if (LL_USART_IsActiveFlag_IDLE(uart))
    {
        LL_USART_ClearFlag_IDLE(uart);
        if (b->state == DxlDmaReceiving)
        {
            b->rxReady = true;
        }
    }
    bool error = false;
    if (LL_USART_IsActiveFlag_ORE(uart))
    {
        LL_USART_ClearFlag_ORE(uart);
        error = true;
    }
    if (LL_USART_IsActiveFlag_FE(uart))
    {
        LL_USART_ClearFlag_FE(uart);
        error = true;
    }
    if (LL_USART_IsActiveFlag_NE(uart))
    {
        LL_USART_ClearFlag_NE(uart);
        error = true;
    }
    if (error && b->state == DxlDmaReceiving)
    {
        fail(*b);
    }
}
} // namespace

extern "C" bool
dxlDmaStart(USART_TypeDef* uart, const uint8_t* packet, uint16_t length, uint8_t replies, uint32_t timeoutMs)
{
    Bus* b = findBus(uart);
    if (!b || !packet || length < 10U || length > DXL_DMA_MAX_PACKET || replies > DXL_DMA_MAX_REPLIES ||
        timeoutMs == 0U || !LL_USART_IsEnabled(uart) || __get_IPSR() != 0U)
    {
        return false;
    }

    // Only the requested motors can complete this transaction.
    uint8_t ids[DXL_DMA_MAX_REPLIES] = {};
    if (replies != 0U)
    {
        if (packet[4] != 0xFEU && replies == 1U)
        {
            ids[0] = packet[4];
        }
        else if (packet[4] == 0xFEU)
        {
            // Extract IDs from the unstuffed instruction body. On-wire packet
            // lengths/offsets can differ when a BULK_READ address is stuffed.
            uint8_t body[1U + 5U * DXL_DMA_MAX_REPLIES] = {};
            uint16_t used = 0U;
            for (uint16_t i = 7U; i < length - 2U; ++i)
            {
                if (used >= sizeof(body))
                {
                    return false;
                }
                body[used++] = packet[i];
                if (used >= 3U && body[used - 3U] == 0xFFU && body[used - 2U] == 0xFFU && body[used - 1U] == 0xFDU)
                {
                    if (i + 1U >= length - 2U || packet[i + 1U] != 0xFDU)
                    {
                        return false;
                    }
                    ++i;
                }
            }
            if (body[0] == SYNC_READ_INST && used == 5U + replies)
            {
                for (uint8_t i = 0; i < replies; ++i)
                {
                    ids[i] = body[5U + i];
                }
            }
            else if (body[0] == BULK_READ_INST && used == 1U + 5U * replies)
            {
                for (uint8_t i = 0; i < replies; ++i)
                {
                    ids[i] = body[1U + 5U * i];
                }
            }
            else
            {
                return false;
            }
        }
        else
        {
            return false;
        }
        for (uint8_t i = 0; i < replies; ++i)
        {
            for (uint8_t j = 0; j < i; ++j)
            {
                if (ids[j] == ids[i])
                {
                    return false;
                }
            }
        }
    }

    // Claim the whole request/response period, not merely the TX period.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool available = b->state == DxlDmaIdle;
    if (available)
    {
        b->state = DxlDmaSending;
    }
    __set_PRIMASK(primask);
    if (!available)
    {
        return false;
    }

    b->fault = false;
    b->expected = replies;
    memcpy(b->expectedIds, ids, sizeof(ids));
    b->received = 0;
    b->read = 0;
    b->started = HAL_GetTick();
    b->timeout = timeoutMs;
    memcpy(b->tx, packet, length);
    stopRx(*b);

    // Flush stale RDR data while RX DMA is disabled.
    LL_USART_RequestRxDataFlush(uart);
    LL_USART_ClearFlag_ORE(uart);
    LL_USART_ClearFlag_FE(uart);
    LL_USART_ClearFlag_NE(uart);

    LL_GPIO_SetOutputPin(b->dirPort, b->dirPin);
    LL_DMA_DisableChannel(DMA1, b->txCh);
    LL_DMA_SetMode(DMA1, b->txCh, LL_DMA_MODE_NORMAL);
    LL_DMA_ConfigAddresses(DMA1,
                           b->txCh,
                           reinterpret_cast<uint32_t>(b->tx),
                           LL_USART_DMA_GetRegAddr(uart, LL_USART_DMA_REG_DATA_TRANSMIT),
                           LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
    LL_DMA_SetDataLength(DMA1, b->txCh, length);
    clearTxFlags(*b);
    LL_USART_ClearFlag_TC(uart);
    LL_DMA_EnableIT_TC(DMA1, b->txCh);
    LL_DMA_EnableIT_TE(DMA1, b->txCh);
    LL_DMA_EnableChannel(DMA1, b->txCh);
#ifdef DEBUG
    ++b->sequence;
    b->txComplete = false;
    b->txStartCycle = DWT->CYCCNT;
#endif // DEBUG
    LL_USART_EnableDMAReq_TX(uart);
    return true;
}

extern "C" DxlDmaState dxlDmaService(USART_TypeDef* uart)
{
    Bus* b = findBus(uart);
    if (!b || b->state == DxlDmaError)
    {
        return DxlDmaError;
    }
    const DxlDmaState current = b->state;
    if (current == DxlDmaIdle || current == DxlDmaComplete)
    {
        return current;
    }
    const bool due = HAL_GetTick() - b->started >= b->timeout;
    if (!due && (current != DxlDmaReceiving || !b->rxReady))
    {
        return b->state;
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool ready = b->rxReady || due;
    b->rxReady = false;
    __set_PRIMASK(primask);
    if (b->state == DxlDmaReceiving && ready)
    {
        const uint32_t first = b->consumed;
        const uint32_t end = produced(*b);
        if (b->fault || end < first || end - first > RX_CAPACITY)
        {
            fail(*b);
            return DxlDmaError;
        }
        while (b->consumed != end && b->state == DxlDmaReceiving && b->received < b->expected)
        {
            acceptByte(*b, b->rx[b->consumed % RX_CAPACITY]);
            ++b->consumed;
            if (b->fault)
            {
                fail(*b);
                return DxlDmaError;
            }
        }

        // DMA may have overwritten the oldest byte during foreground parsing.
        // Validate the entire batch before exposing any newly parsed frames.
        __disable_irq();
        if (b->state == DxlDmaReceiving)
        {
            const uint32_t latest = produced(*b);
            if (b->fault || latest < end || latest - first > RX_CAPACITY || LL_USART_IsActiveFlag_ORE(uart) ||
                LL_USART_IsActiveFlag_FE(uart) || LL_USART_IsActiveFlag_NE(uart))
            {
                fail(*b);
            }
            else if (b->received == b->expected)
            {
                stopRx(*b);
                b->state = DxlDmaComplete;
            }
        }
        __set_PRIMASK(primask);
    }
    // Drain data already captured before declaring the transaction timed out.
    __disable_irq();
    if ((b->state == DxlDmaSending || b->state == DxlDmaReceiving) && due)
    {
        fail(*b);
    }
    __set_PRIMASK(primask);
    return b->state;
}

extern "C" bool dxlDmaReadFrame(USART_TypeDef* uart, uint8_t* frame, uint16_t* length)
{
    Bus* b = findBus(uart);
    if (!b || !frame || !length || b->fault || b->state == DxlDmaError || b->read >= b->received)
    {
        return false;
    }
    const RawFrame& result = b->replies[b->read++];
    *length = result.length;
    memcpy(frame, result.bytes, result.length);
    if (b->state == DxlDmaComplete && b->read == b->received)
    {
        b->state = DxlDmaIdle;
    }
    return true;
}

extern "C" void dxlDmaCancel(USART_TypeDef* uart)
{
    Bus* b = findBus(uart);
    if (!b)
    {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    stopTx(*b);
    stopRx(*b);
    LL_GPIO_ResetOutputPin(b->dirPort, b->dirPin);
    b->state = DxlDmaIdle;
    b->fault = false;
    b->expected = b->received = b->read = 0;
    __set_PRIMASK(primask);
}

#ifdef DEBUG
extern "C" DxlDmaTiming dxlDmaTiming(USART_TypeDef* uart)
{
    const Bus* b = findBus(uart);
    DxlDmaTiming timing = {};
    if (b)
    {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        timing.cycle = DWT->CYCCNT;
        timing.irqCycles = b->irqCycles;
        timing.sequence = b->sequence;
        timing.txStartCycle = b->txStartCycle;
        timing.txCompleteCycle = b->txCompleteCycle;
        timing.txComplete = b->txComplete;
        __set_PRIMASK(primask);
    }
    return timing;
}
#endif // DEBUG

extern "C" void dxlDmaTxIrq2(void)
{
#ifdef DEBUG
    const uint32_t started = DWT->CYCCNT;
#endif // DEBUG
    txIrq(USART2);
#ifdef DEBUG
    buses[0].irqCycles = buses[0].irqCycles + (DWT->CYCCNT - started);
#endif // DEBUG
}
extern "C" void dxlDmaTxIrq3(void)
{
#ifdef DEBUG
    const uint32_t started = DWT->CYCCNT;
#endif // DEBUG
    txIrq(USART3);
#ifdef DEBUG
    buses[1].irqCycles = buses[1].irqCycles + (DWT->CYCCNT - started);
#endif // DEBUG
}
extern "C" void dxlDmaRxIrq2(void)
{
#ifdef DEBUG
    const uint32_t started = DWT->CYCCNT;
#endif // DEBUG
    rxIrq(USART2);
#ifdef DEBUG
    buses[0].irqCycles = buses[0].irqCycles + (DWT->CYCCNT - started);
#endif // DEBUG
}
extern "C" void dxlDmaRxIrq3(void)
{
#ifdef DEBUG
    const uint32_t started = DWT->CYCCNT;
#endif // DEBUG
    rxIrq(USART3);
#ifdef DEBUG
    buses[1].irqCycles = buses[1].irqCycles + (DWT->CYCCNT - started);
#endif // DEBUG
}
extern "C" void dxlDmaUsartIrq2(void)
{
#ifdef DEBUG
    const uint32_t started = DWT->CYCCNT;
#endif // DEBUG
    uartIrq(USART2);
#ifdef DEBUG
    buses[0].irqCycles = buses[0].irqCycles + (DWT->CYCCNT - started);
#endif // DEBUG
}
extern "C" void dxlDmaUsartIrq3(void)
{
#ifdef DEBUG
    const uint32_t started = DWT->CYCCNT;
#endif // DEBUG
    uartIrq(USART3);
#ifdef DEBUG
    buses[1].irqCycles = buses[1].irqCycles + (DWT->CYCCNT - started);
#endif // DEBUG
}
