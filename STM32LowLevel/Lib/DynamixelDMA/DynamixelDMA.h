/**
 * @file DynamixelDMA.h
 * @brief Interrupt-driven half-duplex Dynamixel DMA transport for USART2/3.
 *
 * Public functions retain C linkage for CubeMX-generated interrupt handlers.
 */

#ifndef DYNAMIXEL_DMA_H
#define DYNAMIXEL_DMA_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32g4xx.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define DXL_DMA_MAX_PACKET 256U ///< Maximum encoded TX packet size in bytes.
#define DXL_DMA_MAX_FRAME 128U  ///< Maximum raw status frame size in bytes.
#define DXL_DMA_MAX_REPLIES 8U  ///< Maximum distinct status replies per request.

    /** @brief State of one USART's DMA-backed request/response transaction. */
    typedef enum
    {
        DxlDmaIdle,
        DxlDmaSending,
        DxlDmaReceiving,
        DxlDmaComplete,
        DxlDmaError
    } DxlDmaState;

    /**
     * @brief Start an exclusive, interrupt-driven transaction.
     * @param uart USART2 or USART3.
     * @param packet Dynamixel instruction packet. Copied to an owned DMA buffer.
     * @param length Packet length, 10..DXL_DMA_MAX_PACKET bytes.
     * @param replies Expected response frames (0..DXL_DMA_MAX_REPLIES).
     * @param timeoutMs Total transaction timeout including all response frames.
     * @return True when the bus was idle and the transaction was accepted.
     * @note Call dxlDmaService() from foreground code to process received frames.
     *       The bus remains owned until the last response is consumed or cancelled.
     */
    bool dxlDmaStart(USART_TypeDef* uart, const uint8_t* packet, uint16_t length, uint8_t replies, uint32_t timeoutMs);

    /**
     * @brief Advance RX framing and check timeouts without blocking.
     * @param uart USART2 or USART3.
     * @return The current transaction state.
     * @note Processes only data already received by DMA; may be called every loop.
     */
    DxlDmaState dxlDmaService(USART_TypeDef* uart);

    /**
     * @brief Retrieve one completed raw Dynamixel response frame.
     * @param uart USART2 or USART3.
     * @param[out] frame Destination with at least DXL_DMA_MAX_FRAME bytes.
     * @param[out] length Number of bytes copied.
     * @return True when a frame was available.
     * @note Responses are returned in arrival order after ID and CRC validation.
     */
    bool dxlDmaReadFrame(USART_TypeDef* uart, uint8_t* frame, uint16_t* length);

    /**
     * @brief Stop the transaction, clear errors and return the transceiver to RX.
     * @param uart USART2 or USART3.
     * @note Also releases response ownership after a timeout or malformed packet.
     */
    void dxlDmaCancel(USART_TypeDef* uart);

#ifdef DEBUG
    /** @brief Coherent debug-only timing snapshot for one USART. */
    typedef struct
    {
        uint32_t cycle;           ///< DWT cycle count at snapshot.
        uint32_t irqCycles;       ///< Cumulative Dynamixel IRQ handler cycles (wraps naturally).
        uint32_t sequence;        ///< Incremented on each accepted hardware transaction.
        uint32_t txStartCycle;    ///< Cycle immediately before enabling the USART TX DMA request.
        uint32_t txCompleteCycle; ///< Cycle when the USART TC interrupt is observed.
        bool txComplete;          ///< A wire-level completion was observed for this sequence.
    } DxlDmaTiming;

    /**
     * @brief Read the timing counters atomically with respect to the DMA/USART IRQs.
     * @param uart USART2 or USART3.
     * @return Snapshot of the selected bus; zero-initialized for an unsupported USART.
     * @note Debug only. The caller must enable DWT CYCCNT before taking measurements.
     */
    DxlDmaTiming dxlDmaTiming(USART_TypeDef* uart);
#endif // DEBUG

    /** @brief Handle DMA1 CH1 TX completion/error for USART2. */
    void dxlDmaTxIrq2(void);

    /** @brief Handle DMA1 CH3 TX completion/error for USART3. */
    void dxlDmaTxIrq3(void);

    /** @brief Handle DMA1 CH2 RX half-transfer/wrap/error for USART2. */
    void dxlDmaRxIrq2(void);

    /** @brief Handle DMA1 CH4 RX half-transfer/wrap/error for USART3. */
    void dxlDmaRxIrq3(void);

    /** @brief Handle USART2 TC, IDLE and receive-error interrupts. */
    void dxlDmaUsartIrq2(void);

    /** @brief Handle USART3 TC, IDLE and receive-error interrupts. */
    void dxlDmaUsartIrq3(void);

#ifdef __cplusplus
}
#endif
#endif // DYNAMIXEL_DMA_H
