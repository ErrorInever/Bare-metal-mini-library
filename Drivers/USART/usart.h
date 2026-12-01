#ifndef USART_H
#define USART_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32f446xx.h"
#include "bmml_res_usart.h"
#include "bmml_dma_shared.h"
#include "bmml_status.h"
#include "bmml_ring_buffer.h"

struct usart_t;
typedef struct usart_t usart_t;

typedef enum {
    USART_EVENT_RX,        /**< New data is available in rx_buffer (read it with usart_read). */
    USART_EVENT_TX_DONE,   /**< The last byte has left the shift register. */
    USART_EVENT_ERROR      /**< Line error (ORE/NE/FE/PE) or DMA error, see usart->hw_error. */
} usart_event_t;

/**
 * @brief Event callback, executed in ISR context.
 *
 * @param[in] usart Handle that raised the event.
 * @param[in] event What happened; for USART_EVENT_ERROR see usart->hw_error / usart->status.
 */
typedef void (*usart_callback_t)(usart_t *usart, usart_event_t event);

/**
 * @struct usart_t
 * @brief Runtime handle of a USART/UART, taken from the static pool by usart_acquire().
 *
 * Fields are owned by the driver; user code should only read `status`, `hw_error`, `busy` and the RX buffer
 * (through usart_read() / usart_available()).
 */
typedef struct usart_t {
    const usart_res_t *res;        /**< Static resource descriptor of the instance. */
    dma_t dma_tx;                  /**< TX DMA stream (valid when dma_tx_acquired). */
    dma_t dma_rx;                  /**< RX DMA stream (valid when dma_rx_acquired). */
    bool dma_tx_acquired;          /**< TX stream is claimed (lazily, on the first usart_dma_transmit). */
    bool dma_rx_acquired;          /**< RX stream is claimed (lazily, on the first usart_dma_start_rx). */
    volatile bmml_status_t status; /**< BMML_OK, or BMML_ERROR after a DMA transmit error. */
    volatile uint32_t hw_error;    /**< SR error bits (ORE / NE / FE / PE) or the DMA TEIF mask of the last error. */

    RingBuffer_t *tx_buffer;       /**< IT transmit queue (ISR is the consumer). */
    RingBuffer_t *rx_buffer;       /**< Received bytes, filled by the IT or DMA path. */

    uint8_t *dma_rx_buf;           /**< User buffer the RX DMA writes into (circular). */
    uint16_t dma_rx_len;           /**< Size of dma_rx_buf in bytes (the NDTR reload value). */
    uint16_t dma_rx_tail;          /**< Index of the next byte not yet moved to rx_buffer. */
    volatile bool dma_rx_active;

    volatile bool busy;            /**< A transmission is in progress (IT or DMA). */
    usart_callback_t callback;     /**< Event callback, or NULL. */
} usart_t;

/**
 * @brief Acquires a USART/UART and starts it in 8N1 mode with interrupt-driven reception.
 *
 * Validates the baud rate against the bus clock (before the instance is claimed), initializes the RX and TX ring
 * buffers, enables the clock, programs BRR (oversampling by 16), enables TE, RE, RXNEIE and IDLEIE, enables the
 * interrupt in the NVIC (priority BMML_IRQ_PRIORITY) and sets UE. DMA streams are taken lazily by the first
 * DMA call. Received bytes are available through usart_read() / usart_available().
 *
 * @note TX / RX pins must be configured by the caller (alternate function). The baud rate is computed from the
 *       bus clock at this moment and is not updated if the clock tree changes later.
 *
 * @param[in]  reg USART1..USART3, UART4, UART5 or USART6.
 * @param[in]  br  Baud rate in bit/s.
 * @param[in]  cb  Event callback (ISR context). May be NULL.
 * @param[out] out Receives the handle on success; set to NULL on any failure.
 * @return BMML_OK, BMML_INVALID_ARG (NULL / unknown instance / zero baud / baud not reachable from the bus clock),
 *         BMML_BUSY (instance already taken).
 */
bmml_status_t usart_acquire(USART_TypeDef *reg, uint32_t br, usart_callback_t cb, usart_t **out);

/**
 * @brief Releases a USART/UART acquired with usart_acquire().
 *
 * Disables the interrupt and the peripheral, stops and releases the DMA streams that were claimed, disables the
 * peripheral clock in RCC and zeroes the handle. Unread received data is lost. The handle must not be used afterwards.
 *
 * @param[in] usart Handle to release.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, unknown or not taken),
 *         BMML_BUSY while a transmission is in progress (wait for USART_EVENT_TX_DONE).
 */
bmml_status_t usart_release(usart_t *usart);

/** Queue a zero-terminated string. All-or-nothing: BMML_BUSY if it does not fit or a DMA TX is running. */
bmml_status_t usart_it_transmit(usart_t *usart, const char *data);
/** DMA transmit. `data` must stay valid until USART_EVENT_TX_DONE. */
bmml_status_t usart_dma_transmit(usart_t *usart, const char *data, uint16_t size);

/** Start circular DMA reception. `buf` must be static/global. Data is moved to rx_buffer on
 *  half/full buffer and on IDLE line. */
bmml_status_t usart_dma_start_rx(usart_t *usart, uint8_t *buf, uint16_t buf_len);
/**
 * @brief Stops DMA reception and returns to interrupt-driven reception.
 *
 * Disables DMAR and the stream, moves the bytes received so far into rx_buffer, clears the flags and re-enables
 * RXNEIE. Does nothing (BMML_OK) if DMA reception is not active.
 *
 * @param[in] usart Handle from usart_acquire().
 * @return BMML_OK, BMML_INVALID_ARG (NULL or invalid handle).
 */
bmml_status_t usart_dma_stop_rx(usart_t *usart);

/** Copy up to `max` received bytes out of rx_buffer. Returns the number of bytes copied. */
size_t usart_read(usart_t *usart, uint8_t *dst, size_t max);

/**
 * @brief Returns the number of received bytes waiting in rx_buffer.
 *
 * @param[in] usart Handle from usart_acquire().
 * @return Number of bytes that usart_read() can return right now.
 */
static inline size_t usart_available(const usart_t *usart) {
    return ring_buffer_count(usart->rx_buffer);
}

/**
 * @brief printf-style formatted transmit through the interrupt-driven TX queue.
 *
 * Formats into a local buffer of USART_PRINTF_BUF_SIZE bytes (default 96, taken from the stack) and queues the
 * result like usart_it_transmit(); the data is copied, so the arguments need not outlive the call.
 *
 * @note Floating-point conversions need printf float support in the C library (not enabled with plain nano.specs).
 *
 * @param[in] usart  Handle from usart_acquire().
 * @param[in] format printf format string.
 * @return BMML_OK, BMML_INVALID_ARG (NULL), BMML_BUSY (not enough room in the TX queue, or a DMA transmit is running),
 *         BMML_ERROR if formatting failed, or if the text did not fit the local buffer
 *         (the truncated text is still sent).
 */
bmml_status_t usart_printf(usart_t *usart, const char *format, ...)__attribute__((format(printf, 2, 3)));

/**
 * @brief Inline utility mapping an immediate 8-bit read directly off the hardware data register bus structure.
 * * @param[in] instance Direct pointer targeting a valid hardware USART memory map interface register group.
 * @return Extracted raw character code byte from the lower bits of the Data Register (DR).
 */
static inline uint8_t usart_receive_byte(const USART_TypeDef *reg) {
    return reg->DR & 0xFF;
}

/** @brief Enables the USART (sets CR1.UE). */
static inline void usart_enable(USART_TypeDef *reg) {
    reg->CR1 |= USART_CR1_UE;
}

/** @brief Disables the USART (clears CR1.UE). */
static inline void usart_disable(USART_TypeDef *reg) {
    reg->CR1 &= ~USART_CR1_UE;
}

#ifdef __cplusplus
}
#endif

#endif /*USART_H*/