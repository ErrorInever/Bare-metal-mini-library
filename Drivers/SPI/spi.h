#ifndef BMML_SPI_H
#define BMML_SPI_H


#include "stm32f446xx.h"
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "bmml_dma_shared.h"
#include "bmml_res_spi.h"
#include "bmml_status.h"


/* Forward declarations */
struct spi_t;
struct spi_transaction_t;

typedef struct spi_t spi_t;
typedef struct spi_transaction_t spi_transaction_t;


/**
 * @enum spi_baudrate_t
 * @brief SPI Clock Prescaler options mapping directly to the CR1->BR configuration bits.
 * @note F_sck = F_pclk / Divider.
 */
typedef enum {
    SPI_BAUDRATE_DIV2   = 0, /**< PCLK divided by 2 */
    SPI_BAUDRATE_DIV4   = 1, /**< PCLK divided by 4 */
    SPI_BAUDRATE_DIV8   = 2, /**< PCLK divided by 8 */
    SPI_BAUDRATE_DIV16  = 3, /**< PCLK divided by 16 */
    SPI_BAUDRATE_DIV32  = 4, /**< PCLK divided by 32 */
    SPI_BAUDRATE_DIV64  = 5, /**< PCLK divided by 64 */
    SPI_BAUDRATE_DIV128 = 6, /**< PCLK divided by 128 */
    SPI_BAUDRATE_DIV256 = 7  /**< PCLK divided by 256 */
} spi_baudrate_t;

/**
 * @brief Asynchronous completion callback type definition.
 * * @param spi Pointer to the SPI handle managing the operation.
 */
typedef void (*spi_callback_t)(spi_t *spi);

/**
 * @struct spi_transaction_t
 * @brief Defines a data package configuration to be transmitted or received over the SPI bus.
 */
typedef struct spi_transaction_t {
    const uint8_t *tx_buff;  /**< Pointer to transmit buffer. Set to NULL for Rx-only mode. */
    uint16_t tx_len;        /**< Size of transmit data in bytes. */
    uint8_t *rx_buff;        /**< Pointer to receive buffer. Set to NULL for Tx-only mode. */
    uint16_t rx_len;        /**< Size of expected receive data in bytes. */
    spi_callback_t callback;/**< Optional completion callback invoked inside the ISR context. */
} spi_transaction_t;

/**
 * @struct spi_t
 * @brief Runtime handle of an SPI master, taken from the static pool by spi_acquire().
 *
 * Fields are owned by the driver; user code should only read `status`, `hw_error` and `busy`.
 */
typedef struct spi_t {
    const spi_res_t *res;                /**< Static resource descriptor of the instance. */
    dma_t dma_tx;                        /**< DMA stream for TX */
    dma_t dma_rx;                        /**< DMA stream for RX */
    bool dma_tx_acquired;                /**< TX stream is claimed (lazily, on the first DMA transfer). */
    bool dma_rx_acquired;                /**< RX stream is claimed (lazily, on the first DMA transfer). */
    volatile bmml_status_t status;       /**< Result of the last transfer: BMML_OK or BMML_ERROR. */
    volatile uint32_t hw_error;          /**< SR error bits (OVR / MODF) or the DMA TEIF mask when status != BMML_OK. */

    /* IRQ Context tracking variables */
    volatile uint8_t *p_tx_ptr;                /**< Internal tracking pointer for shifting Tx bytes. */
    volatile uint8_t *p_rx_ptr;                /**< Internal tracking pointer for storing Rx bytes. */
    volatile uint16_t tx_cnt;                  /**< Amount of remaining bytes to load into DR. */
    volatile uint16_t rx_cnt;                  /**< Amount of remaining bytes to read from DR. */

    volatile spi_transaction_t ctx;            /**< Private copy of the active transaction (the buffers it points to are not copied). */
    volatile spi_transaction_t *current_ctx;   /**< Currently not used. */
    volatile bool tx_phase_done;               /**< DMA mode: the TX stream has completed. */
    volatile bool rx_phase_done;               /**< DMA mode: the RX stream has completed. */
    volatile bool busy;                        /**< A transfer is in progress; written by the ISR, polled by user code. */
    bool xfer_dma;                             /**<true: current transfer is DMA, the IRQ handler only handles errors */
    spi_callback_t callback;                   /**< Driver-level completion callback, used when the transaction has none. */

} spi_t;

/**
 * @brief Acquires an SPI instance and configures it as a master.
 *
 * Fixed configuration: mode 0 (CPOL = 0, CPHA = 0), 8-bit frames, MSB first, full-duplex, software NSS
 * (SSM = 1, SSI = 1). The chip-select line is NOT handled by the driver: drive it with GPIO (release it from
 * the completion callback or after `busy` drops). Enables the clock and the SPI interrupt (priority
 * BMML_IRQ_PRIORITY). DMA streams are taken lazily by the first DMA transfer.
 *
 * @note SCK / MISO / MOSI pins must be configured by the caller (alternate function).
 *
 * @param[in]  reg SPI1..SPI4.
 * @param[in]  br  Clock divider; SCK = PCLK / divider (SPI1, SPI4 on APB2, SPI2, SPI3 on APB1).
 * @param[in]  cb  Default completion callback (ISR context), used for transactions without their own. May be NULL.
 * @param[out] out Receives the handle on success; set to NULL on any failure.
 * @return BMML_OK, BMML_INVALID_ARG (NULL / unknown instance / bad divider), BMML_BUSY (instance already taken).
 */
bmml_status_t spi_acquire(SPI_TypeDef *reg, spi_baudrate_t br, spi_callback_t cb, spi_t **out);

/**
 * @brief Releases an SPI instance acquired with spi_acquire().
 *
 * Disables the peripheral and its interrupt, stops and releases the DMA streams that were claimed and zeroes
 * the handle. The SPI clock stays enabled. The handle must not be used afterwards.
 *
 * @param[in] spi Handle to release.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, unknown or not taken), BMML_BUSY (transfer running),
 *         BMML_TIMEOUT if a DMA stream did not stop (the handle then stays taken, partly torn down).
 */
bmml_status_t spi_release(spi_t *spi);

/**
 * @brief Starts an interrupt-driven transfer (TXE / RXNE).
 *
 * The direction follows the buffers: both set -> full duplex (lengths must be equal), only tx_buff -> TX only
 * (received bytes are discarded), only rx_buff -> RX only (0xFF is clocked out). Returns immediately; the result
 * is reported through the callback (ISR context) and by `busy` returning to false.
 *
 * @note `tr` is copied, but the buffers it points to must stay valid until completion. The transaction callback,
 *       if set, replaces the driver-level one. Maximum length is 65535 bytes.
 *
 * @param[in] spi Handle from spi_acquire().
 * @param[in] tr  Transaction description.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, no buffers, zero length, length mismatch in full duplex),
 *         BMML_BUSY (a transfer is in progress).
 */
bmml_status_t spi_it_transmit(spi_t *spi, spi_transaction_t *tr);

/**
 * @brief Starts a DMA transfer.
 *
 * Same buffer rules as spi_it_transmit(). Both the TX and the RX DMA streams are always used (the missing side
 * runs on a static dummy byte without address increment), so both streams must be free. They are claimed on the
 * first call and kept until spi_release(). Completion is reported once both streams have finished and the bus is idle.
 *
 * @param[in] spi Handle from spi_acquire().
 * @param[in] tr  Transaction description.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, no buffers, zero length, length mismatch in full duplex),
 *         BMML_BUSY (transfer in progress, or a DMA stream is taken by another driver),
 *         BMML_TIMEOUT (a stream did not stop before reprogramming).
 */
bmml_status_t spi_dma_transmit(spi_t *spi, spi_transaction_t *tr);

/** @brief Clears CR1 completely: disables the SPI (SPE = 0) and resets the configuration bits. */
static inline void spi_reset(SPI_TypeDef *reg) {
    reg->CR1 = 0U;
}

/** @brief Enables the peripheral (sets CR1.SPE). */
static inline void spi_enable(SPI_TypeDef *reg) {
    reg->CR1 |= SPI_CR1_SPE;
}

/** @brief Disables the TXE, RXNE and error interrupt sources (clears TXEIE, RXNEIE, ERRIE in CR2). */
static inline void spi_reset_flags(SPI_TypeDef *reg) {
    reg->CR2 &= ~(SPI_CR2_TXEIE | SPI_CR2_RXNEIE | SPI_CR2_ERRIE);
}


#ifdef __cplusplus
}
#endif

#endif /*BMML_SPI_H*/