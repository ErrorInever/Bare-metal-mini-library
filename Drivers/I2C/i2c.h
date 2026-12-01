#ifndef I2C_H
#define I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "stm32f446xx.h"
#include "bmml_res_i2c.h"
#include "bmml_status.h"
#include "bmml_dma_shared.h"

typedef struct i2c_t i2c_t;

/** @brief FSM position, updated from the event/error/DMA ISRs. */
typedef enum {
    I2C_IDLE,
    I2C_START,   /**< START/Sr requested, waiting for SB.                     */
    I2C_ADDR,    /**< Address sent, waiting for ADDR (slave ACK).             */
    I2C_TX,      /**< Sending data (IT: TXE/BTF, DMA: waiting for TC + BTF).  */
    I2C_RX,      /**< Receiving data (IT: RXNE/BTF, DMA: waiting for TC).     */
    I2C_STOP,    /**< Reserved.                                               */
    I2C_DONE,    /**< Last transaction finished successfully.                 */
    I2C_ERROR    /**< Last transaction failed, see status / hw_error.         */
} i2c_state_t;

/**
 * @enum i2c_mode_t
 * @brief Bus speed. CCR and TRISE are computed from PCLK1 at i2c_acquire() (CCR is rounded up, SCL never exceeds the nominal rate).
 */
typedef enum {
    I2C_SM_100KHZ,  /**< Sm, 100 kHz. Needs 2 MHz <= PCLK1 <= 50 MHz. */
    I2C_FM_400KHZ   /**< Fm, DUTY = 0 (Tlow/Thigh = 2). Needs PCLK1 >= 4 MHz. */
} i2c_mode_t;

/**
 * @brief One bus transaction.
 *
 * Supported combinations:
 *  - tx_len > 0, rx_len == 0 : write
 *  - tx_len == 0, rx_len > 0 : read
 *  - tx_len > 0, rx_len > 0  : write, repeated START, read. repeated_start MUST be true.
 *
 * Buffers must stay valid until the callback is called. Length limit is 65535 for DMA.
 * On NACK the WHOLE transaction is restarted from the beginning, up to max_retries times.
 */
typedef struct {
    uint16_t       addr;            /**< Raw 7-bit address (NOT pre-shifted). */
    const uint8_t *tx_buff;
    size_t         tx_len;
    uint8_t       *rx_buff;
    size_t         rx_len;
    bool           repeated_start;
    uint8_t        max_retries;
} i2c_transaction_t;

/** @brief How the data bytes of a transaction are moved (selected by the API function that started it). */
typedef enum {
    I2C_XFER_IT,    /**< Bytes are moved by the event ISR (TXE / RXNE / BTF). */
    I2C_XFER_DMA    /**< Bytes are moved by DMA1; the event ISR only handles the address and the end of each phase. */
} i2c_xfer_mode_t;

/** @brief Called from ISR context once per transaction. Check i2c->status / i2c->hw_error. */
typedef void (*i2c_callback_t)(i2c_t *i2c);

/**
 * @struct i2c_t
 * @brief Runtime handle of an I2C master, taken from the static pool by i2c_acquire().
 *
 * Fields are owned by the driver; user code should only read `state`, `status`, `hw_error` and `busy`.
 */
struct i2c_t {
    const i2c_res_t *res;       /**< Static resource descriptor of the instance. */
    dma_t dma_tx;               /**< TX DMA stream (valid when dma_tx_acquired). */
    dma_t dma_rx;               /**< RX DMA stream (valid when dma_rx_acquired). */
    bool dma_tx_acquired;       /**< TX stream is claimed (lazily, on the first DMA transfer with tx data). */
    bool dma_rx_acquired;       /**< RX stream is claimed (lazily, on the first DMA transfer with rx data). */

    volatile i2c_state_t   state;
    volatile bmml_status_t status;     /**< BMML_OK or BMML_ERROR / BMML_TIMEOUT after the callback. */
    volatile uint32_t      hw_error;   /**< I2C_SR1_xx bit(s) or DMA TEIF mask when status != OK.    */

    i2c_xfer_mode_t   xfer_mode;       /**< Mode of the active transaction. */
    i2c_transaction_t ctx;             /**< Private copy of the active transaction. */
    uint8_t  retry_cnt;                /**< NACK retries used so far (limit: ctx.max_retries). */
    size_t   tx_cnt;                   /**< Bytes already handed to DR (DMA: set to tx_len by the DMA TC ISR). */
    size_t   rx_cnt;                   /**< Bytes already stored in rx_buff. */
    bool     rx_phase;                 /**< true: current phase is a read. */
    volatile bool busy;                /**< A transaction is in progress; cleared before the callback runs. */
    i2c_callback_t callback;           /**< Driver-level completion callback, or NULL. */
};

/**
 * @brief Acquires an I2C instance and configures it as a bus master.
 *
 * Validates the mode and PCLK1, computes CR2.FREQ / CCR / TRISE (before the instance is claimed, so an error
 * leaks nothing), enables the clock, pulses SWRST, enables the event and error interrupts in the NVIC
 * (priority BMML_IRQ_PRIORITY) and sets PE. DMA streams are not claimed here: they are taken lazily by the
 * first DMA transfer.
 *
 * @note SCL / SDA pins must be configured by the caller (alternate function, open-drain, pull-up).
 *
 * @param[in]  reg  I2C1, I2C2 or I2C3.
 * @param[in]  mode I2C_SM_100KHZ or I2C_FM_400KHZ.
 * @param[in]  cb   Called from ISR context once per transaction (also on error). May be NULL.
 * @param[out] out  Receives the handle on success; set to NULL on any failure.
 * @return BMML_OK, BMML_INVALID_ARG (NULL / unknown instance / bad mode / PCLK1 out of range for the mode),
 *         BMML_BUSY (instance already taken).
 */
bmml_status_t i2c_acquire(I2C_TypeDef *reg, i2c_mode_t mode, i2c_callback_t cb, i2c_t **out);

/**
 * @brief Releases an I2C instance acquired with i2c_acquire().
 *
 * Disables the NVIC interrupts, the peripheral and its timing registers, stops and releases the DMA streams
 * that were claimed, disables the I2C clock in RCC and zeroes the handle. The handle must not be used afterwards.
 *
 * @param[in] i2c Handle to release.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, unknown or not taken),
 *         BMML_BUSY if a transaction is running (finish it or call i2c_abort() first).
 */
bmml_status_t i2c_release(i2c_t *i2c);

/** @brief Interrupt-driven transfer (write, read or write+read). */
bmml_status_t i2c_it_transmit(i2c_t *i2c, i2c_transaction_t *tr);
/** @brief DMA transfer (write or write+read). Also accepts read-only. */
bmml_status_t i2c_dma_transmit(i2c_t *i2c, i2c_transaction_t *tr);
/** @brief DMA read-only transfer: requires tx_len == 0 and rx_len > 0. */
bmml_status_t i2c_dma_receive(i2c_t *i2c, i2c_transaction_t *tr);

/**
 * @brief Abort the running transaction (for a hung bus / a slave that never answers).
 *
 * There is no built-in timeout: the application decides when a transaction took too long
 * (e.g. a basic-timer callback or a poll loop in main) and calls this function. It stops the DMA
 * streams, resets the I2C peripheral (BUSY/MSL, pending START/STOP and all flags are dropped, bus
 * speed is kept) and makes the handle usable again: i2c->busy == false, i2c->status == BMML_TIMEOUT.
 * The callback is NOT called for the aborted transaction. Safe to call from main or an ISR;
 * does nothing (BMML_OK) if no transaction is running.
 *
 * @note The software reset cannot release a line that a slave holds low. If SDA stays low after
 *       the abort, the application has to clock SCL (up to 9 pulses) on the pin before retrying.
 */
bmml_status_t i2c_abort(i2c_t *i2c);

/** @brief Disables the peripheral (clears CR1.PE); a software reset also needs PE = 0. */
static inline void i2c_reset_off(I2C_TypeDef *reg) { reg->CR1 &= ~I2C_CR1_PE; }
/** @brief Enables the peripheral (sets CR1.PE). */
static inline void i2c_enable(I2C_TypeDef *reg)    { reg->CR1 |= I2C_CR1_PE; }

#ifdef __cplusplus
}
#endif

#endif /* I2C_H */