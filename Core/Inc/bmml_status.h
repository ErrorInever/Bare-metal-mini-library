#ifndef BMML_STATUS_H
#define BMML_STATUS_H

/**
 * @enum bmml_status_t
 * @brief Unified return / status code used by every BMML driver.
 */
typedef enum {
    BMML_OK,            /**< Operation succeeded. */
    BMML_BUSY,          /**< Peripheral, DMA stream or handle is already taken, or a transfer is in progress. */
    BMML_TIMEOUT,       /**< A bounded wait expired (e.g. a DMA stream did not stop) or a transaction was aborted. */
    BMML_ERROR,         /**< Hardware error (bus / line / DMA error) or a truncated result; see the handle's hw_error. */
    BMML_INVALID_ARG    /**< NULL pointer, value out of range, or an unsupported combination of arguments. */
} bmml_status_t;

#endif
