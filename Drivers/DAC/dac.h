#ifndef DAC_H
#define DAC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32f446xx.h"
#include "bmml_res_dac.h"
#include "bmml_status.h"
#include "bmml_dma_shared.h"
#include "timer.h"

/**
 * @struct dac_t
 * @brief Runtime handle of DAC1 channel 1 driven by TIM6 and DMA1 Stream5.
 */
typedef struct {
    const dac_res_t *res;       /**< Static resource descriptor of the DAC. */
    dma_t dma;                  /**< DMA1 Stream5 (channel 7) used for the transfers. */
    timer_basic_t *timer;       /**< TIM6 handle (trigger mode) that paces the samples. */
    uint16_t *wave_buffer;      /**< 12-bit right-aligned samples (0..4095). Must outlive the DAC handle. */
    uint16_t num_points;        /**< Number of samples in wave_buffer (DMA NDTR, 1..65535). */
    uint32_t sample_rate_hz;    /**< Requested TIM6 update frequency, i.e. the sample rate. */
    bool running;               /**< true between dac_start() and dac_stop(). */
} dac_t;

/**
 * @brief Channel 1 of DAC1 driven by TIM6 TRGO through DMA1 Stream5 (circular).
 * Output pin PA4 must be configured as GPIO_MODE_ANALOG by the caller.
 * Output signal frequency = sample_rate_hz / num_points.
 * Generation does not start until dac_start().
 */
bmml_status_t dac_dma_acquire(DAC_TypeDef *reg, DMA_TypeDef *dma, uint8_t stream,
                              uint16_t *wave_buffer, uint16_t num_points,
                              uint32_t sample_rate_hz, dac_t **out);

/**
 * @brief Stops the generation and releases DAC1, DMA1 Stream5 and TIM6.
 *
 * Stops the trigger and the stream, clears EN1 / DMAEN1 / TEN1, releases the DMA stream, clears TIM6 MMS,
 * releases TIM6 and zeroes the handle. The handle must not be used afterwards.
 *
 * @param[in] dac Handle to release.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, unknown or not taken),
 *         BMML_TIMEOUT if the DMA stream did not stop (the handle then stays taken).
 */
bmml_status_t dac_dma_release(dac_t *dac);

/**
 * @brief Starts the waveform generation.
 *
 * Reloads PAR / M0AR / NDTR (the buffer is replayed from its first sample), clears a pending DMA underrun,
 * enables the DMA stream and only then starts TIM6, so the first trigger already finds the stream armed.
 * Does nothing if the generation is already running.
 *
 * @param[in] dac Handle from dac_dma_acquire().
 * @return BMML_OK, BMML_INVALID_ARG (NULL or invalid handle), BMML_TIMEOUT (DMA stream did not stop).
 */
bmml_status_t dac_start(dac_t *dac);

/**
 * @brief Stops the waveform generation.
 *
 * Stops TIM6 first (no more triggers), then the DMA stream. The next dac_start() starts from the first
 * sample again. Does nothing if the generation is not running.
 *
 * @param[in] dac Handle from dac_dma_acquire().
 * @return BMML_OK, BMML_INVALID_ARG (NULL or invalid handle), BMML_TIMEOUT (DMA stream did not stop).
 */
bmml_status_t dac_stop(dac_t *dac);

/**
 * @brief Changes the sample rate on the fly.
 *
 * Recomputes TIM6 PSC/ARR; the new values are applied at the next update event (no glitch pulse).
 * The actual rate may differ slightly from the requested one because of integer division.
 *
 * @param[in] dac            Handle from dac_dma_acquire().
 * @param[in] sample_rate_hz New sample rate in Hz.
 * @return BMML_OK, BMML_INVALID_ARG (NULL handle, or a frequency TIM6 cannot reach).
 */
bmml_status_t dac_set_sample_rate(dac_t *dac, uint32_t sample_rate_hz);

#ifdef __cplusplus
}
#endif

#endif /* DAC_H */