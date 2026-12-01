#ifndef ADC_H
#define ADC_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f446xx.h"
#include "bmml_status.h"
#include "bmml_dma_shared.h"
#include "bmml_res_adc.h"

/* Forward declaration of the main ADC handle structure */
struct adc_t;
typedef struct adc_t adc_t;


/**
 * @brief User-defined callback, called from the DMA ISR after every complete scan (adc->status == BMML_OK)
 *        or after a DMA transfer error (adc->status == BMML_ERROR, conversion has stopped).
 * @param[in] adc Pointer to the active ADC handle structure invoking the callback.
 */
typedef void (*adc_callback_t)(adc_t *adc);


/**
 * @enum adc_mode_t
 * @brief Defines the operational modes of the ADC peripheral.
 */
typedef enum {
    CONTINUOUS,   /**< Continuously converts configured channels in a loop indefinitely. */
    SCAN,         /**< Scans a sequence of multiple channels once per trigger. */
    TIME_TRIGGER  /**< Hardware timer events trigger the conversion sequence. */
} adc_mode_t;

/**
 * @struct adc_channel_config_t
 * @brief Individual hardware ADC channel configuration parameter mapping.
 */
typedef struct {
    uint8_t channel_number;                     /**< Hardware channel index (e.g., 0 for PA0, 1 for PA1). */
    uint8_t sampling_time;                      /**< Reserved, currently unused: the global sample_time argument of adc_dma_acquire() (0..7) applies to every channel. */
} adc_channel_config_t;


typedef struct adc_t {
    const adc_res_t *res;
    dma_t dma;
    adc_mode_t mode;
    adc_channel_config_t *adc_channels;         /**< Pointer to user-allocated array containing channel-specific settings. */
    uint8_t num_channels;                       /**< Number of active channels defined in the array (Maximum: 6). */
    adc_callback_t callback;
    volatile bmml_status_t status;              /**< BMML_OK, or BMML_ERROR after a DMA transfer error (the stream is then stopped: release and acquire again). Check it in the callback. */
    uint16_t *data_buffer;      /**< Destination buffer (RAM), at least num_channels elements. DMA runs circular over exactly num_channels samples: data_buffer[i] = channel adc_channels[i]; the callback fires after every complete scan. Must outlive the handle. */
} adc_t;



/**
 * @brief Acquires an ADC and arms scan acquisition into a RAM buffer through DMA.
 *
 * Claims the DMA2 stream bound to this ADC (callback adc_dma_isr), enables the ADC and DMA clocks and
 * programs the DMA (circular, peripheral -> memory, 16 bit, NDTR = num_channels), the conversion
 * sequence (SQR1 / SQR3), the sample time (SMPR1 / SMPR2) and ADC->CCR.ADCPRE (common to all ADCs).
 * Then sets ADON and enables the DMA stream. Conversions do NOT start until adc_start().
 *
 * @pre `dma` must be DMA2 and `stream` the stream bound to `reg` in the resource table
 *      (ADC1: Stream4, ADC2: Stream2, ADC3: Stream1).
 * @note The ADC pins must be configured as GPIO_MODE_ANALOG by the caller.
 *
 * @param[in]  reg          ADC1, ADC2 or ADC3.
 * @param[in]  dma          DMA2.
 * @param[in]  stream       DMA2 stream bound to this ADC.
 * @param[in]  mode         CONTINUOUS or SCAN. TIME_TRIGGER is not implemented and is rejected.
 * @param[in]  channels     User-allocated array of `num_channels` entries; must outlive the handle.
 * @param[in]  num_channels Number of channels in the sequence (1..6).
 * @param[out] data_buffer  Destination for the samples, at least `num_channels` elements; data_buffer[i] is channel channels[i].
 *                          Must outlive the handle.
 * @param[in]  sample_time  SMPx code 0..7, applied to every channel.
 * @param[in]  cb           Called from the DMA ISR after every complete scan or after a DMA error. May be NULL.
 * @param[out] out          Receives the handle on success; set to NULL on any failure.
 * @return BMML_OK, BMML_INVALID_ARG (bad pointer / channel / count / sample_time / mode, wrong dma or stream),
 *         BMML_BUSY (ADC or DMA stream already taken).
 */
bmml_status_t adc_dma_acquire(ADC_TypeDef *reg, DMA_TypeDef *dma, uint8_t stream, adc_mode_t mode, adc_channel_config_t *channels, 
    uint8_t num_channels, uint16_t *data_buffer, uint8_t sample_time, adc_callback_t cb, adc_t **out);

/**
 * @brief Starts conversion by software (CR2.SWSTART).
 *
 * In SCAN mode one pass of the sequence is converted per call. In CONTINUOUS mode the ADC then keeps
 * scanning until adc_dma_release().
 *
 * @pre `adc` is a valid handle from adc_dma_acquire().
 * @note Does nothing for TIME_TRIGGER (not implemented).
 *
 * @param[in] adc Handle to start.
 */
static inline void adc_start(adc_t *adc) {
    if(adc->mode == CONTINUOUS || adc->mode == SCAN)
        adc->res->reg->CR2 |= ADC_CR2_SWSTART;
    // TODO: TIME_TRIGGER
}

/**
 * @brief Releases an ADC acquired with adc_dma_acquire().
 *
 * Switches the ADC off (CR1 / CR2 cleared), stops and releases the DMA stream, clears its flags and
 * zeroes the handle. The ADC clock stays enabled. The handle must not be used afterwards.
 *
 * @param[in] adc Handle to release.
 * @return BMML_OK, BMML_INVALID_ARG (NULL, unknown or not taken),
 *         BMML_TIMEOUT if the DMA stream did not stop (the handle then stays taken).
 */
bmml_status_t adc_dma_release(adc_t *adc);


#ifdef __cplusplus
}
#endif

#endif /*ADC_H*/