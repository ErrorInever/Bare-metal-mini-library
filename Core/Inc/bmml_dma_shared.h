#ifndef BMML_DMA_SHARED_H
#define BMML_DMA_SHARED_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32f446xx.h"
#include "bmml_status.h"

/** Number of streams per DMA controller (DMA1 and DMA2 both have 8). */
#define DMA_STREAM_COUNT 8

/**
 * @brief Callback invoked from a DMA stream interrupt.
 *
 * Called in ISR context by the shared dispatcher (DMAx_StreamN_IRQHandler in bmml_dma_shared.c).
 * The dispatcher neither checks nor clears any DMA flag: the callback has to do it itself.
 *
 * @param[in] ctx Opaque pointer given to bmml_dma_acquire_stream() (normally the driver handle).
 */
typedef void (*dma_stream_cb_t)(void *ctx);

/**
 * @struct dma_res_t
 * @brief Static description of one DMA controller (DMA1 or DMA2).
 */
typedef struct {
    DMA_TypeDef *reg;               /**< Controller base address (DMA1 / DMA2). */
    volatile uint32_t *rcc_reg;     /**< RCC register that holds the clock enable bit (AHB1ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
} dma_res_t;

/**
 * @struct dma_t
 * @brief Runtime descriptor of one DMA stream owned by a driver (embedded in the driver handles).
 */
typedef struct {
    const dma_res_t *res;           /**< Controller the stream belongs to. */
    DMA_Stream_TypeDef *stream;     /**< Stream registers, as returned by bmml_dma_acquire_stream(). */
    uint8_t num_stream;             /**< Stream number 0..7. */
    uint32_t channel;               /**< Request channel (CHSEL value 0..7). */
} dma_t;

/** DMA controller table, indexed by dma_res_idx(). Order: DMA1, DMA2. */
static const dma_res_t dma_res[] = {
    {DMA1, &RCC->AHB1ENR,RCC_AHB1ENR_DMA1EN}, 
    {DMA2, &RCC->AHB1ENR,RCC_AHB1ENR_DMA2EN}, 
};

/**
 * @brief Finds the index of a DMA controller in dma_res[].
 *
 * @param[in] reg DMA1 or DMA2.
 * @return Index into dma_res[], or -1 if `reg` is not a known controller.
 */
static inline int dma_res_idx(const DMA_TypeDef *reg) {
    for (int i = 0; i < 2; i++) if (dma_res[i].reg == reg) return i;
    return -1;
}

/**
 * @brief Disables a DMA stream and waits until the hardware confirms it.
 *
 * Clears SxCR.EN and polls it for at most 10000 loop iterations, so it is bounded and safe to call
 * from an ISR. A stream must be disabled before PAR / M0AR / NDTR / CR are reprogrammed.
 *
 * @param[in] stream Stream registers.
 * @return BMML_OK when the stream is off, BMML_TIMEOUT if EN did not clear in time.
 */
static inline bmml_status_t dma_disable_stream(DMA_Stream_TypeDef *stream) {
    stream->CR &= ~DMA_SxCR_EN;
    uint32_t timeout = 10000;
    while(stream->CR & DMA_SxCR_EN)
        if(--timeout == 0) return BMML_TIMEOUT;
    return BMML_OK;
}

/**
 * @brief Clears all five interrupt flags (FE, DME, TE, HT, TC) of one stream.
 *
 * Writes LIFCR for streams 0..3 and HIFCR for streams 4..7.
 *
 * @param[in] dma    Controller (DMA1 / DMA2).
 * @param[in] stream Stream number 0..7.
 */
static inline void dma_clear_stream_flags(DMA_TypeDef *dma, uint8_t stream) {
    static const uint32_t flag_mask[4] = {
        DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0,
        DMA_LIFCR_CFEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTCIF1,
        DMA_LIFCR_CFEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTCIF2,
        DMA_LIFCR_CFEIF3 | DMA_LIFCR_CDMEIF3 | DMA_LIFCR_CTEIF3 | DMA_LIFCR_CHTIF3 | DMA_LIFCR_CTCIF3,
    };
    uint32_t mask = flag_mask[stream % 4];
    if(stream < 4) dma->LIFCR = mask;
    else dma->HIFCR = mask;
}

/**
 * @brief Derives the Transfer Error flag mask from the Transfer Complete flag mask of the same stream.
 *
 * TEIF sits two bit positions below TCIF in LISR/HISR, so the resource tables only store the TCIF mask.
 *
 * @param[in] tcif_mask DMA_LISR_TCIFx / DMA_HISR_TCIFx mask of the stream.
 * @return The matching DMA_LISR_TEIFx / DMA_HISR_TEIFx mask.
 */
static inline uint32_t dma_teif_mask(uint32_t tcif_mask) {
    return tcif_mask >> 2;
}

/**
 * @brief Tests one flag of a stream in LISR/HISR and optionally clears it.
 *
 * Picks LISR/LIFCR for streams 0..3 and HISR/HIFCR for streams 4..7 by `d->num_stream`.
 *
 * @param[in] d     Stream descriptor.
 * @param[in] mask  Flag mask (TCIF, HTIF or TEIF of this very stream).
 * @param[in] clear true: write the flag to xIFCR when it is set.
 * @return true if the flag was set.
 */
static inline bool dma_check_flag(dma_t *d, uint32_t mask, bool clear) {
    volatile uint32_t *isr  = (d->num_stream <= 3) ? &d->res->reg->LISR : &d->res->reg->HISR;
    volatile uint32_t *ifcr = (d->num_stream <= 3) ? &d->res->reg->LIFCR : &d->res->reg->HIFCR;
    if (*isr & mask) {
        if (clear) *ifcr = mask;
        return true;
    }
    return false;
}



/**
 * @brief Claims a DMA stream and registers its interrupt callback.
 *
 * Marks the stream as taken, stores `cb`/`ctx` for the shared IRQ handler and enables the stream IRQ in
 * the NVIC (priority BMML_IRQ_PRIORITY, pending bit cleared). The caller is responsible for enabling
 * the DMA clock in RCC and for programming the stream.
 *
 * @param[in]  dma        DMA1 or DMA2.
 * @param[in]  stream     Stream number 0..7.
 * @param[in]  cb         Callback run from the stream ISR. May be NULL (e.g. DAC: no DMA interrupts used).
 * @param[in]  ctx        Argument passed to `cb`.
 * @param[out] out_stream Receives the stream registers; set to NULL on any failure.
 * @return BMML_OK, BMML_INVALID_ARG (bad controller / stream number), BMML_BUSY (stream already taken).
 */
bmml_status_t bmml_dma_acquire_stream(DMA_TypeDef *dma, uint8_t stream, dma_stream_cb_t cb, void *ctx, DMA_Stream_TypeDef **out_stream);

/**
 * @brief Releases a DMA stream claimed with bmml_dma_acquire_stream().
 *
 * Disables the stream IRQ in the NVIC and forgets the callback. The stream itself is not stopped and
 * its flags are not cleared: do that (dma_disable_stream(), dma_clear_stream_flags()) before releasing.
 *
 * @param[in] dma    DMA1 or DMA2.
 * @param[in] stream Stream number 0..7.
 * @return BMML_OK, BMML_INVALID_ARG (bad controller / stream number, or the stream was not taken).
 */
bmml_status_t bmml_dma_release_stream(DMA_TypeDef *dma, uint8_t stream);


#ifdef __cplusplus
}
#endif

#endif /*BMML_DMA_SHARED_H*/