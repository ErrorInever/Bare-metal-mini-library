#ifndef BMML_RES_ADC_H
#define BMML_RES_ADC_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f446xx.h"

/** Number of ADC instances described in adc_res[]. */
#define ADC_RES_COUNT 3

/**
 * @struct adc_res_t
 * @brief Static resource descriptor of one ADC instance (always served by DMA2).
 */
typedef struct {
    ADC_TypeDef *reg;               /**< ADC base address. */
    volatile uint32_t *rcc_reg;     /**< RCC register with the clock enable bit (APB2ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
    uint32_t dma_channel;           /**< DMA2 request channel (CHSEL): 0 / 1 / 2 for ADC1 / ADC2 / ADC3. */
    uint8_t dma_stream;             /**< DMA2 stream: ADC1 -> 4, ADC2 -> 2, ADC3 -> 1. */
    uint32_t tcif_mask;             /**< Transfer Complete flag mask of dma_stream in LISR/HISR. */
} adc_res_t;

/** ADC resource table, indexed by adc_res_idx(). */
static const adc_res_t adc_res[] = {
    {ADC1, &RCC->APB2ENR, RCC_APB2ENR_ADC1EN, 0, 4, DMA_HISR_TCIF4},
    {ADC2, &RCC->APB2ENR, RCC_APB2ENR_ADC2EN, 1, 2, DMA_LISR_TCIF2},
    {ADC3, &RCC->APB2ENR, RCC_APB2ENR_ADC3EN, 2, 1, DMA_LISR_TCIF1},
};

/**
 * @brief Finds the index of an ADC instance in adc_res[].
 *
 * @param[in] reg ADC1, ADC2 or ADC3.
 * @return Index into adc_res[], or -1 if `reg` is unknown.
 */
static inline int adc_res_idx(const ADC_TypeDef *reg) {
    for(int i = 0; i < (int)ADC_RES_COUNT; i++) {
        if(adc_res[i].reg == reg) return i;
    }
    return -1;
}


#ifdef __cplusplus
}
#endif

#endif /*BMML_RES_ADC_H*/