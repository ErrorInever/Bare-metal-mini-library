#ifndef BMML_RES_DAC_H
#define BMML_RES_DAC_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f446xx.h"


/** Number of DAC instances described in dac_res[]. */
#define DAC_RES_COUNT 1

/**
 * @struct dac_res_t
 * @brief Static resource descriptor of the DAC peripheral.
 * @note The DMA stream / channel of the DAC are fixed in dac.c (DMA1 Stream5, channel 7), not here.
 */
typedef struct {
    DAC_TypeDef *reg;               /**< DAC base address. */
    volatile uint32_t *rcc_reg;     /**< RCC register with the clock enable bit (APB1ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
} dac_res_t;

/** DAC resource table, indexed by dac_res_idx(). */
static const dac_res_t dac_res[] = {
    {DAC1, &RCC->APB1ENR, RCC_APB1ENR_DACEN}
};

/**
 * @brief Finds the index of a DAC instance in dac_res[].
 *
 * @param[in] reg DAC1.
 * @return Index into dac_res[], or -1 if `reg` is unknown.
 */
static inline int dac_res_idx(const DAC_TypeDef *reg) {
    for(int i = 0; i < (int)DAC_RES_COUNT; i++) {
        if(dac_res[i].reg == reg) return i;
    }
    return -1;
}

#ifdef __cplusplus
}
#endif


#endif /* BMML_RES_DAC_H */