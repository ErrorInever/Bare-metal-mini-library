#ifndef BMML_I2C_H
#define BMML_I2C_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f446xx.h"

/** Number of I2C instances described in i2c_res[]. */
#define I2C_RES_COUNT 3

/**
 * @struct i2c_res_t
 * @brief Static resource descriptor of one I2C instance (always served by DMA1).
 */
typedef struct {
    I2C_TypeDef *reg;               /**< I2C base address. */
    volatile uint32_t *rcc_reg;     /**< RCC register with the clock enable bit (APB1ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
    IRQn_Type irqn_ev;              /**< Event interrupt (SB, ADDR, TXE, RXNE, BTF). */
    IRQn_Type irqn_er;              /**< Error interrupt (BERR, ARLO, AF, OVR, ...). */
    uint8_t  dma_tx_stream;         /**< DMA1 stream for TX. */
    uint32_t dma_tx_channel;        /**< DMA1 request channel (CHSEL) for TX. */
    uint8_t  dma_rx_stream;         /**< DMA1 stream for RX. */
    uint32_t dma_rx_channel;        /**< DMA1 request channel (CHSEL) for RX. */
    uint32_t tx_tcif_mask;          /**< Transfer Complete flag mask of the TX stream in LISR/HISR. */
    uint32_t rx_tcif_mask;          /**< Transfer Complete flag mask of the RX stream in LISR/HISR. */
} i2c_res_t;

/** I2C resource table, indexed by i2c_res_idx(). */
static const i2c_res_t i2c_res[] = {
    {I2C1, &RCC->APB1ENR, RCC_APB1ENR_I2C1EN, I2C1_EV_IRQn, I2C1_ER_IRQn, 6, 1, 0, 1, DMA_HISR_TCIF6, DMA_LISR_TCIF0},
    {I2C2, &RCC->APB1ENR, RCC_APB1ENR_I2C2EN, I2C2_EV_IRQn, I2C2_ER_IRQn, 7, 7, 2, 7, DMA_HISR_TCIF7, DMA_LISR_TCIF2},
    {I2C3, &RCC->APB1ENR, RCC_APB1ENR_I2C3EN, I2C3_EV_IRQn, I2C3_ER_IRQn, 4, 3, 2, 3, DMA_HISR_TCIF4, DMA_LISR_TCIF2},
};

/**
 * @brief Finds the index of an I2C instance in i2c_res[].
 *
 * @param[in] reg I2C1, I2C2 or I2C3.
 * @return Index into i2c_res[], or -1 if `reg` is unknown.
 */
static inline int i2c_res_idx(const I2C_TypeDef *reg) {
    for(int i = 0; i < (int)I2C_RES_COUNT; i++) {
        if(i2c_res[i].reg == reg) return i;
    }
    return -1;
}


#ifdef __cplusplus
}
#endif


#endif /* BMML_I2C_H */