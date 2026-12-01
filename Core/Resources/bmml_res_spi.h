#ifndef BMML_RES_SPI_H
#define BMML_RES_SPI_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f446xx.h"

/** Number of SPI instances described in spi_res[]. */
#define SPI_RES_COUNT 4


/**
 * @struct spi_res_t
 * @brief Static resource descriptor of one SPI instance.
 */
typedef struct {
    SPI_TypeDef *reg;               /**< SPI base address. */
    DMA_TypeDef *dma;               /**< DMA controller that serves this SPI (DMA1 or DMA2). */
    volatile uint32_t *rcc_reg;     /**< RCC register with the clock enable bit (APB1ENR or APB2ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
    IRQn_Type spi_irq;              /**< SPI interrupt (TXE, RXNE, errors). */
    uint8_t  dma_tx_stream;         /**< DMA stream for TX. */
    uint32_t dma_tx_channel;        /**< DMA request channel (CHSEL) for TX. */
    uint8_t  dma_rx_stream;         /**< DMA stream for RX. */
    uint32_t dma_rx_channel;        /**< DMA request channel (CHSEL) for RX. */
    uint32_t tx_tcif_mask;          /**< Transfer Complete flag mask of the TX stream in LISR/HISR. */
    uint32_t rx_tcif_mask;          /**< Transfer Complete flag mask of the RX stream in LISR/HISR. */
} spi_res_t;

/** SPI resource table, indexed by spi_res_idx(). */
static const spi_res_t spi_res[] = {
    // SPI1 (APB2, DMA2, channel 3)
    { SPI1, DMA2, &RCC->APB2ENR, RCC_APB2ENR_SPI1EN, SPI1_IRQn,
      3, 3,   0, 3,                       // TX: stream3 ch3   RX: stream0 ch3
      DMA_LISR_TCIF3, DMA_LISR_TCIF0 },

    // SPI2 (APB1, DMA1, channel 0)
    { SPI2, DMA1, &RCC->APB1ENR, RCC_APB1ENR_SPI2EN, SPI2_IRQn,
      4, 0,   3, 0,                       // TX: stream4 ch0   RX: stream3 ch0
      DMA_HISR_TCIF4, DMA_LISR_TCIF3 },

    // SPI3 (APB1, DMA1, channel 0)
    { SPI3, DMA1, &RCC->APB1ENR, RCC_APB1ENR_SPI3EN, SPI3_IRQn,
      5, 0,   0, 0,                       // TX: stream5 ch0   RX: stream0 ch0
      DMA_HISR_TCIF5, DMA_LISR_TCIF0 },

    { SPI4, DMA2, &RCC->APB2ENR, RCC_APB2ENR_SPI4EN, SPI4_IRQn, 
        1, 4, 0, 4, 
        DMA_LISR_TCIF1, DMA_LISR_TCIF0 },               // TX: DMA2 stream1 ch4   RX: DMA2 stream0 ch4 (alt: TX s4 ch5, RX s3 ch5)
};

/**
 * @brief Finds the index of an SPI instance in spi_res[].
 *
 * @param[in] reg SPI1, SPI2, SPI3 or SPI4.
 * @return Index into spi_res[], or -1 if `reg` is unknown.
 */
static inline int spi_res_idx(const SPI_TypeDef *reg) {
    for(int i = 0; i < (int)SPI_RES_COUNT; i++) {
        if(spi_res[i].reg == reg) return i;
    }
    return -1;
}

#ifdef __cplusplus
}
#endif

#endif /*BMML_RES_SPI_H*/