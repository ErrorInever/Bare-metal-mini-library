#ifndef DAC_HPP
#define DAC_HPP

#include "dac.h"
#include "stm32f446xx.h"
#include "bmml_status.h"



class Dac {
private:
    dac_t *h_ = nullptr;
    bmml_status_t status_ = BMML_ERROR;
public:
    Dac(DAC_TypeDef *reg, DMA_TypeDef *dma, uint8_t stream, uint16_t *wave_buffer, 
        uint16_t num_points, uint32_t sample_rate_hz) {
            status_ = dac_dma_acquire(reg, dma, stream, wave_buffer, num_points, sample_rate_hz, &h_);
        }
    ~Dac() { if (h_) dac_dma_release(h_); }
    Dac(const Dac&) = delete;
    Dac& operator=(const Dac&) = delete;

    bmml_status_t status() const;
    bmml_status_t start() const;
    bmml_status_t stop() const;
    bmml_status_t set_sample_rate(uint32_t sample_rate_hz) const;

};

#endif