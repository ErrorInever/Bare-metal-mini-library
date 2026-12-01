#ifndef BMML_UTILITIES_H
#define BMML_UTILITIES_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>


/**
 * @brief Returns the current APB1 (PCLK1) frequency in Hz.
 *
 * Calls SystemCoreClockUpdate(), so the result follows the real RCC configuration (HPRE, PPRE1).
 * @note Side effect: the global SystemCoreClock is refreshed on every call.
 *
 * @return PCLK1 in Hz.
 */
uint32_t get_apb1_clock_hz(void);

/**
 * @brief Returns the current APB2 (PCLK2) frequency in Hz.
 *
 * Calls SystemCoreClockUpdate(), so the result follows the real RCC configuration (HPRE, PPRE2).
 * @note Side effect: the global SystemCoreClock is refreshed on every call.
 *
 * @return PCLK2 in Hz.
 */
uint32_t get_apb2_clock_hz(void);

/**
 * @brief Picks the ADC clock prescaler so that ADCCLK does not exceed 36 MHz.
 *
 * @param[in] apb2_hz APB2 frequency in Hz (see get_apb2_clock_hz()).
 * @return ADCPRE register code (0..3 for divider 2, 4, 6, 8): the smallest divider that fits.
 *         Returns 3 (divider 8) if none does. This is the register code, not the divider value.
 */
uint32_t bmml_calc_adc_prescaler(uint32_t apb2_hz);

#ifdef __cplusplus
}
#endif


#endif /* BMML_UTILITIES_H */