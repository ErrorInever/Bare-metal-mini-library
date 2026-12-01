#ifndef BMML_RES_GPIO_H
#define BMML_RES_GPIO_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32f446xx.h"

/** Number of GPIO ports described in gpio_port_res[]. */
#define GPIO_PORT_RES_COUNT (sizeof(gpio_port_res)/sizeof(gpio_port_res[0]))
/* Resources layer for GPIO */


/**
 * @struct gpio_port_res_t
 * @brief Static resource descriptor of one GPIO port.
 */
typedef struct {
    GPIO_TypeDef *reg;              /**< Port base address (GPIOA, GPIOB, ...). */
    volatile uint32_t *rcc_reg;     /**< RCC register with the clock enable bit (AHB1ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
    uint8_t exticr_code;            /**< SYSCFG->EXTICR port selector: A=0,B=1,C=2,D=3,H=7 */
} gpio_port_res_t;


/** GPIO port table (A, B, C, D, H), indexed by gpio_port_res_idx(). */
static const gpio_port_res_t gpio_port_res[] = {
    { GPIOA, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOAEN, 0 },
    { GPIOB, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN, 1 },
    { GPIOC, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOCEN, 2 },
    { GPIOD, &RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN, 3 },
    { GPIOH, &RCC->AHB1ENR, RCC_AHB1ENR_GPIOHEN, 7 },
};

/**
 * @brief Finds the index of a GPIO port in gpio_port_res[].
 *
 * @param[in] port GPIOA, GPIOB, GPIOC, GPIOD or GPIOH.
 * @return Index into gpio_port_res[], or -1 if the port is not available.
 */
static inline int gpio_port_res_idx(const GPIO_TypeDef *port) {
    for(int i = 0; i < (int)GPIO_PORT_RES_COUNT; i++) 
        if(gpio_port_res[i].reg == port) return i;
    return -1;
}


/**
 * @brief Returns the NVIC interrupt number that serves an EXTI line.
 *
 * Lines 0..4 have their own vectors (EXTI0..EXTI4), lines 5..9 share EXTI9_5, lines 10..15 share EXTI15_10.
 *
 * @param[in] pin Pin number / EXTI line 0..15.
 * @return IRQn of the line.
 */
static inline IRQn_Type gpio_exti_irqn(uint16_t pin) {
    if (pin <= 4)  return (IRQn_Type)(EXTI0_IRQn + pin);
    if (pin <= 9)  return EXTI9_5_IRQn;
    return EXTI15_10_IRQn;
}


#ifdef __cplusplus
}
#endif


#endif /* BMML_RES_GPIO_H */

