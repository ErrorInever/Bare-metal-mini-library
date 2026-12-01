#ifndef BMML_RES_TIMER_H
#define BMML_RES_TIMER_H


#ifdef __cplusplus
extern "C" {
#endif

/** Number of timers described in timer_res[]. */
#define TIMER_RES_COUNT (sizeof(timer_res)/sizeof(timer_res[0]))

#include <stdint.h>
#include "stm32f446xx.h"
#include "stdbool.h"

/**
 * @enum timer_category_t
 * @brief Timer family, decides which driver API can use the instance.
 */
typedef enum {
    TIMER_CAT_BASIC,        /**< TIM6, TIM7: no capture/compare channels (periodic timer, DAC trigger). */
    TIMER_CAT_GP,           /**< General-purpose timers (TIM2..5, TIM9..14). */
    TIMER_CAT_ADVANCED      /**< TIM1, TIM8: need BDTR.MOE to drive their outputs. */
} timer_category_t;

/** CCER.CCxE masks for channels 1..4 (index = channel - 1). */
static const uint32_t channel_enable[4] = {TIM_CCER_CC1E, TIM_CCER_CC2E, TIM_CCER_CC3E, TIM_CCER_CC4E};

/**
 * @struct timer_res_t
 * @brief Static resource descriptor of one timer instance.
 */
typedef struct {
    TIM_TypeDef *reg;               /**< Timer base address. */
    volatile uint32_t *rcc_reg;     /**< RCC register with the clock enable bit (APB1ENR or APB2ENR). */
    uint32_t rcc_mask;              /**< Clock enable mask inside rcc_reg. */
    IRQn_Type irqn;                 /**< NVIC vector stored for the timer (used by the driver only for TIM6 / TIM7). Some vectors are shared with other peripherals (TIM6/DAC) or timers. */
    timer_category_t category;      /**< Timer family. */
    uint8_t num_channels;           /**< Number of capture/compare channels (0 for TIM6/TIM7). */
    bool is_32bit;                  /**< true: CNT/ARR are 32 bit (TIM2, TIM5). */
    bool on_apb2;                   /**< true: the timer is on APB2, false: APB1 (selects the clock source). */
} timer_res_t;


/** Timer resource table (TIM1..TIM14), indexed by timer_res_idx(). */
static const timer_res_t timer_res[] = {
    {  TIM1,  &RCC->APB2ENR, RCC_APB2ENR_TIM1EN,  TIM1_CC_IRQn,             TIMER_CAT_ADVANCED, 4, false, true  },
    {  TIM2,  &RCC->APB1ENR, RCC_APB1ENR_TIM2EN,  TIM2_IRQn,                TIMER_CAT_GP,       4, true,  false },
    {  TIM3,  &RCC->APB1ENR, RCC_APB1ENR_TIM3EN,  TIM3_IRQn,                TIMER_CAT_GP,       4, false, false },
    {  TIM4,  &RCC->APB1ENR, RCC_APB1ENR_TIM4EN,  TIM4_IRQn,                TIMER_CAT_GP,       4, false, false },
    {  TIM5,  &RCC->APB1ENR, RCC_APB1ENR_TIM5EN,  TIM5_IRQn,                TIMER_CAT_GP,       4, true,  false },
    {  TIM6,  &RCC->APB1ENR, RCC_APB1ENR_TIM6EN,  TIM6_DAC_IRQn,            TIMER_CAT_BASIC,    0, false, false },
    {  TIM7,  &RCC->APB1ENR, RCC_APB1ENR_TIM7EN,  TIM7_IRQn,                TIMER_CAT_BASIC,    0, false, false },
    {  TIM8,  &RCC->APB2ENR, RCC_APB2ENR_TIM8EN,  TIM8_CC_IRQn,             TIMER_CAT_ADVANCED, 4, false, true  },
    {  TIM9,  &RCC->APB2ENR, RCC_APB2ENR_TIM9EN,  TIM1_BRK_TIM9_IRQn,       TIMER_CAT_GP,       2, false, true  },
    {  TIM10, &RCC->APB2ENR, RCC_APB2ENR_TIM10EN, TIM1_UP_TIM10_IRQn,       TIMER_CAT_GP,       1, false, true  },
    { TIM11, &RCC->APB2ENR, RCC_APB2ENR_TIM11EN, TIM1_TRG_COM_TIM11_IRQn,  TIMER_CAT_GP,        1, false, true  },
    { TIM12, &RCC->APB1ENR, RCC_APB1ENR_TIM12EN, TIM8_BRK_TIM12_IRQn,      TIMER_CAT_GP,        2, false, false },
    { TIM13, &RCC->APB1ENR, RCC_APB1ENR_TIM13EN, TIM8_UP_TIM13_IRQn,       TIMER_CAT_GP,        1, false, false },
    { TIM14, &RCC->APB1ENR, RCC_APB1ENR_TIM14EN, TIM8_TRG_COM_TIM14_IRQn,  TIMER_CAT_GP,        1, false, false },
};

/**
 * @brief Finds the index of a timer in timer_res[].
 *
 * @param[in] reg Any of TIM1..TIM14.
 * @return Index into timer_res[], or -1 if `reg` is unknown.
 */
static inline int timer_res_idx(const TIM_TypeDef *reg) {
    for(int i = 0; i < (int)TIMER_RES_COUNT; i++) {
        if(timer_res[i].reg == reg) return i;
    }
    return -1;
}

// TODO IRQn type


#ifdef __cplusplus
}
#endif


#endif /* BMML_RES_TIMER_H */
