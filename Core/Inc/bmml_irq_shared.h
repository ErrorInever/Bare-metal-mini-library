#ifndef BMML_IRQ_SHARED_H
#define BMML_IRQ_SHARED_H


#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

/* One NVIC priority for every interrupt the library enables (peripherals, DMA streams, EXTI).
   Equal priority means these ISRs never preempt each other, so the read-modify-write of
   CR1/CR2/... shared between a peripheral ISR and its DMA ISR cannot be torn.
   Do not give an application ISR a numerically lower value if it touches BMML peripherals. */
#ifndef BMML_IRQ_PRIORITY
#define BMML_IRQ_PRIORITY 5U
#endif

/** Handler fragment executed from the shared TIM6_DAC_IRQHandler (ISR context, no arguments). */
typedef void (*shared_irq_handler_t)(void);

/**
 * @brief Registers the handler fragments of the shared TIM6/DAC interrupt vector.
 *
 * TIM6_DAC_IRQHandler (bmml_irq_shared.c) calls the timer part and then the DAC part. A NULL argument
 * leaves the corresponding, previously registered fragment untouched.
 *
 * @param[in] timer_part Fragment that serves the TIM6 update event, or NULL.
 * @param[in] dac_part   Fragment that serves the DAC interrupt (currently not used by any driver), or NULL.
 */
void bmml_register_tim6_dac_handler(shared_irq_handler_t timer_part, shared_irq_handler_t dac_part);

/**
 * @brief Removes handler fragments of the shared TIM6/DAC interrupt vector.
 *
 * @param[in] clear_timer true: remove the timer fragment.
 * @param[in] clear_dac   true: remove the DAC fragment.
 */
void bmml_unregister_tim6_dac_handler(bool clear_timer, bool clear_dac);

#ifdef __cplusplus
}
#endif


#endif /* BMML_IRQ_SHARED_H */