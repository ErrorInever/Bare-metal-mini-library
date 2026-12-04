#ifndef GPIO_HPP
#define GPIO_HPP

#include "bmml_status.h"
#include "gpio.h"
#include <cstdint>

class GPIO {
    private:
        gpio_t pin_;

    public:
    GPIO(GPIO_TypeDef *port, uint16_t pin_number)
        : pin_{port, pin_number}
    {}

    bmml_status_t init(
        gpio_mode_t mode,
        gpio_pull_t pull,
        gpio_speed_t speed,
        gpio_otype_t otype
    ) const;

    bmml_status_t set_exti_callback(gpio_callback_t callback) const;
    bmml_status_t enable_exti_isr(edge_type_t edge) const;

    void set() const;
    void reset() const;
    void toggle() const;

    uint8_t read() const;

};


#endif