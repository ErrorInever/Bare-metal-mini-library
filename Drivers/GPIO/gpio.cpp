#include "gpio.hpp"
#include "bmml_status.h"
#include "gpio.h"



bmml_status_t GPIO::init(gpio_mode_t mode, gpio_pull_t pull, gpio_speed_t speed, gpio_otype_t otype) const {
    return gpio_init(&pin_, mode, pull, speed, otype);
}

bmml_status_t GPIO::set_exti_callback(gpio_callback_t callback) const {
    return gpio_set_exti_callback(&pin_, callback);
}

bmml_status_t GPIO::enable_exti_isr(edge_type_t edge) const {
    return gpio_enable_exti_isr(&pin_, edge);
}

void GPIO::set() const {
    gpio_set(&pin_);
}

void GPIO::reset() const {
    gpio_reset(&pin_);
}

void GPIO::toggle() const {
    gpio_toggle(&pin_);
}

uint8_t GPIO::read() const {
    return gpio_read(&pin_);
}