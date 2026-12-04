#include "dac.hpp"
#include "bmml_status.h"
#include "dac.h"



bmml_status_t Dac::status() const {
    return status_;
}

bmml_status_t Dac::start() const {
    return dac_start(h_);
}

bmml_status_t Dac::stop() const {
    return dac_stop(h_);
}

bmml_status_t Dac::set_sample_rate(uint32_t sample_rate_hz) const {
    return dac_set_sample_rate(h_, sample_rate_hz);
}