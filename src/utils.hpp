#pragma once

#include <cmath>
#include <cstdint>
#include <type_traits>

namespace utils {

template<class E>
constexpr auto to_index(E e) { return static_cast<std::underlying_type_t<E>>(e); }


// ===================== scale light sensor
// Photoresistor calibration: mV at the pin
constexpr float VCC_MV          = 3300.0f;   // divider supply voltage
constexpr float LIGHT_BRIGHT_MV = 1500.0f;    // very bright -> 100 %
constexpr float LIGHT_DARK_MV   = 3159.0f;   // covered     -> 0 %
constexpr uint8_t LIGHT_PERCENT_TRESHHOLD_DARK = 30;   // less is dark

float log_ldr(float pin_mv) {
    if (pin_mv < 1.0f)          pin_mv = 1.0f;
    if (pin_mv > VCC_MV - 1.0f) pin_mv = VCC_MV - 1.0f;
    return std::log(pin_mv / (VCC_MV - pin_mv));
}

// Light level in percent, logarithmic scale: 0 is dark, 100 is bright
float light_percent(float pin_mv) {
    static const float log_bright = log_ldr(LIGHT_BRIGHT_MV);
    static const float log_dark   = log_ldr(LIGHT_DARK_MV);

    float p = (log_dark - log_ldr(pin_mv)) / (log_dark - log_bright) * 100.0f;
    if (p < 0.0f)   return 0.0f;
    if (p > 100.0f) return 100.0f;
    return p;
}

} // namespace utils