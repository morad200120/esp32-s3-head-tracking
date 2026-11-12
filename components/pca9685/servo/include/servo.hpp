#pragma once
// servo.hpp — Servo class (T3): one physical servo on a PCA9685 channel,
// with its own calibration. The outside world speaks degrees; this class
// owns the conversion, the limits and (later) the slew rate.

#include "esp_err.h"
#include "pca9685-controller.hpp"
#include <cstdint>

struct Calibration {
    uint16_t min_us;     // low endpoint, microseconds (e.g. 1000)
    uint16_t center_us;  // rest position (e.g. 1500)
    uint16_t max_us;     // high endpoint (e.g. 2000)
};

class Servo {
public:
    // Build one servo: `driver` it commands, `channel` it lives on, `cal` its personality.
    Servo(PCAController &driver, uint8_t channel, Calibration cal);

    // Move to the rest position taken from the calibration.
    esp_err_t center();

    // Move to `degrees` (0-180), clamped to the calibrated range.
    esp_err_t write(int degrees);

private:
    // Two-segment linear map: 0-90 -> [min_us, center_us], 90-180 -> [center_us, max_us].
    uint16_t degrees_to_us(int degrees) const;

    PCAController &pca;  // the driver: reference to the original (explicit wiring)
    uint8_t channel_;    // which channel of the chip I live on
    Calibration cal_;    // my measured personality
    int position_;       // last commanded position in degrees (for the future slew limiter)
};
