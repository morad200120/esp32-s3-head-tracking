// servo.cpp — Servo implementation: degrees -> microseconds -> driver.

#include "servo.hpp"

Servo::Servo(PCAController &driver, uint8_t channel, Calibration cal)
    : pca(driver),
      channel_(channel),
      cal_(cal),
      position_(90)
{
}

esp_err_t Servo::center()
{
    position_ = 90;
    return pca.set_pulse_us(channel_, cal_.center_us);
}

esp_err_t Servo::write(int degrees)
{
    // Plan: clamp -> convert -> command the driver -> remember where I am.
    if (degrees < 0) {
        degrees = 0;
    }
    if (degrees > 180) {
        degrees = 180;
    }

    position_ = degrees;
    return pca.set_pulse_us(channel_, degrees_to_us(degrees));
}

uint16_t Servo::degrees_to_us(int degrees) const
{
    // Piecewise linear map: the measured center is honored exactly, because
    // real servos are rarely symmetric. Multiply FIRST, divide after:
    // integer division truncates (the parenthesis lesson of T2).
    if (degrees <= 90) {
        return cal_.min_us + degrees * (cal_.center_us - cal_.min_us) / 90;
    }
    return cal_.center_us + (degrees - 90) * (cal_.max_us - cal_.center_us) / 90;
}
