// servo.cpp — la catena: gradi -> microsecondi -> driver, con lentezza controllata.

#include "servo.hpp"

Servo::Servo(PCAController &driver, uint8_t channel, Calibration cal)
    : pca(driver),
      channel_(channel),
      cal_(cal),
      position_(90),
      target_(90),
      slew_(1)
{
}

esp_err_t Servo::center()
{
    position_ = 90;
    target_ = 90;
    return pca.set_pulse_us(channel_, cal_.center_us);
}

esp_err_t Servo::write(int degrees)
{
    position_ = clamp(degrees);
    target_ = position_;
    return pca.set_pulse_us(channel_, degrees_to_us(position_));
}

void Servo::set_target(int degrees)
{
    target_ = clamp(degrees);
}

// Un passo del movimento: mai più di slew_ gradi. Chi chiama tick() decide il
// ritmo (50 Hz nel loop): la lentezza sta qui, il tempo sta fuori.
void Servo::tick()
{
    if (position_ == target_) {
        return;
    }
    int delta = target_ - position_;
    if (delta > (int)slew_) {
        delta = slew_;
    } else if (delta < -(int)slew_) {
        delta = -(int)slew_;
    }
    position_ += delta;
    pca.set_pulse_us(channel_, degrees_to_us(position_));
}

int Servo::clamp(int degrees)
{
    if (degrees < 0) {
        return 0;
    }
    if (degrees > 180) {
        return 180;
    }
    return degrees;
}

uint16_t Servo::degrees_to_us(int degrees) const
{
    // Moltiplica PRIMA di dividere: la divisione intera tronca (lezione di T2).
    if (degrees <= 90) {
        return cal_.min_us + degrees * (cal_.center_us - cal_.min_us) / 90;
    }
    return cal_.center_us + (degrees - 90) * (cal_.max_us - cal_.center_us) / 90;
}
