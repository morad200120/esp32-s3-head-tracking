// servo.cpp — la catena: gradi -> microsecondi -> driver, con lentezza controllata.
// Il movimento vive in µs: passetti frazionari a ogni tick = moto continuo.

#include "servo.hpp"
#include <cmath>

Servo::Servo(PCAController &driver, uint8_t channel, Calibration cal)
    : pca(driver),
      channel_(channel),
      cal_(cal),
      pos_us_(cal.center_us),
      sent_us_(cal.center_us),
      target_us_(cal.center_us),
      slew_(4.0f)
{
}

esp_err_t Servo::center()
{
    pos_us_ = cal_.center_us;
    sent_us_ = pos_us_;
    target_us_ = cal_.center_us;
    return pca.set_pulse_us(channel_, cal_.center_us);
}

esp_err_t Servo::write(int degrees)
{
    target_us_ = degrees_to_us(clamp((float)degrees));
    pos_us_ = target_us_;
    sent_us_ = pos_us_;
    return pca.set_pulse_us(channel_, target_us_);
}

void Servo::set_target(float degrees)
{
    target_us_ = degrees_to_us(clamp(degrees));
}

// Un passo del moto: pos_us_ avanza di al massimo slew_ µs (fino, a ogni tick),
// ma al servo si trasmette solo quando il passo accumulato supera la zona
// morta (kMinStepUs) o quando si arriva a destino: moto continuo, niente
// scatti da accumulo ne' ping-pong sul finale.
esp_err_t Servo::tick()
{
    if (pos_us_ == (float)target_us_) {
        return ESP_OK;
    }
    float delta = (float)target_us_ - pos_us_;
    if (delta > slew_) {
        delta = slew_;
    } else if (delta < -slew_) {
        delta = -slew_;
    }
    pos_us_ += delta;
    if ((delta > 0.0f && pos_us_ > (float)target_us_) ||
        (delta < 0.0f && pos_us_ < (float)target_us_)) {
        pos_us_ = target_us_;
    }

    if (fabsf(pos_us_ - sent_us_) >= kMinStepUs || pos_us_ == (float)target_us_) {
        const esp_err_t err = pca.set_pulse_us(channel_, (uint16_t)lroundf(pos_us_));
        if (err != ESP_OK) {
            return err;           // sent_us_ unchanged: the step is retried next tick
        }
        sent_us_ = pos_us_;
    }
    return ESP_OK;
}

int Servo::target() const
{
    return us_to_degrees(target_us_);
}

int Servo::position() const
{
    return us_to_degrees((uint16_t)pos_us_);
}

float Servo::clamp(float degrees)
{
    if (degrees < 0.0f) {
        return 0.0f;
    }
    if (degrees > 180.0f) {
        return 180.0f;
    }
    return degrees;
}

// Moltiplica PRIMA di dividere (lezione di T2); ora in float e arrotondato:
// 1 grado ~ 11 us, quindi il grado intero buttava via fino a 11 us di precisione.
uint16_t Servo::degrees_to_us(float degrees) const
{
    if (degrees <= 90.0f) {
        return (uint16_t)lroundf(cal_.min_us + degrees * (cal_.center_us - cal_.min_us) / 90.0f);
    }
    return (uint16_t)lroundf(cal_.center_us + (degrees - 90.0f) * (cal_.max_us - cal_.center_us) / 90.0f);
}

// Inversa della mappa, per lo stato: da µs riporta i gradi (due tratti).
int Servo::us_to_degrees(uint16_t us) const
{
    if (us <= cal_.center_us) {
        if (cal_.center_us == cal_.min_us) {
            return 90;
        }
        return (int)((us - cal_.min_us) * 90 / (cal_.center_us - cal_.min_us));
    }
    if (cal_.max_us == cal_.center_us) {
        return 90;
    }
    return 90 + (int)((us - cal_.center_us) * 90 / (cal_.max_us - cal_.center_us));
}
