// tracker.cpp — legge di controllo: P lineare + deadband morbida.
// Tarata da Claude (cab758a), validata coi calci: sorpasso pan 13%, 0.28s.

#include "tracker.hpp"

#include <cmath>

HeadTracker::HeadTracker(Servo &pan, Servo &tilt)
    : HeadTracker(pan, tilt, Tuning{})
{
}

HeadTracker::HeadTracker(Servo &pan, Servo &tilt, const Tuning &tuning)
    : pan_(pan),
      tilt_(tilt),
      t_(tuning)
{
}

void HeadTracker::on_error(float dx, float dy)
{
    if (dx > 1.0f) dx = 1.0f;
    if (dx < -1.0f) dx = -1.0f;
    if (dy > 1.0f) dy = 1.0f;
    if (dy < -1.0f) dy = -1.0f;
    dx_ = dx;
    dy_ = dy;
    last_msg_ = xTaskGetTickCount();
}

void HeadTracker::on_center()
{
    center_cmd_ = true;
    last_msg_ = xTaskGetTickCount();
}

void HeadTracker::on_halt()
{
    armed_ = false;
    dx_ = 0.0f;
    dy_ = 0.0f;
    cmd_pan_ = 90.0f;
    cmd_tilt_ = 90.0f;
    pan_.set_target(90);
    tilt_.set_target(90);
}

void HeadTracker::tick()
{
    // DISARMATO: i servi completano l'ultimo movimento e si fermano.
    // Niente controllo, niente search: l'utente ha detto "fermo".
    if (!armed_) {
        state_ = "DISARMED";
        pan_.tick();
        tilt_.tick();
        return;
    }

    const TickType_t now = xTaskGetTickCount();

    if (center_cmd_) {
        center_cmd_ = false;
        dx_ = 0.0f;
        dy_ = 0.0f;
        cmd_pan_ = 90.0f;
        cmd_tilt_ = 90.0f;
        pan_.set_target(90);
        tilt_.set_target(90);
    }

    const bool has_msg = last_msg_ != 0;
    const TickType_t age = now - last_msg_;

    if (has_msg && age <= pdMS_TO_TICKS(t_.fresh_ms)) {
        state_ = "TRK";
        apply_control(dx_, dy_);
    } else if (!has_msg || age > pdMS_TO_TICKS(t_.search_ms)) {
        state_ = "SEARCH";
        search_pos_ += t_.search_speed * search_dir_;
        if (search_pos_ >= (float)t_.search_max_deg) {
            search_dir_ = -1;
        } else if (search_pos_ <= (float)t_.search_min_deg) {
            search_dir_ = 1;
        }
        cmd_pan_ = search_pos_;
        pan_.set_target((int)search_pos_);
        tilt_.set_target(90);
    } else {
        state_ = "HOLD";
        dx_ = 0.0f;
        dy_ = 0.0f;
    }

    pan_.tick();
    tilt_.tick();
}

unsigned HeadTracker::msg_age_ms() const
{
    return (unsigned)((xTaskGetTickCount() - last_msg_) * portTICK_PERIOD_MS);
}

void HeadTracker::apply_control(float dx, float dy)
{
    // Deadband MORBIDA (non rigida con isteresi): |e| ridotto di kDeadband,
    // 0 sotto la soglia. Con la soglia rigida l'errore saltava da 0 a
    // ~soglia: scatti e "caccia" ai bordi.
    if (fabsf(dx) <= t_.deadband) dx = 0.0f;
    else dx -= copysignf(t_.deadband, dx);
    if (fabsf(dy) <= t_.deadband) dy = 0.0f;
    else dy -= copysignf(t_.deadband, dy);

    // Legge incrementale con accumulatore float: i passi sotto 1 grado si
    // accumulano invece di essere troncati a zero.
    cmd_pan_ += t_.pan_sign * dx * t_.pan_deg_per_tick;
    cmd_tilt_ += t_.tilt_sign * dy * t_.tilt_deg_per_tick;

    if (cmd_pan_ < 0.0f) cmd_pan_ = 0.0f;
    if (cmd_pan_ > 180.0f) cmd_pan_ = 180.0f;
    if (cmd_tilt_ < 0.0f) cmd_tilt_ = 0.0f;
    if (cmd_tilt_ > 180.0f) cmd_tilt_ = 180.0f;

    pan_.set_target((int)cmd_pan_);
    tilt_.set_target((int)cmd_tilt_);
}
