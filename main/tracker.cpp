// tracker.cpp — legge di controllo: P lineare + slew limitato.
//
// Domenante: il RITARDO dell'anello visivo (~140 ms) rispetto alla velocità
// fisica della testa. Con slew a ~80 gradi/s, il sorpasso massimo e'
// 80 × 0.14 = 11 gradi: gestibile dalla P, che lo richiama in ~2 tick.
// Con slew a 270 gradi/s era 38 gradi: nessuna legge poteva fermarlo.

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

void HeadTracker::tick()
{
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
    // Zona morta con isteresi (la cura dei micro-scatti, invariata)
    dx = gate(dx, locked_pan_);
    dy = gate(dy, locked_tilt_);

    // P LINEARE PURA: comando = errore × kP (gradi per tick).
    // La velocità massima la limita il SLEW nel Servo, non la legge:
    // qui si chiede "dove voglio andare", là si decide "quanto in fretta".
    cmd_pan_ += t_.pan_sign * dx * t_.kP;
    cmd_tilt_ += t_.tilt_sign * dy * t_.kP_tilt;

    if (cmd_pan_ < 0.0f) cmd_pan_ = 0.0f;
    if (cmd_pan_ > 180.0f) cmd_pan_ = 180.0f;
    if (cmd_tilt_ < 0.0f) cmd_tilt_ = 0.0f;
    if (cmd_tilt_ > 180.0f) cmd_tilt_ = 180.0f;

    pan_.set_target((int)cmd_pan_);
    tilt_.set_target((int)cmd_tilt_);
}

float HeadTracker::gate(float error, bool &locked)
{
    if (locked) {
        if (fabsf(error) > 2.0f * t_.deadband) {
            locked = false;
            return error - copysignf(t_.deadband, error);
        }
        return 0.0f;
    }
    if (fabsf(error) <= t_.deadband) {
        locked = true;
        return 0.0f;
    }
    return error - copysignf(t_.deadband, error);
}
