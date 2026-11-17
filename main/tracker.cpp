// tracker.cpp — la legge di controllo del head tracking.
//
// Il punto che tutta la taratura ha comprato (lezione di T6): con la camera
// MONTATA SULLA TESTA serve la legge INCREMENTALE (pos += k*errore), non
// quella assoluta (90 + errore*range) che convergeva a meta' strada.
// Il sorpasso si cura con il TAPPO al guadagno e l'anticipo solo nel
// centraggio fine (lato PC); i micro-scatti con l'isteresi per asse.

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
    if (dx > 1.0f) dx = 1.0f;     // il firmware non si fida di nessuno:
    if (dx < -1.0f) dx = -1.0f;   // l'errore arriva clampato comunque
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
        dx_ = 0.0f;               // il centro diventa l'ultimo errore noto:
        dy_ = 0.0f;               // il loop lo riconferma a ogni tick, cosi'
        cmd_pan_ = 90.0f;         // non torna alla posizione di prima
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
        // SEARCH: nessuna faccia da troppo tempo (o mai vista): la testa
        // cerca — sweep lento del pan, tilt al centro.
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
        state_ = "HOLD";          // pausa breve: resta dov'e'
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
    // Zona morta con ISTERESI, per asse: fermato resta fermo finche'
    // l'errore non esce dal doppio della soglia. Senza, l'errore che oscilla
    // sul bordo faceva strisciare comandi invisibili che poi scoppiavano in
    // micro-scatti al passo minimo del servo.
    dx = gate(dx, locked_pan_);
    dy = gate(dy, locked_tilt_);

    // GUADAGNO ADATTIVO con TAPPO: forte lontano, dolce vicino, oltre la
    // saturazione non cresce piu' (comandare 480 gradi/s con 150-200 ms di
    // ritardo d'anello = sorpasso garantito e faccia fuori campo).
    float adx = fabsf(dx);
    float ady = fabsf(dy);
    if (adx > t_.error_saturation) adx = t_.error_saturation;
    if (ady > t_.error_saturation) ady = t_.error_saturation;
    const float gain_pan = adx > t_.error_threshold
        ? t_.pan_base + (adx - t_.error_threshold) * t_.pan_boost
        : t_.pan_base;
    const float gain_tilt = ady > t_.error_threshold
        ? t_.tilt_base + (ady - t_.error_threshold) * t_.tilt_boost
        : t_.tilt_base;

    // Legge INCREMENTALE: si avanza di errore*guadagno a ogni tick finche'
    // l'errore si annulla (con la camera a bordo, quella assoluta convergeva
    // a meta' strada: errore di regime sistematico).
    cmd_pan_ += t_.pan_sign * dx * gain_pan;
    cmd_tilt_ += t_.tilt_sign * dy * gain_tilt;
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
