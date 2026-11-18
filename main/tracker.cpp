// tracker.cpp — la legge di controllo del head tracking.
//
// VELOCITA' E PRECISIONE INSIEME (la cura del sorpasso nei movimenti veloci):
//
//   1. PROFILO ESPONENZIALE: gain = max_gain * (1 - exp(-|e| / tau)).
//      Lontano il guadagno cresce ASINTOTICAMENTE al massimo (velocita');
//      vicino decade con pendenza max_gain/tau (precisione). MAI uno scalo
//      di regime: la transizione e' matematicamente continua.
//
//   2. SMORZAMENTO DERIVATIVO: se l'errore sta CALANDO (la testa sta
//      arrivando), il guadagno viene RIDOTTO proporzionalmente alla velocita'
//      di avvicinamento. E' il guidatore che guarda quanto manca E quanto
//      va veloce: se sta per arrivare a 100 km/h al semaforo, frena PRIMA.
//      Il freno ha un pavimento (min_brake) per non fermarsi mai del tutto.
//
// Insieme: veloce quando serve, che frena da solo all'arrivo.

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
        prev_dx_ = 0.0f;
        prev_dy_ = 0.0f;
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
        prev_dx_ = 0.0f;
        prev_dy_ = 0.0f;
    } else {
        state_ = "HOLD";
        dx_ = 0.0f;
        dy_ = 0.0f;
        prev_dx_ = 0.0f;
        prev_dy_ = 0.0f;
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
    // Zona morta con isteresi (invariata: la cura dei micro-scatti)
    dx = gate(dx, locked_pan_);
    dy = gate(dy, locked_tilt_);

    // --- 1. PROFILO ESPONENZIALE (velocita' quando serve, precisione vicino) ---
    // gain = max_gain * (1 - exp(-|e| / tau)):
    //   |e| >> tau  →  gain ≈ max_gain        (velocita' di crociera)
    //   |e| ≈ tau   →  gain ≈ max_gain * 0.63 (inizio decelerazione)
    //   |e| << tau  →  gain ≈ max_gain * |e|/tau  (avvicinamento dolce)
    // MAI discontinuita': il passaggio e' continuo come una curva, non a scali.
    const float gain_base = t_.max_gain
        * (1.0f - expf(-fabsf(dx) / t_.tau));
    const float gain_base_tilt = t_.max_gain
        * (1.0f - expf(-fabsf(dy) / t_.tau));

    // --- 2. SMORZAMENTO DERIVATIVO (frena PRIMA di arrivare) ---
    // rate = variazione dell'errore per secondo (50 tick/s).
    // rate < 0 = errore che cala = la testa sta arrivando: FRENA.
    // rate > 0 = errore che cresce = il bersaglio scappa: non frenare.
    const float rate_dx = (dx - prev_dx_) * 50.0f;
    const float rate_dy = (dy - prev_dy_) * 50.0f;
    prev_dx_ = dx;
    prev_dy_ = dy;

    float gain_pan = gain_base;
    float gain_tilt = gain_base_tilt;

    if (rate_dx < 0.0f) {   // il pan sta arrivando
        float brake = 1.0f + rate_dx * t_.damping;
        if (brake < t_.min_brake) {
            brake = t_.min_brake;
        }
        gain_pan *= brake;
    }
    if (rate_dy < 0.0f) {   // il tilt sta arrivando
        float brake = 1.0f + rate_dy * t_.damping;
        if (brake < t_.min_brake) {
            brake = t_.min_brake;
        }
        gain_tilt *= brake;
    }

    // --- Legge incrementale (invariata) ---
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
