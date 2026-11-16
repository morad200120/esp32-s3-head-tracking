#pragma once
// servo.hpp — un servo fisico su un canale del PCA9685, con la sua calibrazione.
// Il mondo fuori parla di gradi; conversione, limiti e lentezza vivono qui.

#include "esp_err.h"
#include "pca9685-controller.hpp"
#include <cstdint>

struct Calibration {
    uint16_t min_us;     // estremo basso, in MICROsecondi (es. 1000)
    uint16_t center_us;  // posizione di riposo (es. 1500)
    uint16_t max_us;     // estremo alto (es. 2000)
};

class Servo {
public:
    // driver = chi comando (reference all'originale); channel = dove vivo; cal = la mia personalità.
    Servo(PCAController &driver, uint8_t channel, Calibration cal);

    // Movimento immediato (clampato): comanda e via. Per probe e parking.
    esp_err_t write(int degrees);

    // Movimento controllato: fisso il bersaglio, poi tick() — chiamato a 50 Hz —
    // avvicina la posizione di al massimo slew_ gradi per passo.
    void set_target(int degrees);
    void tick();
    int target() const { return target_; }
    int position() const { return position_; }

    // Va alla posizione di riposo presa dalla calibrazione.
    esp_err_t center();

    // slew_ = gradi per tick: a 50 Hz, 1 grado/tick = 50 gradi/s.
    void set_slew(uint8_t degrees_per_tick) { slew_ = degrees_per_tick; }

private:
    // Mappa lineare a due tratti (0-90 -> min..centro, 90-180 -> centro..max):
    // onora il centro reale misurato, che quasi mai sta a metà del campo.
    uint16_t degrees_to_us(int degrees) const;
    static int clamp(int degrees);

    PCAController &pca;
    uint8_t channel_;
    Calibration cal_;
    int position_;
    int target_;
    uint8_t slew_;
};
