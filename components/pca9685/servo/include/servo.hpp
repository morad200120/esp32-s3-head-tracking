#pragma once
// servo.hpp — un servo fisico su un canale del PCA9685, con la sua calibrazione.
// Il mondo fuori parla di gradi; conversione e limiti vivono qui dentro.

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

    // Va alla posizione di riposo presa dalla calibrazione.
    esp_err_t center();

    // Va all'angolo richiesto, clampato a 0-180 (soft limit).
    esp_err_t write(int degrees);

private:
    // Mappa lineare a due tratti (0-90 -> min..centro, 90-180 -> centro..max):
    // onora il centro reale misurato, che quasi mai sta a metà del campo.
    uint16_t degrees_to_us(int degrees) const;

    PCAController &pca;
    uint8_t channel_;
    Calibration cal_;
    int position_;       // ultima posizione comandata, in gradi (servirà allo slew)
};
