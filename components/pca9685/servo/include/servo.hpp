#pragma once
// servo.hpp — un servo fisico su un canale del PCA9685, con la sua calibrazione.
// Il mondo fuori parla di gradi; conversione, limiti e lentezza vivono qui.
// Il movimento controllato avviene nello spazio dei MICROSECONDI: passi da
// pochi µs a ogni tick = moto continuo, senza stop-and-go da grado in grado.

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
    // avvicina la posizione di al massimo slew_ microsecondi per passo.
    // float: il bersaglio non si quantizza al grado (1 grado ~ 11 us, il
    // PCA9685 risolve 4.88 us): la precisione del loop arriva fino al servo.
    void set_target(float degrees);
    esp_err_t tick();                 // ESP_OK, or the I2C error of the write
    float us_per_degree() const { return (cal_.max_us - cal_.min_us) / 180.0f; }
    int target() const;
    int position() const;

    // Centro immediato (probe/parking). Nel loop si usa set_target(90):
    // il viaggio deve essere dolce anche lui.
    esp_err_t center();

    // slew_ = microsecondi per tick. A 50 Hz: µs/tick x 50 = µs al secondo
    // (circa 5,6 µs = 1 grado, per confronto).
    void set_slew(float us_per_tick) { slew_ = us_per_tick; }

private:
    // Mappe lineari a due tratti (0-90 <-> min..centro, 90-180 <-> centro..max):
    // onorano il centro reale, che quasi mai sta a metà del campo.
    uint16_t degrees_to_us(float degrees) const;
    int us_to_degrees(uint16_t us) const;
    static float clamp(float degrees);

    PCAController &pca;
    uint8_t channel_;
    Calibration cal_;
    float pos_us_;        // posizione teorica attuale, µs (avanza fina a ogni tick)
    float sent_us_;       // ultima davvero trasmessa al servo, µs
    uint16_t target_us_;  // dove sto andando, µs
    float slew_;

    // Passo minimo trasmesso. Il PCA9685 a 50 Hz risolve 4.88 us (20000/4096):
    // sotto quel valore l'impulso non cambia nemmeno. Con 6 us i movimenti
    // lenti uscivano a gruppetti (scatti); a 4 us si trasmette ogni volta che il
    // valore quantizzato puo' cambiare. Se il servo vibra da fermo: rialzare.
    static constexpr float kMinStepUs = 4.0f;
};
