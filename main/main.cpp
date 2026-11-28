#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link.hpp"
#include "pca9685-controller.hpp"
#include "servo.hpp"
#include "tracker.hpp"

// Composition root: builds everything, wires it, starts the tasks.
// Logic lives elsewhere — HeadTracker (control), link (protocol), pca9685 (hardware).
//
// Protocol: binary frames on UART0 @ 115200 (docs/protocollo.md).
// Safety: boots DISARMED; ARM only by an explicit, ACKed command; no valid frame
// for 500 ms while armed -> disarm + centre (state LINK_LOST).
// Power-up: flash -> bench supply 6.0 V / 3 A with output off -> switch on.

static const char *TAG = "main";

// Calibrations measured on the bench 2026-11-17 (probe): buzzing at 500/2500 on
// both, centres at 1500. Pan free with margin; tilt narrower.
static const Calibration kCalPan = {.min_us = 550, .center_us = 1500, .max_us = 2450};
static const Calibration kCalTilt = {.min_us = 1000, .center_us = 1500, .max_us = 2000};

static constexpr uint8_t kPanChannel = 0;    // CH0 = base (rotation)
static constexpr uint8_t kTiltChannel = 15;  // CH15 = camera bracket

static PCAController s_driver;
static Servo *s_pan = nullptr;
static Servo *s_tilt = nullptr;
static HeadTracker *s_tracker = nullptr;

// 50 Hz control loop. Kept at a higher priority than the link task.
static void control_task(void *arg)
{
    auto *tracker = static_cast<HeadTracker *>(arg);
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        tracker->tick();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

extern "C" void app_main(void)
{
    esp_err_t err = s_driver.init(GPIO_NUM_8, GPIO_NUM_9);
    ESP_LOGI(TAG, "pca.init -> %s", esp_err_to_name(err));
    if (err == ESP_OK) {
        err = s_driver.begin();
        ESP_LOGI(TAG, "pca.begin -> %s", esp_err_to_name(err));
    }
    const bool hw_ok = err == ESP_OK;
    if (!hw_ok) {
        ESP_LOGE(TAG, "PCA9685 not responding: ARM will be refused (check SDA/SCL/GND/power)");
    }

    s_pan = new Servo(s_driver, kPanChannel, kCalPan);
    s_tilt = new Servo(s_driver, kTiltChannel, kCalTilt);
    // Slew 40 us/tick at 50 Hz = 2000 us/s ~ 180 deg/s: above the max command
    // (pan 2.5 deg/tick = 125 deg/s), so the servo is never behind the target.
    s_pan->set_slew(40.0f);
    s_tilt->set_slew(40.0f);
    if (hw_ok) {
        s_pan->center();
        s_tilt->center();
    }

    s_tracker = new HeadTracker(*s_pan, *s_tilt);
    s_tracker->set_hw_ok(hw_ok);

    xTaskCreate(control_task, "control", 4096, s_tracker, 7, nullptr);
    link_start(*s_tracker);
}
