#pragma once
// tracker.hpp — the head tracking brain: control law + state machine
// DISARMED / TRK / HOLD / SEARCH / MANUAL / LINK_LOST.
//
// CONTROL LAW (unchanged, validated with the kicks, commit cab758a):
//   incremental P, soft deadband, slew 40 us/tick. Do not touch the gains
//   without repeating the kicks.
//
// THREADING: on_*() are called by the link task, tick() by the control task.
// Commands only land in a mailbox guarded by a spinlock; ONLY tick() touches
// the servos, so there is no race on the servo targets any more.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "protocol.hpp"
#include "servo.hpp"
#include <cstdint>

class HeadTracker {
public:
    struct Tuning {
        int pan_sign = -1;
        int tilt_sign = -1;
        // Degrees per tick (50 Hz) at full error (|d|=1). Tilt is 0.76x pan:
        // dy is normalised on half the HEIGHT, so equal steps would mean 1.33x loop gain.
        float pan_deg_per_tick = 2.5f;
        float tilt_deg_per_tick = 1.9f;
        float deadband = 0.015f;      // soft: subtracted, not a hard cut
        int fresh_ms = 80;            // older errors are not integrated
        int search_ms = 4000;         // no face this long (PC alive) -> SEARCH
        float search_speed = 0.4f;
        int search_min_deg = 50;
        int search_max_deg = 130;
        int link_timeout_ms = 500;    // no valid frame this long -> DISARM + centre
        float slew_us_per_tick = 40.0f;
    };

    struct Snapshot {
        proto::State state;
        bool armed;
        bool hw_ok;
        int pan_deg;
        int tilt_deg;
        uint32_t err_age_ms;
        uint32_t last_pc_ts;
        uint32_t i2c_errors;
    };

    HeadTracker(Servo &pan, Servo &tilt, const Tuning &tuning);
    HeadTracker(Servo &pan, Servo &tilt);

    // --- link task (thread-safe) ---
    bool on_error(float dx, float dy, uint32_t pc_ts);   // false: non-finite input
    bool on_arm();                                       // false: hardware not OK
    void on_disarm();
    void on_halt();                                      // emergency stop: disarm + centre
    void on_center();
    bool on_set_angle(uint8_t axis, float degrees, float speed_dps);
    void on_link_activity();
    void set_hw_ok(bool ok);

    // --- control task ---
    void tick();
    Snapshot snapshot() const;

private:
    struct Inbox {
        float dx = 0.0f;
        float dy = 0.0f;
        uint32_t pc_ts = 0;
        TickType_t last_err = 0;
        TickType_t last_link = 0;
        bool new_error = false;
        bool armed = false;
        bool arm_edge = false;
        bool halt = false;
        bool center = false;
        bool manual = false;
        uint8_t manual_axis = 0;
        float manual_deg = 90.0f;
        float manual_speed = 0.0f;
    };

    void apply_control(float dx, float dy);
    void go_center();
    void set_slew_dps(float speed_dps);

    Servo &pan_;
    Servo &tilt_;
    const Tuning t_;

    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    Inbox in_;               // guarded by mux_

    // control-task state
    float cmd_pan_ = 90.0f;
    float cmd_tilt_ = 90.0f;
    float search_pos_ = 90.0f;
    int8_t search_dir_ = 1;
    bool manual_active_ = false;
    bool link_lost_ = false;
    bool hw_ok_ = true;
    uint32_t i2c_errors_ = 0;
    proto::State state_ = proto::State::Disarmed;
};
