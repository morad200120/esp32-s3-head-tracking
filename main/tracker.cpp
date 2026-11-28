// tracker.cpp — control law (incremental P + soft deadband) and state machine.
// Control law tuned in cab758a, validated with the kicks: pan overshoot 13%, 0.28 s.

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

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// ---------------------------------------------------------------- link task
bool HeadTracker::on_error(float dx, float dy, uint32_t pc_ts)
{
    // NaN passes every comparison: reject it before it reaches the integrator.
    if (!std::isfinite(dx) || !std::isfinite(dy)) {
        return false;
    }
    taskENTER_CRITICAL(&mux_);
    in_.dx = clampf(dx, -1.0f, 1.0f);
    in_.dy = clampf(dy, -1.0f, 1.0f);
    in_.pc_ts = pc_ts;
    in_.last_err = xTaskGetTickCount();
    in_.new_error = true;
    taskEXIT_CRITICAL(&mux_);
    return true;
}

bool HeadTracker::on_arm()
{
    taskENTER_CRITICAL(&mux_);
    const bool ok = hw_ok_;
    if (ok && !in_.armed) {
        in_.armed = true;
        in_.arm_edge = true;
    }
    taskEXIT_CRITICAL(&mux_);
    return ok;
}

void HeadTracker::on_disarm()
{
    taskENTER_CRITICAL(&mux_);
    in_.armed = false;
    taskEXIT_CRITICAL(&mux_);
}

void HeadTracker::on_halt()
{
    taskENTER_CRITICAL(&mux_);
    in_.armed = false;
    in_.halt = true;
    in_.manual = false;
    in_.new_error = false;
    taskEXIT_CRITICAL(&mux_);
}

void HeadTracker::on_center()
{
    taskENTER_CRITICAL(&mux_);
    in_.center = true;
    taskEXIT_CRITICAL(&mux_);
}

bool HeadTracker::on_set_angle(uint8_t axis, float degrees, float speed_dps)
{
    if (axis > 1 || !std::isfinite(degrees) || !std::isfinite(speed_dps)
        || degrees < 0.0f || degrees > 180.0f) {
        return false;
    }
    taskENTER_CRITICAL(&mux_);
    in_.manual = true;
    in_.manual_axis = axis;
    in_.manual_deg = degrees;
    in_.manual_speed = speed_dps;
    taskEXIT_CRITICAL(&mux_);
    return true;
}

void HeadTracker::on_link_activity()
{
    taskENTER_CRITICAL(&mux_);
    in_.last_link = xTaskGetTickCount();
    taskEXIT_CRITICAL(&mux_);
}

void HeadTracker::set_hw_ok(bool ok)
{
    taskENTER_CRITICAL(&mux_);
    hw_ok_ = ok;
    if (!ok) {
        in_.armed = false;
    }
    taskEXIT_CRITICAL(&mux_);
}

HeadTracker::Snapshot HeadTracker::snapshot() const
{
    taskENTER_CRITICAL(&mux_);
    const TickType_t last_err = in_.last_err;
    const uint32_t ts = in_.pc_ts;
    const bool armed = in_.armed;
    const bool hw = hw_ok_;
    const proto::State st = state_;
    const uint32_t i2c = i2c_errors_;
    taskEXIT_CRITICAL(&mux_);
    const uint32_t age = last_err == 0
        ? UINT32_MAX : (uint32_t)((xTaskGetTickCount() - last_err) * portTICK_PERIOD_MS);
    return Snapshot{st, armed, hw, pan_.position(), tilt_.position(), age, ts, i2c};
}

// ------------------------------------------------------------- control task
void HeadTracker::set_slew_dps(float speed_dps)
{
    float slew = t_.slew_us_per_tick;
    if (speed_dps > 0.0f) {
        // deg/s -> us per 20 ms tick, never faster than the validated default
        slew = clampf(speed_dps * pan_.us_per_degree() / 50.0f, 1.0f, t_.slew_us_per_tick);
    }
    pan_.set_slew(slew);
    tilt_.set_slew(slew);
}

void HeadTracker::go_center()
{
    set_slew_dps(0.0f);
    cmd_pan_ = 90.0f;
    cmd_tilt_ = 90.0f;
    search_pos_ = 90.0f;
    pan_.set_target(90.0f);
    tilt_.set_target(90.0f);
}

void HeadTracker::tick()
{
    const TickType_t now = xTaskGetTickCount();

    taskENTER_CRITICAL(&mux_);
    Inbox in = in_;
    in_.new_error = false;
    in_.arm_edge = false;
    in_.halt = false;
    in_.center = false;
    in_.manual = false;
    const bool link_dead = in.last_link == 0
        || (now - in.last_link) > pdMS_TO_TICKS(t_.link_timeout_ms);
    if (in.armed && link_dead) {
        in_.armed = false;            // watchdog: the PC stopped talking
        in.armed = false;
        link_lost_ = true;
        in.halt = true;
    }
    if (in.arm_edge) {
        link_lost_ = false;
    }
    taskEXIT_CRITICAL(&mux_);

    if (in.halt) {
        manual_active_ = false;
        go_center();
    }

    proto::State next;
    if (!in.armed) {
        next = link_lost_ ? proto::State::LinkLost : proto::State::Disarmed;
    } else {
        if (in.arm_edge) {
            // start from where the head IS, not from a stale command
            cmd_pan_ = (float)pan_.position();
            cmd_tilt_ = (float)tilt_.position();
            manual_active_ = false;
            set_slew_dps(0.0f);
        }
        if (in.center) {
            manual_active_ = false;
            go_center();
        }
        if (in.manual) {
            manual_active_ = true;
            set_slew_dps(in.manual_speed);
            if (in.manual_axis == 0) {
                cmd_pan_ = in.manual_deg;
                pan_.set_target(cmd_pan_);
            } else {
                cmd_tilt_ = in.manual_deg;
                tilt_.set_target(cmd_tilt_);
            }
        }
        if (in.new_error) {
            manual_active_ = false;
        }

        const bool has_err = in.last_err != 0;
        const TickType_t age = now - in.last_err;
        if (manual_active_) {
            next = proto::State::Manual;
        } else if (has_err && age <= pdMS_TO_TICKS(t_.fresh_ms)) {
            next = proto::State::Trk;
            if (state_ == proto::State::Search) {
                set_slew_dps(0.0f);
            }
            apply_control(in.dx, in.dy);
        } else if (!has_err || age > pdMS_TO_TICKS(t_.search_ms)) {
            next = proto::State::Search;
            if (state_ != proto::State::Search) {
                // continue from the current pan (no jump), tilt back to level
                search_pos_ = cmd_pan_;
                cmd_tilt_ = 90.0f;
                tilt_.set_target(90.0f);
            }
            search_pos_ += t_.search_speed * search_dir_;
            if (search_pos_ >= (float)t_.search_max_deg) {
                search_dir_ = -1;
            } else if (search_pos_ <= (float)t_.search_min_deg) {
                search_dir_ = 1;
            }
            cmd_pan_ = search_pos_;
            pan_.set_target(cmd_pan_);
        } else {
            next = proto::State::Hold;
        }
    }

    const esp_err_t e1 = pan_.tick();
    const esp_err_t e2 = tilt_.tick();
    taskENTER_CRITICAL(&mux_);
    if (e1 != ESP_OK) ++i2c_errors_;
    if (e2 != ESP_OK) ++i2c_errors_;
    state_ = next;
    taskEXIT_CRITICAL(&mux_);
}

void HeadTracker::apply_control(float dx, float dy)
{
    // Soft deadband: |e| reduced by the threshold, 0 below it (a hard cut made
    // the error jump from 0 to ~threshold: jerks and hunting at the edge).
    if (fabsf(dx) <= t_.deadband) dx = 0.0f;
    else dx -= copysignf(t_.deadband, dx);
    if (fabsf(dy) <= t_.deadband) dy = 0.0f;
    else dy -= copysignf(t_.deadband, dy);

    // Incremental law with a float accumulator: sub-degree steps accumulate.
    // Applied every tick while the error is fresh (<= fresh_ms), exactly as in
    // the validated firmware: the loop gain therefore does not depend on the PC fps.
    cmd_pan_ = clampf(cmd_pan_ + t_.pan_sign * dx * t_.pan_deg_per_tick, 0.0f, 180.0f);
    cmd_tilt_ = clampf(cmd_tilt_ + t_.tilt_sign * dy * t_.tilt_deg_per_tick, 0.0f, 180.0f);

    pan_.set_target(cmd_pan_);
    tilt_.set_target(cmd_tilt_);
}
