// link.cpp — UART task: parse frames, dispatch to the tracker, ACK, STATUS at 10 Hz.

#include "link.hpp"

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "protocol.hpp"
#include "tracker.hpp"
#include <cstring>

static const char *TAG = "link";

static constexpr uart_port_t kUart = UART_NUM_0;   // console UART = the USB-UART bridge
static constexpr int kBaud = 115200;
static constexpr int kStatusPeriodMs = 100;

static HeadTracker *s_tracker = nullptr;
static uint8_t s_tx_seq = 0;
static uint32_t s_rx_bad_payload = 0;

static void send(proto::Msg type, const uint8_t *payload, size_t len)
{
    uint8_t buf[proto::kMaxFrame];
    const size_t n = proto::encode(++s_tx_seq, type, payload, len, buf);
    if (n) {
        // TX ring buffer (2 KB): returns as soon as the bytes are queued
        uart_write_bytes(kUart, buf, n);
    }
}

static void send_ack(const proto::Frame &f, proto::AckResult r)
{
    const uint8_t p[3] = {f.seq, f.type, (uint8_t)r};
    send(proto::Msg::Ack, p, sizeof(p));
}

static void send_log(const char *text)
{
    const size_t n = strnlen(text, proto::kMaxPayload);
    send(proto::Msg::Log, (const uint8_t *)text, n);
}

static void send_status(const proto::Parser &parser)
{
    const HeadTracker::Snapshot s = s_tracker->snapshot();
    uint8_t p[18];
    p[0] = (uint8_t)s.state;
    p[1] = (s.armed ? proto::kFlagArmed : 0) | (s.hw_ok ? proto::kFlagHwOk : 0);
    proto::wr_u16(&p[2], (uint16_t)(int16_t)(s.pan_deg * 10));
    proto::wr_u16(&p[4], (uint16_t)(int16_t)(s.tilt_deg * 10));
    proto::wr_u16(&p[6], s.err_age_ms > 0xFFFF ? 0xFFFF : (uint16_t)s.err_age_ms);
    proto::wr_u16(&p[8], (uint16_t)parser.ok());
    proto::wr_u16(&p[10], (uint16_t)(parser.crc_errors() + s_rx_bad_payload));
    proto::wr_u16(&p[12], (uint16_t)s.i2c_errors);
    proto::wr_u32(&p[14], s.last_pc_ts);
    send(proto::Msg::Status, p, sizeof(p));
}

static void dispatch(const proto::Frame &f)
{
    s_tracker->on_link_activity();
    using proto::AckResult;
    using proto::Msg;
    switch ((Msg)f.type) {
    case Msg::Error:
        if (f.len != 8
            || !s_tracker->on_error(proto::rd_i16(&f.payload[0]) / 10000.0f,
                                    proto::rd_i16(&f.payload[2]) / 10000.0f,
                                    proto::rd_u32(&f.payload[4]))) {
            ++s_rx_bad_payload;     // not ACKed: errors are fire-and-forget
        }
        break;
    case Msg::Heartbeat:
        break;
    case Msg::Arm:
        send_ack(f, s_tracker->on_arm() ? AckResult::Ok : AckResult::Rejected);
        break;
    case Msg::Disarm:
        s_tracker->on_disarm();
        send_ack(f, AckResult::Ok);
        break;
    case Msg::Halt:
        s_tracker->on_halt();
        send_ack(f, AckResult::Ok);
        break;
    case Msg::Center:
        s_tracker->on_center();
        send_ack(f, AckResult::Ok);
        break;
    case Msg::SetAngle: {
        const bool ok = f.len == 5
            && s_tracker->on_set_angle(f.payload[0], proto::rd_i16(&f.payload[1]) / 10.0f,
                                       (float)proto::rd_u16(&f.payload[3]));
        send_ack(f, ok ? AckResult::Ok : AckResult::BadPayload);
        break;
    }
    default:
        ++s_rx_bad_payload;
        break;
    }
}

static void link_task(void *)
{
    proto::Parser parser;
    proto::Frame frame;
    uint8_t buf[128];
    TickType_t last_status = xTaskGetTickCount();
    send_log("fw ready (protocol v1)");

    while (true) {
        const int n = uart_read_bytes(kUart, buf, sizeof(buf), pdMS_TO_TICKS(5));
        for (int i = 0; i < n; ++i) {
            if (parser.feed(buf[i], frame)) {
                dispatch(frame);
            }
        }
        const TickType_t now = xTaskGetTickCount();
        if (now - last_status >= pdMS_TO_TICKS(kStatusPeriodMs)) {
            last_status = now;
            send_status(parser);
        }
    }
}

void link_start(HeadTracker &tracker)
{
    s_tracker = &tracker;
    // zero-init + assignments: robust to fields added across ESP-IDF versions
    uart_config_t cfg = {};
    cfg.baud_rate = kBaud;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(kUart, 2048, 2048, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(kUart, &cfg));
    // From here on the UART carries binary frames: keep text logs off the wire
    // (the PC parser would skip them, but they waste bandwidth and add latency).
    ESP_LOGI(TAG, "binary link on UART0 @ %d, text logs silenced", kBaud);
    esp_log_level_set("*", ESP_LOG_NONE);
    xTaskCreate(link_task, "link", 4096, nullptr, 6, nullptr);
}
