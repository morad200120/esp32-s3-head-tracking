#pragma once
// protocol.hpp — framed binary protocol PC <-> ESP32 (spec: docs/protocollo.md).
// Pure C++, no ESP-IDF dependency: the same code could be unit-tested on host.
//
// Frame: 0xAA 0x55 | ver | seq | type | len | payload[len] | crc16 (LE)
// CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) over ver..payload.

#include <cstddef>
#include <cstdint>

namespace proto {

constexpr uint8_t kHeader0 = 0xAA;
constexpr uint8_t kHeader1 = 0x55;
constexpr uint8_t kVersion = 1;
constexpr size_t kMaxPayload = 32;
constexpr size_t kMaxFrame = 2 + 4 + kMaxPayload + 2;

enum class Msg : uint8_t {
    Error = 0x01,      // int16 dx*1e4, int16 dy*1e4, uint32 pc_ts_ms
    Arm = 0x02,
    Disarm = 0x03,
    Halt = 0x04,
    Center = 0x05,
    Heartbeat = 0x06,
    SetAngle = 0x07,   // uint8 axis, int16 deg*10, uint16 speed deg/s
    Ack = 0x81,        // uint8 seq, uint8 type, uint8 result
    Status = 0x82,
    Log = 0x83,
};

enum class AckResult : uint8_t { Ok = 0, Rejected = 1, BadPayload = 2 };

enum class State : uint8_t {
    Boot = 0, Disarmed = 1, Trk = 2, Hold = 3, Search = 4, LinkLost = 5, Manual = 6,
};

constexpr uint8_t kFlagArmed = 0x01;
constexpr uint8_t kFlagHwOk = 0x02;

struct Frame {
    uint8_t seq = 0;
    uint8_t type = 0;
    uint8_t len = 0;
    uint8_t payload[kMaxPayload] = {};
};

uint16_t crc16(const uint8_t *data, size_t n, uint16_t crc = 0xFFFF);

// Writes a frame into out (>= kMaxFrame bytes). Returns the frame length, 0 on error.
size_t encode(uint8_t seq, Msg type, const uint8_t *payload, size_t len, uint8_t *out);

// Byte-at-a-time state machine. Garbage, wrong versions and bad CRCs are skipped;
// a frame is executed only if it is complete and its CRC matches.
class Parser {
public:
    // Returns true when `frame` holds a newly completed, valid frame.
    bool feed(uint8_t byte, Frame &frame);
    uint32_t crc_errors() const { return crc_errors_; }
    uint32_t ok() const { return ok_; }

private:
    enum class St : uint8_t { H0, H1, Ver, Seq, Type, Len, Payload, Crc0, Crc1 };
    St st_ = St::H0;
    Frame cur_{};
    uint8_t idx_ = 0;
    uint8_t crc_lo_ = 0;
    uint32_t crc_errors_ = 0;
    uint32_t ok_ = 0;
};

// little-endian helpers
inline int16_t rd_i16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
inline uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline void wr_u16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
inline void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = v >> 24;
}

}  // namespace proto
