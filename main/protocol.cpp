// protocol.cpp — CRC, encoder and the resynchronising parser.

#include "protocol.hpp"

#include <cstring>

namespace proto {

uint16_t crc16(const uint8_t *data, size_t n, uint16_t crc)
{
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

size_t encode(uint8_t seq, Msg type, const uint8_t *payload, size_t len, uint8_t *out)
{
    if (len > kMaxPayload) {
        return 0;
    }
    out[0] = kHeader0;
    out[1] = kHeader1;
    out[2] = kVersion;
    out[3] = seq;
    out[4] = (uint8_t)type;
    out[5] = (uint8_t)len;
    if (len) {
        memcpy(&out[6], payload, len);
    }
    const uint16_t crc = crc16(&out[2], 4 + len);
    out[6 + len] = crc & 0xFF;
    out[7 + len] = crc >> 8;
    return 8 + len;
}

bool Parser::feed(uint8_t byte, Frame &frame)
{
    switch (st_) {
    case St::H0:
        if (byte == kHeader0) st_ = St::H1;
        return false;
    case St::H1:
        // 0xAA 0xAA 0x55: the second 0xAA may be the real start
        st_ = (byte == kHeader1) ? St::Ver : (byte == kHeader0 ? St::H1 : St::H0);
        return false;
    case St::Ver:
        st_ = (byte == kVersion) ? St::Seq : (byte == kHeader0 ? St::H1 : St::H0);
        return false;
    case St::Seq:
        cur_.seq = byte;
        st_ = St::Type;
        return false;
    case St::Type:
        cur_.type = byte;
        st_ = St::Len;
        return false;
    case St::Len:
        if (byte > kMaxPayload) {
            st_ = St::H0;
            return false;
        }
        cur_.len = byte;
        idx_ = 0;
        st_ = byte ? St::Payload : St::Crc0;
        return false;
    case St::Payload:
        cur_.payload[idx_++] = byte;
        if (idx_ >= cur_.len) st_ = St::Crc0;
        return false;
    case St::Crc0:
        crc_lo_ = byte;
        st_ = St::Crc1;
        return false;
    case St::Crc1: {
        st_ = St::H0;
        uint8_t body[4 + kMaxPayload];
        body[0] = kVersion;
        body[1] = cur_.seq;
        body[2] = cur_.type;
        body[3] = cur_.len;
        memcpy(&body[4], cur_.payload, cur_.len);
        const uint16_t want = crc16(body, 4 + cur_.len);
        if ((uint16_t)(crc_lo_ | (byte << 8)) != want) {
            ++crc_errors_;
            return false;
        }
        ++ok_;
        frame = cur_;
        return true;
    }
    }
    st_ = St::H0;
    return false;
}

}  // namespace proto
