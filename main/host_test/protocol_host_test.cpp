// Host test of protocol.cpp (no ESP-IDF). Build & run: see pc/tests/test_firmware_protocol.py
// Reads hex frames (one per line) from stdin, prints "seq type len payloadhex" for each
// valid frame, then "CRCERR n" and the hex of a few frames encoded by the firmware codec.
#include "../protocol.hpp"
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>

int main()
{
    proto::Parser parser;
    proto::Frame f;
    std::string line;
    while (std::getline(std::cin, line)) {
        for (size_t i = 0; i + 1 < line.size(); i += 2) {
            const uint8_t b = (uint8_t)std::stoi(line.substr(i, 2), nullptr, 16);
            if (parser.feed(b, f)) {
                std::printf("F %u %u %u ", f.seq, f.type, f.len);
                for (int k = 0; k < f.len; ++k) std::printf("%02x", f.payload[k]);
                std::printf("\n");
            }
        }
    }
    std::printf("CRCERR %u\n", (unsigned)parser.crc_errors());
    uint8_t out[proto::kMaxFrame];
    const uint8_t ack[3] = {7, 0x02, 0};
    size_t n = proto::encode(9, proto::Msg::Ack, ack, 3, out);
    std::printf("E ");
    for (size_t i = 0; i < n; ++i) std::printf("%02x", out[i]);
    std::printf("\nC %04x\n", proto::crc16((const uint8_t *)"123456789", 9));
    return 0;
}
