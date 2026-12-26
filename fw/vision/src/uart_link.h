// UART to the RP2350 (termios, 921600 8N1) with the shared COBS/CRC framing.
#pragma once
#include <cstdint>
#include <string>

extern "C" {
#include "beam_link.h"
}

namespace beam {

class UartLink {
public:
    bool open(const std::string& dev, int baud = 921600);
    ~UartLink();
    // Only the message types of beam_proto.h exist; there is no way to send raw bytes.
    bool send(uint8_t type, const void* body, size_t len);
    // Non-blocking poll; returns true and fills msg when a valid frame arrived.
    bool poll(beam_msg_t* msg);
    int fd() const { return fd_; }

private:
    int fd_ = -1;
    uint8_t seq_ = 0;
    beam_rx_t rx_{};
    uint8_t buf_[512];
    int n_ = 0, i_ = 0;
};

}  // namespace beam
