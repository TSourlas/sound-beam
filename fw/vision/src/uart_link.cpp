#include "uart_link.h"

#include <fcntl.h>
#include <unistd.h>
#if defined(__linux__)
#include <asm/termbits.h>   // termios2 / BOTHER for arbitrary baud rates (not <termios.h>)
#include <sys/ioctl.h>
#endif

namespace beam {

bool UartLink::open(const std::string& dev, int baud)
{
    fd_ = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;
#if defined(__linux__)
    struct termios2 t {};
    ioctl(fd_, TCGETS2, &t);
    t.c_cflag = CS8 | CREAD | CLOCAL | BOTHER;
    t.c_iflag = t.c_oflag = t.c_lflag = 0;
    t.c_ispeed = t.c_ospeed = (speed_t)baud;   // arbitrary rates (921600, 3000000)
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    ioctl(fd_, TCSETS2, &t);
#else
    (void)baud;
#endif
    beam_rx_init(&rx_);
    return true;
}

UartLink::~UartLink()
{
    if (fd_ >= 0) ::close(fd_);
}

bool UartLink::send(uint8_t type, const void* body, size_t len)
{
    uint8_t wire[BEAM_WIRE_MAX];
    const size_t n = beam_frame_build(type, seq_++, body, len, wire);
    return ::write(fd_, wire, n) == (ssize_t)n;
}

bool UartLink::poll(beam_msg_t* msg)
{
    for (;;) {
        if (i_ >= n_) {
            n_ = (int)::read(fd_, buf_, sizeof buf_);
            i_ = 0;
            if (n_ <= 0) { n_ = 0; return false; }
        }
        while (i_ < n_)
            if (beam_rx_byte(&rx_, buf_[i_++], msg)) return true;
    }
}

}  // namespace beam
