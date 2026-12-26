// Camera capture on the Luckfox Pico Max: SC3336 (no IR-cut) -> rkaiq ISP -> VI -> RGB888.
// Built on RKMPI as in Luckfox's luckfox_pico_rkmpi_example (luckfox_pico_rtsp_retinaface).
// Frames stay in DMA buffers on the Luckfox; nothing image-like ever leaves this process.
#pragma once
#include <cstdint>

namespace beam {

struct Frame {
    const uint8_t* rgb = nullptr;   // RGB888, w x h, stride bytes per row
    int w = 0, h = 0, stride = 0;
    int dma_fd = -1;
    uint64_t t_capture_us = 0;      // CLOCK_MONOTONIC at exposure start
    float exposure_ms = 0, gain = 0;// for the darkness estimate
    void* priv = nullptr;
};

class Camera {
public:
    bool open(int w = 640, int h = 480, int fps = 30);
    void close();
    bool grab(Frame& f, int timeout_ms = 100);
    void release(Frame& f);
    // Privacy: stop the sensor stream entirely (sensor in standby), not just ignore frames.
    void set_streaming(bool on);
    bool streaming() const { return on_; }
    // Relative scene brightness from AE (exposure x gain), for the IR decision.
    static float darkness(const Frame& f) { return f.exposure_ms * f.gain; }

private:
    bool on_ = false;
    int w_ = 640, h_ = 480;
};

}  // namespace beam
