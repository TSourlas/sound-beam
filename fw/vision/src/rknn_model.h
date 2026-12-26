// Thin wrapper over the RKNN C API (librknnmrt on RV1106) with zero-copy input.
// Follows the pattern of Luckfox's luckfox_pico_rknn_example / airockchip rknn_model_zoo RV1106
// demos: NHWC uint8 input set with rknn_set_io_mem, int8 outputs dequantised on the CPU.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#ifdef BEAM_HAVE_RKNN
#include "rknn_api.h"
#endif

namespace beam {

struct TensorQ {
    std::vector<int> dims;   // NHWC / NCHW as reported
    int32_t zp = 0;
    float scale = 1.f;
    const int8_t* data = nullptr;
    size_t n = 0;
    float at(size_t i) const { return (float(data[i]) - float(zp)) * scale; }
};

class RknnModel {
public:
    ~RknnModel();
    bool load(const std::string& path);
    int in_w() const { return in_w_; }
    int in_h() const { return in_h_; }
    uint8_t* input() { return in_ptr_; }          // write RGB888 NHWC here (e.g. via RGA)
    int input_fd() const { return in_fd_; }       // DMA fd for RGA destination
    bool run();
    size_t n_outputs() const { return outs_.size(); }
    const TensorQ& out(size_t i) const { return outs_[i]; }

private:
#ifdef BEAM_HAVE_RKNN
    rknn_context ctx_ = 0;
    rknn_tensor_mem* in_mem_ = nullptr;
    std::vector<rknn_tensor_mem*> out_mem_;
#endif
    std::vector<TensorQ> outs_;
    uint8_t* in_ptr_ = nullptr;
    int in_fd_ = -1;
    int in_w_ = 0, in_h_ = 0;
};

}  // namespace beam
