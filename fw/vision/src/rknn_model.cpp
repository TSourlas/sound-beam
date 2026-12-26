#include "rknn_model.h"

#include <cstdio>
#include <fstream>

namespace beam {

#ifdef BEAM_HAVE_RKNN

RknnModel::~RknnModel()
{
    for (auto* m : out_mem_) rknn_destroy_mem(ctx_, m);
    if (in_mem_) rknn_destroy_mem(ctx_, in_mem_);
    if (ctx_) rknn_destroy(ctx_);
}

bool RknnModel::load(const std::string& path)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) { std::fprintf(stderr, "rknn: cannot open %s\n", path.c_str()); return false; }
    std::vector<char> blob((size_t)f.tellg());
    f.seekg(0);
    f.read(blob.data(), (std::streamsize)blob.size());
    if (rknn_init(&ctx_, blob.data(), (uint32_t)blob.size(), 0, nullptr) != RKNN_SUCC) return false;

    rknn_input_output_num io{};
    rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io, sizeof io);

    // input: native NHWC uint8 (the RV1106 NPU only takes int8/uint8 I/O, 4-D tensors)
    rknn_tensor_attr in{};
    in.index = 0;
    rknn_query(ctx_, RKNN_QUERY_NATIVE_INPUT_ATTR, &in, sizeof in);
    in.type = RKNN_TENSOR_UINT8;
    in.fmt = RKNN_TENSOR_NHWC;
    in_h_ = (int)in.dims[1];
    in_w_ = (int)in.dims[2];
    in_mem_ = rknn_create_mem(ctx_, in.size_with_stride);
    rknn_set_io_mem(ctx_, in_mem_, &in);
    in_ptr_ = (uint8_t*)in_mem_->virt_addr;
    in_fd_ = in_mem_->fd;

    for (uint32_t i = 0; i < io.n_output; i++) {
        rknn_tensor_attr a{};
        a.index = i;
        rknn_query(ctx_, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, &a, sizeof a);
        rknn_tensor_mem* m = rknn_create_mem(ctx_, a.size_with_stride);
        rknn_set_io_mem(ctx_, m, &a);
        out_mem_.push_back(m);
        TensorQ t;
        for (uint32_t d = 0; d < a.n_dims; d++) t.dims.push_back((int)a.dims[d]);
        t.zp = a.zp;
        t.scale = a.scale;
        t.data = (const int8_t*)m->virt_addr;
        t.n = a.n_elems;
        outs_.push_back(t);
    }
    return true;
}

bool RknnModel::run()
{
    rknn_mem_sync(ctx_, in_mem_, RKNN_MEMORY_SYNC_TO_DEVICE);
    if (rknn_run(ctx_, nullptr) != RKNN_SUCC) return false;
    for (auto* m : out_mem_) rknn_mem_sync(ctx_, m, RKNN_MEMORY_SYNC_FROM_DEVICE);
    return true;
}

#else  // host build: no NPU, the model wrapper is inert (unit tests do not use it)

RknnModel::~RknnModel() = default;
bool RknnModel::load(const std::string&) { return false; }
bool RknnModel::run() { return false; }

#endif

}  // namespace beam
