#include "camera.h"

#include <cstdio>
#include <ctime>

#ifdef BEAM_HAVE_RKMPI
#include "rk_mpi_mb.h"
#include "rk_mpi_sys.h"
#include "rk_mpi_vi.h"
#include "sample_comm.h"   // SAMPLE_COMM_ISP_* from the Luckfox SDK (rkaiq bring-up)
#endif

namespace beam {

static uint64_t now_us()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

#ifdef BEAM_HAVE_RKMPI

bool Camera::open(int w, int h, int fps)
{
    w_ = w;
    h_ = h;
    // ISP (rkaiq) with the SC3336 IQ file; no IR-cut: AWB is locked to a neutral gain when the
    // scene is dark so IR frames do not swing colour.
    if (SAMPLE_COMM_ISP_Init(0, RK_AIQ_WORKING_MODE_NORMAL, RK_FALSE, "/etc/iqfiles") != RK_SUCCESS) return false;
    SAMPLE_COMM_ISP_Run(0);
    SAMPLE_COMM_ISP_SetFrameRate(0, fps);
    if (RK_MPI_SYS_Init() != RK_SUCCESS) return false;

    VI_DEV_ATTR_S dev{};
    RK_MPI_VI_SetDevAttr(0, &dev);
    RK_MPI_VI_EnableDev(0);
    VI_DEV_BIND_PIPE_S bind{};
    bind.u32Num = 1;
    bind.PipeId[0] = 0;
    RK_MPI_VI_SetDevBindPipe(0, &bind);

    VI_CHN_ATTR_S ch{};
    ch.stIspOpt.u32BufCount = 3;
    ch.stIspOpt.enMemoryType = VI_V4L2_MEMORY_TYPE_DMABUF;
    ch.stSize.u32Width = (RK_U32)w;
    ch.stSize.u32Height = (RK_U32)h;
    ch.enPixelFormat = RK_FMT_RGB888;
    ch.u32Depth = 2;
    RK_MPI_VI_SetChnAttr(0, 0, &ch);
    if (RK_MPI_VI_EnableChn(0, 0) != RK_SUCCESS) return false;
    on_ = true;
    return true;
}

void Camera::close()
{
    RK_MPI_VI_DisableChn(0, 0);
    RK_MPI_VI_DisableDev(0);
    SAMPLE_COMM_ISP_Stop(0);
    RK_MPI_SYS_Exit();
    on_ = false;
}

bool Camera::grab(Frame& f, int timeout_ms)
{
    if (!on_) return false;
    auto* vf = new VIDEO_FRAME_INFO_S{};
    if (RK_MPI_VI_GetChnFrame(0, 0, vf, timeout_ms) != RK_SUCCESS) { delete vf; return false; }
    f.rgb = (const uint8_t*)RK_MPI_MB_Handle2VirAddr(vf->stVFrame.pMbBlk);
    f.dma_fd = RK_MPI_MB_Handle2Fd(vf->stVFrame.pMbBlk);
    f.w = (int)vf->stVFrame.u32Width;
    f.h = (int)vf->stVFrame.u32Height;
    f.stride = (int)vf->stVFrame.u32VirWidth * 3;
    f.t_capture_us = vf->stVFrame.u64PTS ? vf->stVFrame.u64PTS : now_us();
    // AE state for the darkness estimate (rkaiq exposure info)
    Uapi_ExpQueryInfo_t q{};
    if (SAMPLE_COMM_ISP_QueryExpInfo(0, &q) == RK_SUCCESS) {
        f.exposure_ms = q.CurExpInfo.LinearExp.exp_real_params.integration_time * 1000.f;
        f.gain = q.CurExpInfo.LinearExp.exp_real_params.analog_gain;
    }
    f.priv = vf;
    return true;
}

void Camera::release(Frame& f)
{
    auto* vf = (VIDEO_FRAME_INFO_S*)f.priv;
    if (vf) {
        RK_MPI_VI_ReleaseChnFrame(0, 0, vf);
        delete vf;
    }
    f = Frame{};
}

void Camera::set_streaming(bool on)
{
    if (on == on_) return;
    if (on) open(w_, h_, 30);
    else close();
}

#else  // host stub

bool Camera::open(int w, int h, int) { w_ = w; h_ = h; on_ = false; return false; }
void Camera::close() { on_ = false; }
bool Camera::grab(Frame&, int) { (void)now_us; return false; }
void Camera::release(Frame& f) { f = Frame{}; }
void Camera::set_streaming(bool on) { on_ = on && false; }

#endif

}  // namespace beam
