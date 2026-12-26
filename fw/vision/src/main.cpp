// beam-vision: the Luckfox Pico Max (RV1106G3) application.
//
//   camera 640x480 RGB -> [rotate for the mount] -> RetinaFace 640x640 (every frame)
//                                                -> YOLOv5n person 320x320 (every 2nd frame)
//   faces -> 5-point alignment -> MobileFaceNet/FaceNet embedding -> cosine vs owner gallery
//   -> owner-lock tracker -> bearing (intrinsics) + distance (landmarks) -> VIS_TRACK @ 30 Hz
//
// Privacy by construction: the board has no network interface configured (the Buildroot image
// is built without Wi-Fi/Ethernet/USB-gadget networking), this process only writes the
// beam_proto.h message types to the UART, and images never leave DMA buffers.
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "bearing.h"
#include "camera.h"
#include "gallery.h"
#include "models.h"
#include "tracker.h"
#include "uart_link.h"

#ifdef BEAM_HAVE_RGA
#include "im2d.h"
#include "rga.h"
#endif

using namespace beam;

namespace {

volatile sig_atomic_t g_stop = 0;
void on_sig(int) { g_stop = 1; }

uint64_t now_us()
{
    return (uint64_t)std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Config {
    const char* uart = "/dev/ttyS3";
    const char* face_model = "/oem/beam/retinaface_640.rknn";
    const char* embed_model = "/oem/beam/mobilefacenet_112.rknn";
    const char* person_model = "/oem/beam/yolov5n_person_320.rknn";
    const char* gallery = "/userdata/beam/owner.bin";
    const char* calib = "/userdata/beam/camera.txt";   // fx fy cx cy k1 k2 p1 p2 k3
    double hfov_deg = 92.0;                             // SC3336 module default lens (verify)
    float dark_on = 40.f, dark_off = 20.f;              // exposure_ms x gain hysteresis
};

// Letterbox an RGB frame into a model input (RGA when available, else nearest-neighbour CPU).
Letterbox preprocess(const Frame& f, RknnModel& m, int rot_quadrant)
{
    const int mw = m.in_w(), mh = m.in_h();
    const bool swap = rot_quadrant & 1;
    const int fw = swap ? f.h : f.w, fh = swap ? f.w : f.h;
    Letterbox lb = Letterbox::fit(fw, fh, mw, mh);
#ifdef BEAM_HAVE_RGA
    rga_buffer_t src = wrapbuffer_fd(f.dma_fd, f.w, f.h, RK_FORMAT_RGB_888);
    rga_buffer_t dst = wrapbuffer_fd(m.input_fd(), mw, mh, RK_FORMAT_RGB_888);
    imfill(dst, {0, 0, mw, mh}, 0x00727272);
    im_rect dr = {(int)lb.pad_x, (int)lb.pad_y, (int)std::lround(fw * lb.scale), (int)std::lround(fh * lb.scale)};
    int rot = rot_quadrant == 1 ? IM_HAL_TRANSFORM_ROT_90 : rot_quadrant == 2 ? IM_HAL_TRANSFORM_ROT_180
              : rot_quadrant == 3 ? IM_HAL_TRANSFORM_ROT_270 : 0;
    improcess(src, dst, {}, {0, 0, f.w, f.h}, dr, {}, rot);
#else
    uint8_t* d = m.input();
    std::memset(d, 114, (size_t)mw * mh * 3);
    for (int y = 0; y < mh; y++)
        for (int x = 0; x < mw; x++) {
            const int xr = (int)((x - lb.pad_x) / lb.scale), yr = (int)((y - lb.pad_y) / lb.scale);
            if (xr < 0 || yr < 0 || xr >= fw || yr >= fh) continue;
            int sx = xr, sy = yr;               // rotated -> sensor coordinates
            switch (rot_quadrant & 3) {
            case 1: sx = yr; sy = f.h - 1 - xr; break;
            case 2: sx = f.w - 1 - xr; sy = f.h - 1 - yr; break;
            case 3: sx = f.w - 1 - yr; sy = xr; break;
            default: break;
            }
            std::memcpy(d + ((size_t)y * mw + x) * 3, f.rgb + (size_t)sy * f.stride + sx * 3, 3);
        }
#endif
    return lb;
}

int16_t cdeg(double rad) { return (int16_t)std::clamp(std::lround(rad * 18000.0 / M_PI), -32000L, 32000L); }

}  // namespace

int main(int argc, char** argv)
{
    Config cfg;
    if (argc > 1) cfg.uart = argv[1];
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    UartLink link;
    if (!link.open(cfg.uart)) { std::perror("uart"); return 1; }
    beam_hello_t hello{BEAM_PROTO_VERSION, 3, 0, 1, 0, 0, 0};
    link.send(MSG_HELLO, &hello, sizeof hello);

    RknnModel face_m, embed_m, person_m;
    const bool models_ok = face_m.load(cfg.face_model) && embed_m.load(cfg.embed_model);
    const bool person_ok = person_m.load(cfg.person_model);
    Gallery gallery(cfg.gallery);
    gallery.load();

    CameraModel cam = CameraModel::from_hfov(640, 480, cfg.hfov_deg);
    if (FILE* f = std::fopen(cfg.calib, "r")) {
        if (std::fscanf(f, "%lf %lf %lf %lf %lf %lf %lf %lf %lf", &cam.fx, &cam.fy, &cam.cx, &cam.cy,
                        &cam.k1, &cam.k2, &cam.p1, &cam.p2, &cam.k3) != 9)
            cam = CameraModel::from_hfov(640, 480, cfg.hfov_deg);
        std::fclose(f);
    }

    Camera camera;
    bool privacy = false, enrolling = false, dark = false, ir_on = false;
    camera.open(640, 480, 30);
    Tracker tracker;
    std::vector<PersonDet> persons;   // refreshed every 2nd frame, reused in between
    uint16_t frame_no = 0;
    uint64_t t_status = 0, t_priv = 0, fps_t0 = now_us();
    int fps_n = 0;
    float fps = 0;

    while (!g_stop) {
        // ---------------- commands from the RP2350
        beam_msg_t msg;
        while (link.poll(&msg)) {
            if (msg.type == MSG_VIS_CMD && msg.len >= sizeof(beam_vis_cmd_t)) {
                beam_vis_cmd_t c;
                std::memcpy(&c, msg.body, sizeof c);
                switch (c.cmd) {
                case VIS_CMD_PRIVACY: privacy = true; camera.set_streaming(false); tracker.reset(); break;
                case VIS_CMD_RUN: privacy = false; camera.set_streaming(true); break;
                case VIS_CMD_ENROL_START: enrolling = true; gallery.enrol_begin(); break;
                case VIS_CMD_ENROL_CANCEL: enrolling = false; break;
                case VIS_CMD_FORGET_OWNER: gallery.forget(); tracker.reset(); break;
                case VIS_CMD_SET_MOUNT: cam.rot_quadrant = c.arg & 3; tracker.reset(); break;
                case VIS_CMD_SHUTDOWN: g_stop = 1; break;
                default: break;
                }
            } else if (msg.type == MSG_VIS_HEAD && msg.len >= sizeof(beam_vis_head_t)) {
                beam_vis_head_t h;
                std::memcpy(&h, msg.body, sizeof h);
                ir_on = h.ir_on;
                cam.rot_quadrant = h.rot_quadrant & 3;
            }
        }

        // ---------------- privacy: sensor stopped, report at 2 Hz
        if (privacy || !models_ok) {
            if (now_us() - t_priv > 500000) {
                beam_vis_track_t t{};
                t.frame = frame_no++;
                t.state = privacy ? VIS_ST_PRIVACY : VIS_ST_FAULT;
                link.send(MSG_VIS_TRACK, &t, sizeof t);
                t_priv = now_us();
            }
            usleep(20000);
            continue;
        }

        Frame fr;
        if (!camera.grab(fr, 100)) continue;
        const uint64_t t_cap = fr.t_capture_us;

        // darkness with hysteresis -> ask the RP2350 for IR
        const float dk = Camera::darkness(fr);
        if (!dark && dk > cfg.dark_on) dark = true;
        if (dark && dk < cfg.dark_off * (ir_on ? 0.25f : 1.f)) dark = false;

        // ---------------- detection
        Letterbox lb = preprocess(fr, face_m, cam.rot_quadrant);
        face_m.run();
        std::vector<FaceDet> faces = retinaface_decode(face_m.out(0), face_m.out(1), face_m.out(2), face_m.in_w(), face_m.in_h(), lb);
        if (person_ok && (frame_no & 1) == 0) {
            Letterbox lbp = preprocess(fr, person_m, cam.rot_quadrant);
            person_m.run();
            persons = yolov5_person_decode(person_m, lbp);
        }

        // ---------------- identity: embed the 3 largest faces (rotated-image coordinates)
        std::sort(faces.begin(), faces.end(), [](const FaceDet& a, const FaceDet& b) { return a.box.w() > b.box.w(); });
        for (size_t i = 0; i < faces.size() && i < 3; i++) {
            Landmarks5 lm_sensor;           // landmarks back in sensor coordinates for warping
            for (int k = 0; k < 5; k++) rotate_back(cam, faces[i].lm.xy[2 * k], faces[i].lm.xy[2 * k + 1], &lm_sensor.xy[2 * k], &lm_sensor.xy[2 * k + 1]);
            align_face_112(fr.rgb, fr.w, fr.h, fr.stride, lm_sensor, embed_m.input(), 112 * 3);
            if (!embed_m.run()) continue;
            std::vector<float> e = embedding_from(embed_m.out(0));
            faces[i].sim = gallery.size() ? gallery.best_similarity(e) : -1.f;
            if (enrolling && i == 0) {
                FaceGeom g = face_geometry(cam, faces[0].lm);
                gallery.offer(e, ir_on, (float)g.yaw_deg, (float)g.pitch_deg, faces[0].box.w());
                beam_vis_enrol_t ep{1, (uint8_t)gallery.enrol_count(), 8, (uint8_t)(faces.size() > 1 ? 4 : 0)};
                if (gallery.enrol_complete()) {
                    ep.phase = gallery.enrol_commit() ? 2 : 3;
                    enrolling = false;
                    tracker.reset();
                }
                link.send(MSG_VIS_ENROL, &ep, sizeof ep);
            }
        }

        // ---------------- tracking + geometry
        TrackerOutput o = tracker.update(persons, faces, t_cap * 1e-6);
        beam_vis_track_t t{};
        t.frame = frame_no++;
        t.n_people = (uint8_t)std::min(o.n_people, 255);
        t.flags = (uint8_t)((ir_on ? VIS_F_IR_ON : 0) | (dark ? VIS_F_DARK : 0) | (o.n_people > 1 ? VIS_F_MULTI : 0) |
                            (o.from_body ? VIS_F_FROM_BODY : 0));
        switch (o.state) {
        case OwnerState::Face: t.state = VIS_ST_OWNER_FACE; break;
        case OwnerState::Track: t.state = VIS_ST_OWNER_TRACK; break;
        case OwnerState::Lost: t.state = VIS_ST_OWNER_LOST; break;
        case OwnerState::Others: t.state = VIS_ST_OTHERS; break;
        default: t.state = VIS_ST_NOBODY; break;
        }
        if (!gallery.size()) t.state = enrolling ? VIS_ST_ENROL : VIS_ST_NO_OWNER;
        if (o.state == OwnerState::Face || o.state == OwnerState::Track || o.state == OwnerState::Lost) {
            double u, v, az, el;
            rotate_back(cam, o.u, o.v, &u, &v);
            pixel_to_bearing(cam, u, v, &az, &el);
            t.az_cdeg = cdeg(az);
            t.el_cdeg = cdeg(el);
            t.id_q = (uint8_t)std::lround(255.f * std::clamp(o.id_q, 0.f, 1.f));
            if (o.face_index >= 0) {
                FaceGeom g = face_geometry(cam, faces[o.face_index].lm);
                t.dist_mm = (uint16_t)std::clamp(std::lround(g.dist_m * 1000), 0L, 65000L);
                t.dist_q = (uint8_t)std::lround(255 * g.quality);
                t.face_h_cdeg = (uint16_t)cdeg(g.face_h_rad);
                t.yaw_deg = (int8_t)std::clamp(std::lround(g.yaw_deg), -127L, 127L);
                t.pitch_deg = (int8_t)std::clamp(std::lround(g.pitch_deg), -127L, 127L);
                if (std::fabs(g.yaw_deg) < 20 && std::fabs(g.pitch_deg) < 20) t.flags |= VIS_F_FACING;
            }
        }
        t.age_us_div8 = (uint16_t)std::min<uint64_t>((now_us() - t_cap) / 8, 65535);
        link.send(MSG_VIS_TRACK, &t, sizeof t);
        camera.release(fr);

        // ---------------- status at 1 Hz
        fps_n++;
        if (now_us() - fps_t0 > 1000000) { fps = fps_n * 1e6f / (float)(now_us() - fps_t0); fps_n = 0; fps_t0 = now_us(); }
        if (now_us() - t_status > 1000000) {
            beam_vis_status_t s{};
            s.fps_x4 = (uint8_t)std::min(255.f, fps * 4);
            s.enrolled = (uint8_t)gallery.size();
            s.cam_ok = camera.streaming();
            s.lux_est = (uint16_t)std::min(65535.f, 1000.f / std::max(dk, 0.01f));
            link.send(MSG_VIS_STATUS, &s, sizeof s);
            t_status = now_us();
        }
    }
    camera.close();
    return 0;
}
