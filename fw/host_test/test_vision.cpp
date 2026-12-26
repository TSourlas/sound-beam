// Host test for the Luckfox geometry and the owner-lock tracker (fw/vision/src).
#include <cmath>
#include <cstdio>
#include <vector>

#include "bearing.h"
#include "tracker.h"

extern "C" {
#include "beam_proto.h"
}

using namespace beam;
static int fails;
static void check(const char* what, double v, double lim)
{
    const bool ok = v <= lim;
    std::printf("  %-58s %10.4f (limit %.4f) %s\n", what, v, lim, ok ? "ok" : "FAIL");
    if (!ok) fails++;
}

// synthetic frontal face: eye spacing 63 mm, eye-mouth 70 mm, nose half-way, at distance d (m)
static FaceDet synth_face(const CameraModel& c, double u, double v, double d, double sim)
{
    const double s = c.fx / d;   // px per metre
    FaceDet f;
    const double io = 0.063 * s, em = 0.070 * s;
    f.lm.xy = {u - io / 2, v - em / 2, u + io / 2, v - em / 2, u, v, u - io / 3, v + em / 2, u + io / 3, v + em / 2};
    f.box = Box{(float)(u - 0.9 * io), (float)(v - 1.3 * em), (float)(u + 0.9 * io), (float)(v + 1.3 * em)};
    f.score = 0.9f;
    f.sim = (float)sim;
    return f;
}

int main()
{
    std::printf("beam vision test\n");
    CameraModel c = CameraModel::from_hfov(640, 480, 90.0);
    double az, el;
    pixel_to_bearing(c, c.cx, c.cy, &az, &el);
    check("bearing: principal point -> 0,0 (deg)", std::fabs(az) * 57.3 + std::fabs(el) * 57.3, 1e-9);
    pixel_to_bearing(c, c.w - 1, c.cy, &az, &el);
    check("bearing: right edge -> az = -HFOV/2 (deg error)", std::fabs(az * 180 / M_PI + 45.0), 0.1);
    pixel_to_bearing(c, c.cx, 0, &az, &el);
    check("bearing: top edge -> el > 0 (1 = ok)", el > 0 ? 0 : 1, 0);

    // distortion round trip
    CameraModel cd = c;
    cd.k1 = -0.28; cd.k2 = 0.09; cd.p1 = 0.001; cd.p2 = -0.0005;
    double x = 0.4, y = -0.25, r2 = x * x + y * y, rad = 1 + cd.k1 * r2 + cd.k2 * r2 * r2;
    double ud = cd.fx * (x * rad + 2 * cd.p1 * x * y + cd.p2 * (r2 + 2 * x * x)) + cd.cx;
    double vd = cd.fy * (y * rad + cd.p1 * (r2 + 2 * y * y) + 2 * cd.p2 * x * y) + cd.cy;
    double xn, yn;
    undistort(cd, ud, vd, &xn, &yn);
    check("undistort: round trip error (normalised)", std::hypot(xn - x, yn - y), 1e-6);

    // inverted mount: detections in the 180-deg image map back
    CameraModel ci = c;
    ci.rot_quadrant = 2;
    double u0, v0;
    rotate_back(ci, 100, 50, &u0, &v0);
    check("rotate_back: 180 deg (px error)", std::fabs(u0 - 539) + std::fabs(v0 - 429), 1e-9);

    // distance from landmarks
    for (double d : {0.8, 2.0, 4.0}) {
        FaceGeom g = face_geometry(c, synth_face(c, 300, 200, d, 0.9).lm);
        char msg[96];
        std::snprintf(msg, sizeof msg, "distance at %.1f m: relative error", d);
        check(msg, std::fabs(g.dist_m / d - 1), 0.03);
    }

    // ---------------- tracker: owner A and stranger B cross; A turns away during the crossing
    Tracker tr;
    int wrong_frames = 0, owner_frames_after = 0, lost_frames = 0;
    const double fps = 30;
    for (int k = 0; k < 150; k++) {
        double t = k / fps;
        double ua = 150 + 3.0 * k, ub = 500 - 3.0 * k;     // they cross around k = 58
        std::vector<PersonDet> P;
        std::vector<FaceDet> F;
        auto body = [](double u) { PersonDet p; p.box = Box{(float)(u - 45), 120.f, (float)(u + 45), 470.f}; p.score = 0.8f; return p; };
        P.push_back(body(ua));
        P.push_back(body(ub));
        const bool a_face = !(k >= 35 && k < 95);           // owner looks away for 2 s around the crossing
        if (a_face) F.push_back(synth_face(c, ua, 170, 2.0, 0.78));
        F.push_back(synth_face(c, ub, 170, 2.0, 0.12));     // stranger always visible, low similarity
        TrackerOutput o = tr.update(P, F, t);
        const bool reported = o.state == OwnerState::Face || o.state == OwnerState::Track;
        if (reported && std::fabs(o.u - ub) < 45 && std::fabs(o.u - ua) > 45) wrong_frames++;
        if (o.state == OwnerState::Lost) lost_frames++;
        if (k >= 100 && reported && std::fabs(o.u - ua) < 20) owner_frames_after++;
    }
    check("tracker: frames aimed at the stranger", wrong_frames, 0);
    check("tracker: owner re-acquired after crossing (frames missing of 50)", 50 - owner_frames_after, 2);
    std::printf("  (identity suspended -> hold for %d frames around the crossing)\n", lost_frames);

    // ---------------- tracker: owner alone, face lost (turns around) -> carried by the body track
    Tracker t2;
    int carried = 0;
    for (int k = 0; k < 90; k++) {
        std::vector<PersonDet> P;
        PersonDet p;
        p.box = Box{(float)(250 + k), 120.f, (float)(340 + k), 470.f};
        P.push_back(p);
        std::vector<FaceDet> F;
        if (k < 30) F.push_back(synth_face(c, 295 + k, 170, 2.0, 0.8));
        TrackerOutput o = t2.update(P, F, k / fps);
        if (k >= 30 && o.state == OwnerState::Track && o.from_body) carried++;
    }
    check("tracker: owner carried by body for 2 s without face (missing frames of 60)", 60 - carried, 0);

    // wire message packing
    beam_vis_track_t m{};
    m.az_cdeg = (int16_t)std::lround(-12.34 * 100);
    check("proto: VIS_TRACK body is 20 bytes", std::fabs((double)sizeof m - 20), 0);

    std::printf(fails ? "FAILED (%d)\n" : "all vision checks passed\n", fails);
    return fails != 0;
}
