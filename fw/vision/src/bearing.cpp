#include "bearing.h"

#include <algorithm>
#include <cmath>

namespace beam {

CameraModel CameraModel::from_hfov(int w, int h, double hfov_deg)
{
    CameraModel c;
    c.w = w;
    c.h = h;
    c.fx = c.fy = (w / 2.0) / std::tan(hfov_deg * M_PI / 360.0);
    c.cx = (w - 1) / 2.0;
    c.cy = (h - 1) / 2.0;
    return c;
}

void undistort(const CameraModel& c, double u, double v, double* xn, double* yn)
{
    const double xd = (u - c.cx) / c.fx, yd = (v - c.cy) / c.fy;
    double x = xd, y = yd;
    for (int i = 0; i < 8; i++) {
        const double r2 = x * x + y * y;
        const double rad = 1 + c.k1 * r2 + c.k2 * r2 * r2 + c.k3 * r2 * r2 * r2;
        const double dx = 2 * c.p1 * x * y + c.p2 * (r2 + 2 * x * x);
        const double dy = c.p1 * (r2 + 2 * y * y) + 2 * c.p2 * x * y;
        x = (xd - dx) / rad;
        y = (yd - dy) / rad;
    }
    *xn = x;
    *yn = y;
}

void pixel_to_bearing(const CameraModel& c, double u, double v, double* az, double* el)
{
    double x, y;
    undistort(c, u, v, &x, &y);
    // camera frame: x right, y down, z forward  ->  Beam head frame: forward, left (+az), up (+el)
    *az = std::atan2(-x, 1.0);
    *el = std::atan2(-y, std::hypot(1.0, x));
}

void rotate_back(const CameraModel& c, double ur, double vr, double* u, double* v)
{
    switch (c.rot_quadrant & 3) {
    case 0: *u = ur; *v = vr; break;
    case 1: *u = vr; *v = c.h - 1 - ur; break;          // detection image rotated 90 deg CW
    case 2: *u = c.w - 1 - ur; *v = c.h - 1 - vr; break;
    default: *u = c.w - 1 - vr; *v = ur; break;         // 270 deg CW
    }
}

FaceGeom face_geometry(const CameraModel& c, const Landmarks5& lm, double owner_scale)
{
    FaceGeom g;
    const auto& p = lm.xy;
    const double exl = p[0], eyl = p[1], exr = p[2], eyr = p[3], nx = p[4], ny = p[5];
    const double mxm = 0.5 * (p[6] + p[8]), mym = 0.5 * (p[7] + p[9]);
    const double emx = 0.5 * (exl + exr), emy = 0.5 * (eyl + eyr);
    const double io = std::hypot(exr - exl, eyr - eyl);
    const double em = std::hypot(mxm - emx, mym - emy);
    if (io < 4 || em < 4) return g;

    // yaw from the nose offset along the eye line, pitch from where the nose sits between the
    // eye line and the mouth line (0.5 neutral)
    const double s = std::clamp(2.0 * ((nx - emx) * (exr - exl) + (ny - emy) * (eyr - eyl)) / (io * io), -0.95, 0.95);
    const double yaw = std::asin(s);
    const double t = ((nx - emx) * (mxm - emx) + (ny - emy) * (mym - emy)) / (em * em);
    const double pitch = std::clamp((t - 0.5) * 1.6, -0.9, 0.9);
    g.yaw_deg = yaw * 180 / M_PI;
    g.pitch_deg = pitch * 180 / M_PI;

    const double f = 0.5 * (c.fx + c.fy);
    const double a_io = io / f / std::max(0.3, std::cos(yaw));
    const double a_em = em / f / std::max(0.3, std::cos(pitch));
    const double d1 = 0.063 * owner_scale / a_io;
    const double d2 = 0.070 * owner_scale / a_em;
    const double w1 = std::cos(yaw), w2 = std::cos(pitch);
    g.dist_m = std::exp((w1 * std::log(d1) + w2 * std::log(d2)) / (w1 + w2));
    g.quality = std::exp(-3.0 * std::fabs(std::log(d1 / d2))) * std::min(1.0, io / 20.0);
    g.face_h_rad = 2.6 * em / f;
    return g;
}

}  // namespace beam
