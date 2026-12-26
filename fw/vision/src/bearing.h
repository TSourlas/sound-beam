// Camera geometry: pixel -> bearing (az/el re boresight) and distance from face landmarks.
// Pure C++17, no platform dependencies (host-tested in fw/host_test/test_vision.cpp).
#pragma once
#include <array>

namespace beam {

struct CameraModel {
    int w = 640, h = 480;                  // processing resolution (after ISP scaling)
    double fx = 0, fy = 0, cx = 0, cy = 0; // pinhole intrinsics at that resolution
    double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;  // OpenCV radial/tangential model
    int rot_quadrant = 0;                  // image rotation applied before detection (mount)

    // Defaults from the lens HFOV until a checkerboard calibration is stored.
    static CameraModel from_hfov(int w, int h, double hfov_deg);
};

struct Landmarks5 {                        // RetinaFace order: eyeL, eyeR, nose, mouthL, mouthR (px)
    std::array<double, 10> xy{};
};

// Undistort a pixel to the normalised image plane (iterative inverse of the distortion model).
void undistort(const CameraModel& c, double u, double v, double* xn, double* yn);

// Bearing of a pixel in the *camera* frame: az positive to the left, el positive up (radians).
// Coordinates are in the un-rotated sensor image; see rotate_back().
void pixel_to_bearing(const CameraModel& c, double u, double v, double* az, double* el);

// Map a point found in the rotated detection image back to sensor coordinates.
void rotate_back(const CameraModel& c, double ur, double vr, double* u, double* v);

struct FaceGeom {
    double dist_m = 0;      // 0 = unknown
    double quality = 0;     // 0..1
    double yaw_deg = 0, pitch_deg = 0;
    double face_h_rad = 0;  // angular height eye-line -> mouth-line x 2 (approx face height)
};

// Distance from the eye spacing corrected for head yaw, cross-checked with the eye-mouth
// distance (population means 63 mm and 70 mm; per-owner scale refined at enrolment).
FaceGeom face_geometry(const CameraModel& c, const Landmarks5& lm, double owner_scale = 1.0);

}  // namespace beam
