// Owner-locked multi-person tracker. Pure C++17 (host-tested).
//
// Identity comes only from face matches; the tracker carries it between face sightings on the
// same body track. It never hands the identity to another person: when the owner's track
// touches another track, the identity is suspended (state OWNER_LOST, the head holds) until a
// face on some track matches the owner again.
#pragma once
#include <vector>

#include "bearing.h"

namespace beam {

struct Box {
    float x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    float w() const { return x1 - x0; }
    float h() const { return y1 - y0; }
    float cx() const { return 0.5f * (x0 + x1); }
    float cy() const { return 0.5f * (y0 + y1); }
};
float iou(const Box& a, const Box& b);

struct PersonDet {
    Box box;
    float score = 0;
};

struct FaceDet {
    Box box;
    Landmarks5 lm;
    float score = 0;
    float sim = -1;          // cosine similarity to the owner gallery (max over shots); < -0.5 = not computed
};

struct TrackerParams {
    float sim_hi = 0.55f;    // owner match (MobileFaceNet/ArcFace cosine; tune on enrolment data)
    float sim_lo = 0.35f;    // clearly someone else
    float iou_assoc = 0.25f;
    float iou_touch = 0.10f; // owner track touching another track -> suspend identity
    float lost_s = 0.7f;     // track dropped after this long unseen
    float hold_report_s = 10.f;
    float idq_tau_s = 3.0f;  // identity confidence decay while carried by the body track
};

enum class OwnerState { None, Face, Track, Lost, Others, Nobody };

struct TrackerOutput {
    OwnerState state = OwnerState::Nobody;
    bool from_body = false;
    float u = 0, v = 0;      // aim pixel (detection-image coordinates)
    float id_q = 0;          // 0..1
    int n_people = 0;
    bool facing = false;
    int face_index = -1;     // index into the faces vector when the owner's face was used
};

class Tracker {
public:
    explicit Tracker(TrackerParams p = {}) : p_(p) {}
    TrackerOutput update(const std::vector<PersonDet>& persons, const std::vector<FaceDet>& faces, double t_s);
    void reset() { tracks_.clear(); owner_id_ = -1; }

private:
    struct Track {
        int id;
        Box box;
        float vx = 0, vy = 0;
        double last_seen = 0;
        int hits = 0;
        int pos_votes = 0, neg_votes = 0;
        bool verified_since_touch = true;
        double last_face_t = -1e9;
        float id_q = 0;
    };
    TrackerParams p_;
    std::vector<Track> tracks_;
    int next_id_ = 1;
    int owner_id_ = -1;
    double t_last_ = 0, t_owner_seen_ = -1e9;
    float last_u_ = 0, last_v_ = 0;
};

}  // namespace beam
