#include "tracker.h"

#include <algorithm>
#include <cmath>

namespace beam {

float iou(const Box& a, const Box& b)
{
    const float ix = std::max(0.f, std::min(a.x1, b.x1) - std::max(a.x0, b.x0));
    const float iy = std::max(0.f, std::min(a.y1, b.y1) - std::max(a.y0, b.y0));
    const float in = ix * iy;
    const float un = a.w() * a.h() + b.w() * b.h() - in;
    return un > 0 ? in / un : 0.f;
}

static Box shift(const Box& b, float dx, float dy) { return Box{b.x0 + dx, b.y0 + dy, b.x1 + dx, b.y1 + dy}; }

// A face without a detected body (sitting at a desk, close up): synthesise a body box.
static Box body_from_face(const Box& f)
{
    const float w = f.w(), h = f.h();
    return Box{f.cx() - 1.5f * w, f.y0 - 0.3f * h, f.cx() + 1.5f * w, f.y1 + 5.0f * h};
}

static bool face_in_body(const Box& f, const Box& b)
{
    const float x = f.cx(), y = f.cy();
    return x > b.x0 && x < b.x1 && y > b.y0 - 0.1f * b.h() && y < b.y0 + 0.45f * b.h();
}

TrackerOutput Tracker::update(const std::vector<PersonDet>& persons, const std::vector<FaceDet>& faces, double t)
{
    const float dt = (float)std::max(1e-3, t - t_last_);
    t_last_ = t;

    // 1. bodies = person detections + faces that have no body
    struct Obs { Box box; int face = -1; };
    std::vector<Obs> obs;
    for (const auto& pd : persons) obs.push_back({pd.box, -1});
    for (int fi = 0; fi < (int)faces.size(); fi++) {
        int best = -1;
        float best_area = 0;
        for (int oi = 0; oi < (int)obs.size(); oi++)
            if (obs[oi].face < 0 && face_in_body(faces[fi].box, obs[oi].box) && obs[oi].box.w() * obs[oi].box.h() > best_area) {
                best = oi;
                best_area = obs[oi].box.w() * obs[oi].box.h();
            }
        if (best >= 0) obs[best].face = fi;
        else obs.push_back({body_from_face(faces[fi].box), fi});
    }

    // 2. greedy IoU association against constant-velocity predictions
    std::vector<Box> pred(tracks_.size());
    for (size_t k = 0; k < tracks_.size(); k++) pred[k] = shift(tracks_[k].box, tracks_[k].vx * dt, tracks_[k].vy * dt);
    std::vector<int> obs_track(obs.size(), -1), track_obs(tracks_.size(), -1);
    for (;;) {
        float best = p_.iou_assoc;
        int bo = -1, bt = -1;
        for (size_t o = 0; o < obs.size(); o++) {
            if (obs_track[o] >= 0) continue;
            for (size_t k = 0; k < tracks_.size(); k++) {
                if (track_obs[k] >= 0) continue;
                const float v = iou(obs[o].box, pred[k]);
                if (v > best) { best = v; bo = (int)o; bt = (int)k; }
            }
        }
        if (bo < 0) break;
        obs_track[bo] = bt;
        track_obs[bt] = bo;
    }
    for (size_t k = 0; k < tracks_.size(); k++) {
        Track& tr = tracks_[k];
        if (track_obs[k] < 0) { tr.box = pred[k]; continue; }
        const Box& b = obs[track_obs[k]].box;
        const float a = 0.5f;
        tr.vx = (1 - a) * tr.vx + a * (b.cx() - tr.box.cx()) / dt;
        tr.vy = (1 - a) * tr.vy + a * (b.cy() - tr.box.cy()) / dt;
        tr.box = b;
        tr.last_seen = t;
        tr.hits++;
    }
    for (size_t o = 0; o < obs.size(); o++)
        if (obs_track[o] < 0) {
            Track tr;
            tr.id = next_id_++;
            tr.box = obs[o].box;
            tr.last_seen = t;
            tr.hits = 1;
            tracks_.push_back(tr);
            track_obs.push_back((int)o);
            obs_track[o] = (int)tracks_.size() - 1;
        }

    // 3. identity evidence from faces
    for (size_t k = 0; k < tracks_.size(); k++) {
        Track& tr = tracks_[k];
        if (track_obs[k] < 0) continue;
        const int fi = obs[track_obs[k]].face;
        if (fi < 0 || faces[fi].sim < -0.5f) continue;
        const float s = faces[fi].sim;
        if (s >= p_.sim_hi) {
            tr.pos_votes = std::min(tr.pos_votes + 1, 3);
            tr.neg_votes = 0;
            tr.verified_since_touch = true;
            tr.last_face_t = t;
            tr.id_q = std::min(1.f, 0.5f + 0.5f * (s - p_.sim_hi) / (1 - p_.sim_hi) + 0.3f);
        } else if (s < p_.sim_lo) {
            tr.neg_votes = std::min(tr.neg_votes + 1, 3);
            tr.pos_votes = std::max(tr.pos_votes - 1, 0);
        }
    }

    // 4. ownership: claimed by face votes, revoked by contrary faces or by touching another track
    int owner_k = -1;
    for (size_t k = 0; k < tracks_.size(); k++) if (tracks_[k].id == owner_id_) owner_k = (int)k;
    if (owner_k >= 0 && tracks_[owner_k].neg_votes >= 2) { owner_id_ = -1; owner_k = -1; }
    if (owner_k >= 0) {
        Track& ow = tracks_[owner_k];
        for (size_t k = 0; k < tracks_.size(); k++)
            if ((int)k != owner_k && t - tracks_[k].last_seen < 0.2 && iou(ow.box, tracks_[k].box) > p_.iou_touch)
                ow.verified_since_touch = false;          // crossing: identity no longer trusted
    }
    // the best verified candidate (needs 2 positive votes; a fresh face match can move ownership)
    int cand = -1;
    for (size_t k = 0; k < tracks_.size(); k++) {
        const Track& tr = tracks_[k];
        if (tr.pos_votes >= 2 && tr.last_face_t >= t - 1e-6 && (cand < 0 || tr.id_q > tracks_[cand].id_q)) cand = (int)k;
    }
    if (cand >= 0) { owner_id_ = tracks_[cand].id; owner_k = cand; }

    // 5. drop stale tracks
    for (size_t k = 0; k < tracks_.size();) {
        if (t - tracks_[k].last_seen > p_.lost_s) {
            if (tracks_[k].id == owner_id_) owner_id_ = -1;
            tracks_.erase(tracks_.begin() + k);
            track_obs.erase(track_obs.begin() + k);
        } else {
            k++;
        }
    }
    owner_k = -1;
    for (size_t k = 0; k < tracks_.size(); k++) if (tracks_[k].id == owner_id_) owner_k = (int)k;

    // 6. output
    TrackerOutput out;
    out.n_people = 0;
    for (size_t k = 0; k < tracks_.size(); k++) if (track_obs[k] >= 0) out.n_people++;
    if (owner_k >= 0 && tracks_[owner_k].verified_since_touch && track_obs[owner_k] >= 0) {
        Track& ow = tracks_[owner_k];
        const int fi = obs[track_obs[owner_k]].face;
        const bool face_now = fi >= 0 && ow.last_face_t >= t - 1e-6;
        if (fi >= 0) {
            const auto& lm = faces[fi].lm.xy;   // face centre = mean of eye midpoint and nose
            out.u = (float)(0.5 * (0.5 * (lm[0] + lm[2]) + lm[4]));
            out.v = (float)(0.5 * (0.5 * (lm[1] + lm[3]) + lm[5]));
            out.face_index = fi;
        } else {
            out.u = ow.box.cx();
            out.v = ow.box.y0 + 0.10f * ow.box.h();
            out.from_body = true;
        }
        if (!face_now) ow.id_q *= std::exp(-dt / p_.idq_tau_s);
        out.id_q = ow.id_q;
        out.state = face_now ? OwnerState::Face : OwnerState::Track;
        t_owner_seen_ = t;
        last_u_ = out.u;
        last_v_ = out.v;
    } else if (t - t_owner_seen_ < p_.hold_report_s) {
        out.state = OwnerState::Lost;
        out.u = last_u_;
        out.v = last_v_;
    } else {
        out.state = out.n_people ? OwnerState::Others : OwnerState::Nobody;
    }
    return out;
}

}  // namespace beam
