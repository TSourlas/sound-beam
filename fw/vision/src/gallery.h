// Owner enrolment gallery: a handful of L2-normalised embeddings (visible + IR shots) stored on
// the Luckfox's own flash (/userdata/beam/owner.bin, mode 0600). Never transmitted.
#pragma once
#include <string>
#include <vector>

namespace beam {

class Gallery {
public:
    explicit Gallery(std::string path) : path_(std::move(path)) {}
    bool load();
    bool save() const;          // atomic: write tmp, fsync, rename
    void forget();              // overwrite with zeros, then unlink
    size_t size() const { return shots_.size(); }
    float best_similarity(const std::vector<float>& e) const;

    // Enrolment: "look at Beam for 5 s". Accept shots that are frontal (|yaw|,|pitch| < 20 deg),
    // sharp (face >= 60 px) and diverse (cosine to every accepted shot < 0.92); need 8, max 12.
    // Visible and IR shots are kept separately so night recognition has its own references.
    struct Shot { std::vector<float> e; bool ir; };
    bool offer(const std::vector<float>& e, bool ir, float yaw_deg, float pitch_deg, float face_px);
    bool enrol_complete() const { return pending_.size() >= 8; }
    void enrol_begin() { pending_.clear(); }
    bool enrol_commit();        // replaces the gallery with the pending shots
    size_t enrol_count() const { return pending_.size(); }

private:
    std::string path_;
    std::vector<Shot> shots_, pending_;
};

}  // namespace beam
