#include "gallery.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace beam {

static float dot(const std::vector<float>& a, const std::vector<float>& b)
{
    if (a.size() != b.size()) return -1.f;
    float s = 0;
    for (size_t i = 0; i < a.size(); i++) s += a[i] * b[i];
    return s;
}

// file: "BEAMGAL1" | u32 n | u32 dim | n x (u8 ir, dim x f32)
bool Gallery::load()
{
    FILE* f = std::fopen(path_.c_str(), "rb");
    if (!f) return false;
    char magic[8];
    uint32_t n = 0, dim = 0;
    bool ok = std::fread(magic, 1, 8, f) == 8 && std::string(magic, 8) == "BEAMGAL1" &&
              std::fread(&n, 4, 1, f) == 1 && std::fread(&dim, 4, 1, f) == 1 && n <= 64 && dim <= 1024;
    shots_.clear();
    for (uint32_t i = 0; ok && i < n; i++) {
        Shot s;
        uint8_t ir;
        s.e.resize(dim);
        ok = std::fread(&ir, 1, 1, f) == 1 && std::fread(s.e.data(), 4, dim, f) == dim;
        s.ir = ir != 0;
        if (ok) shots_.push_back(std::move(s));
    }
    std::fclose(f);
    return ok;
}

bool Gallery::save() const
{
    const std::string tmp = path_ + ".tmp";
    int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0600);
    if (fd < 0) return false;
    FILE* f = fdopen(fd, "wb");
    const uint32_t n = (uint32_t)shots_.size(), dim = n ? (uint32_t)shots_[0].e.size() : 0;
    std::fwrite("BEAMGAL1", 1, 8, f);
    std::fwrite(&n, 4, 1, f);
    std::fwrite(&dim, 4, 1, f);
    for (const auto& s : shots_) {
        const uint8_t ir = s.ir;
        std::fwrite(&ir, 1, 1, f);
        std::fwrite(s.e.data(), 4, dim, f);
    }
    std::fflush(f);
    fsync(fd);
    std::fclose(f);
    return std::rename(tmp.c_str(), path_.c_str()) == 0;
}

void Gallery::forget()
{
    for (auto& s : shots_) std::fill(s.e.begin(), s.e.end(), 0.f);
    save();
    std::remove(path_.c_str());
    shots_.clear();
}

float Gallery::best_similarity(const std::vector<float>& e) const
{
    float best = -1.f;
    for (const auto& s : shots_) best = std::max(best, dot(s.e, e));
    return best;
}

bool Gallery::offer(const std::vector<float>& e, bool ir, float yaw, float pitch, float face_px)
{
    if (pending_.size() >= 12 || std::fabs(yaw) > 20 || std::fabs(pitch) > 20 || face_px < 60) return false;
    for (const auto& s : pending_) if (dot(s.e, e) > 0.92f) return false;
    pending_.push_back({e, ir});
    return true;
}

bool Gallery::enrol_commit()
{
    if (!enrol_complete()) return false;
    shots_ = pending_;
    pending_.clear();
    return save();
}

}  // namespace beam
