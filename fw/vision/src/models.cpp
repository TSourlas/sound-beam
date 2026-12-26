#include "models.h"

#include <algorithm>
#include <cmath>

namespace beam {

Letterbox Letterbox::fit(int w, int h, int mw, int mh)
{
    Letterbox lb;
    lb.scale = std::min((float)mw / w, (float)mh / h);
    lb.pad_x = 0.5f * (mw - w * lb.scale);
    lb.pad_y = 0.5f * (mh - h * lb.scale);
    return lb;
}

template <class T>
std::vector<T> nms(std::vector<T> v, float thr, float (*score)(const T&), const Box& (*box)(const T&))
{
    std::sort(v.begin(), v.end(), [&](const T& a, const T& b) { return score(a) > score(b); });
    std::vector<T> keep;
    for (const auto& d : v) {
        bool ok = true;
        for (const auto& k : keep) if (iou(box(d), box(k)) > thr) { ok = false; break; }
        if (ok) keep.push_back(d);
    }
    return keep;
}

static float face_score(const FaceDet& f) { return f.score; }
static const Box& face_box(const FaceDet& f) { return f.box; }
static float person_score(const PersonDet& p) { return p.score; }
static const Box& person_box(const PersonDet& p) { return p.box; }

std::vector<FaceDet> retinaface_decode(const TensorQ& loc, const TensorQ& conf, const TensorQ& landm,
                                       int in_w, int in_h, const Letterbox& lb, float score_thr, float nms_iou)
{
    static const int steps[3] = {8, 16, 32};
    static const int min_sizes[3][2] = {{16, 32}, {64, 128}, {256, 512}};
    const float v0 = 0.1f, v1 = 0.2f;
    std::vector<FaceDet> out;
    size_t idx = 0;
    for (int s = 0; s < 3; s++) {
        const int fh = (int)std::ceil((float)in_h / steps[s]), fw = (int)std::ceil((float)in_w / steps[s]);
        for (int i = 0; i < fh; i++)
            for (int j = 0; j < fw; j++)
                for (int a = 0; a < 2; a++, idx++) {
                    if (2 * idx + 1 >= conf.n) return out;
                    const float sc = conf.at(2 * idx + 1);
                    if (sc < score_thr) continue;
                    const float pcx = (j + 0.5f) * steps[s] / in_w, pcy = (i + 0.5f) * steps[s] / in_h;
                    const float pw = (float)min_sizes[s][a] / in_w, ph = (float)min_sizes[s][a] / in_h;
                    const float cx = pcx + loc.at(4 * idx) * v0 * pw, cy = pcy + loc.at(4 * idx + 1) * v0 * ph;
                    const float w = pw * std::exp(loc.at(4 * idx + 2) * v1), h = ph * std::exp(loc.at(4 * idx + 3) * v1);
                    FaceDet f;
                    f.score = sc;
                    f.box = Box{lb.to_img_x((cx - w / 2) * in_w), lb.to_img_y((cy - h / 2) * in_h),
                                lb.to_img_x((cx + w / 2) * in_w), lb.to_img_y((cy + h / 2) * in_h)};
                    for (int k = 0; k < 5; k++) {
                        f.lm.xy[2 * k] = lb.to_img_x((pcx + landm.at(10 * idx + 2 * k) * v0 * pw) * in_w);
                        f.lm.xy[2 * k + 1] = lb.to_img_y((pcy + landm.at(10 * idx + 2 * k + 1) * v0 * ph) * in_h);
                    }
                    out.push_back(f);
                }
    }
    return nms<FaceDet>(out, nms_iou, face_score, face_box);
}

std::vector<PersonDet> yolov5_person_decode(const RknnModel& m, const Letterbox& lb, float score_thr, float nms_iou)
{
    static const float anchors[3][6] = {{10, 13, 16, 30, 33, 23}, {30, 61, 62, 45, 59, 119}, {116, 90, 156, 198, 373, 326}};
    static const int strides[3] = {8, 16, 32};
    std::vector<PersonDet> out;
    for (size_t h = 0; h < m.n_outputs() && h < 3; h++) {
        const TensorQ& t = m.out(h);                 // native NHWC: [1, H, W, 3*85]
        if (t.dims.size() < 4) continue;
        const int H = t.dims[1], W = t.dims[2], C = t.dims[3];
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                for (int a = 0; a < 3; a++) {
                    const size_t b = ((size_t)y * W + x) * C + (size_t)a * 85;
                    const auto sig = [](float v) { return 1.f / (1.f + std::exp(-v)); };
                    const float obj = sig(t.at(b + 4));
                    if (obj < score_thr) continue;
                    const float sc = obj * sig(t.at(b + 5));    // class 0 = person
                    if (sc < score_thr) continue;
                    const float cx = (sig(t.at(b)) * 2 - 0.5f + x) * strides[h];
                    const float cy = (sig(t.at(b + 1)) * 2 - 0.5f + y) * strides[h];
                    const float bw = std::pow(sig(t.at(b + 2)) * 2, 2.f) * anchors[h][2 * a];
                    const float bh = std::pow(sig(t.at(b + 3)) * 2, 2.f) * anchors[h][2 * a + 1];
                    PersonDet p;
                    p.score = sc;
                    p.box = Box{lb.to_img_x(cx - bw / 2), lb.to_img_y(cy - bh / 2), lb.to_img_x(cx + bw / 2), lb.to_img_y(cy + bh / 2)};
                    out.push_back(p);
                }
    }
    return nms<PersonDet>(out, nms_iou, person_score, person_box);
}

void align_face_112(const uint8_t* rgb, int w, int h, int stride, const Landmarks5& lm, uint8_t* dst, int dst_stride)
{
    // ArcFace 112x112 reference landmarks
    static const float ref[10] = {38.2946f, 51.6963f, 73.5318f, 51.5014f, 56.0252f, 71.7366f, 41.5493f, 92.3655f, 70.7299f, 92.2041f};
    // least-squares similarity transform src -> ref (Umeyama, 2-D closed form)
    float sx = 0, sy = 0, rx = 0, ry = 0;
    for (int k = 0; k < 5; k++) { sx += (float)lm.xy[2 * k]; sy += (float)lm.xy[2 * k + 1]; rx += ref[2 * k]; ry += ref[2 * k + 1]; }
    sx /= 5; sy /= 5; rx /= 5; ry /= 5;
    float a = 0, b = 0, ss = 0;
    for (int k = 0; k < 5; k++) {
        const float px = (float)lm.xy[2 * k] - sx, py = (float)lm.xy[2 * k + 1] - sy;
        const float qx = ref[2 * k] - rx, qy = ref[2 * k + 1] - ry;
        a += px * qx + py * qy;
        b += px * qy - py * qx;
        ss += px * px + py * py;
    }
    a /= ss; b /= ss;                                   // ref = [a -b; b a] * src + t
    const float tx = rx - (a * sx - b * sy), ty = ry - (b * sx + a * sy);
    // inverse map for sampling: src = M^-1 (ref - t)
    const float det = a * a + b * b;
    const float ia = a / det, ib = -b / det;
    for (int y = 0; y < 112; y++)
        for (int x = 0; x < 112; x++) {
            const float u = ia * (x - tx) - ib * (y - ty), v = ib * (x - tx) + ia * (y - ty);
            const int x0 = (int)std::floor(u), y0 = (int)std::floor(v);
            const float fx = u - x0, fy = v - y0;
            uint8_t* o = dst + y * dst_stride + x * 3;
            if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) { o[0] = o[1] = o[2] = 0; continue; }
            for (int c = 0; c < 3; c++) {
                const float p00 = rgb[y0 * stride + x0 * 3 + c], p01 = rgb[y0 * stride + (x0 + 1) * 3 + c];
                const float p10 = rgb[(y0 + 1) * stride + x0 * 3 + c], p11 = rgb[(y0 + 1) * stride + (x0 + 1) * 3 + c];
                o[c] = (uint8_t)std::lround((p00 * (1 - fx) + p01 * fx) * (1 - fy) + (p10 * (1 - fx) + p11 * fx) * fy);
            }
        }
}

std::vector<float> embedding_from(const TensorQ& out)
{
    std::vector<float> e(out.n);
    double s = 0;
    for (size_t i = 0; i < out.n; i++) { e[i] = out.at(i); s += (double)e[i] * e[i]; }
    const float inv = s > 0 ? (float)(1.0 / std::sqrt(s)) : 0.f;
    for (auto& v : e) v *= inv;
    return e;
}

float cosine(const std::vector<float>& a, const std::vector<float>& b)
{
    if (a.size() != b.size() || a.empty()) return -1.f;
    double s = 0;
    for (size_t i = 0; i < a.size(); i++) s += (double)a[i] * b[i];
    return (float)s;
}

}  // namespace beam
