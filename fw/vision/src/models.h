// Model post-processing: RetinaFace decode, YOLOv5 person decode, face alignment + embedding.
// The decoders are pure C++ over dequantised tensors so they can be checked on the host.
#pragma once
#include <cstdint>
#include <vector>

#include "rknn_model.h"
#include "tracker.h"

namespace beam {

struct Letterbox {             // how a W x H frame was fitted into the model input
    float scale = 1, pad_x = 0, pad_y = 0;
    static Letterbox fit(int w, int h, int mw, int mh);
    float to_img_x(float x) const { return (x - pad_x) / scale; }
    float to_img_y(float y) const { return (y - pad_y) / scale; }
};

// RetinaFace (MobileNet-0.25, as in luckfox_pico_retinaface_facenet), outputs loc/conf/landm.
std::vector<FaceDet> retinaface_decode(const TensorQ& loc, const TensorQ& conf, const TensorQ& landm,
                                       int in_w, int in_h, const Letterbox& lb,
                                       float score_thr = 0.6f, float nms_iou = 0.4f);

// YOLOv5 (3 heads, 3 anchors, 80 classes, native NHWC int8). Keeps class 0 (person) only.
std::vector<PersonDet> yolov5_person_decode(const RknnModel& m, const Letterbox& lb,
                                            float score_thr = 0.45f, float nms_iou = 0.45f);

// 5-point similarity alignment to the 112x112 ArcFace template, written into dst (RGB888).
void align_face_112(const uint8_t* rgb, int w, int h, int stride, const Landmarks5& lm, uint8_t* dst, int dst_stride);

// L2-normalised embedding from the embedder outputs (normalisation on the CPU: the RV1106 NPU
// cannot run ReduceL2, see the Luckfox RKNN wiki).
std::vector<float> embedding_from(const TensorQ& out);

float cosine(const std::vector<float>& a, const std::vector<float>& b);

}  // namespace beam
