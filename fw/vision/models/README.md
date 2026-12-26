# Vision models (not committed: build them with RKNN-Toolkit2 for target rv1106)

| File | Source | Input | Notes |
|---|---|---|---|
| retinaface_640.rknn | RetinaFace MobileNet-0.25 (bubbliiiing/retinaface-pytorch), as converted in Luckfox's `luckfox_pico_retinaface_facenet` | 640x640 RGB uint8 | outputs loc/conf/landm, int8 |
| mobilefacenet_112.rknn | MobileFaceNet (ArcFace loss, 112x112) or Luckfox's FaceNet-MobileNet 160x160 | 112x112 | remove the final L2-norm before export (the RV1106 NPU cannot run ReduceL2); normalised on the CPU |
| yolov5n_person_320.rknn | airockchip/yolov5 (`--rknpu` export), rknn_model_zoo `yolov5` for rv1106 | 320x320 | only class 0 is decoded |

Quantise with int8 and a calibration set of ~200 frames taken with Beam's own camera, both
visible and 940 nm IR (no IR-cut filter), so the activations cover night frames.
