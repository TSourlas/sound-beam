#ifndef BEAM_DSP_TYPES_H
#define BEAM_DSP_TYPES_H

/* Biquad coefficients, a0 normalised to 1: y = b0 x + b1 x1 + b2 x2 - a1 y1 - a2 y2 (DF2T). */
typedef struct {
    float b0, b1, b2, a1, a2;
} beam_bq_coef_t;

typedef struct {
    float z1, z2;
} beam_bq_state_t;

#endif
