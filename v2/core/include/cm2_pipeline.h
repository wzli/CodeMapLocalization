#pragma once
#include "cm2_carrier.h"
#include "cm2_decoder.h"
#include "cm2_index.h"
#include "cm2_types.h"
#include "cm2_vo.h"

typedef union {
    float img[CM2_FRAME_SIZE * CM2_FRAME_SIZE];
    Cm2GridWorkspace grid_alt;
} Cm2ScratchUnion;

typedef struct {
    Cm2Config cfg;
    const Cm2MapIndex* index;

    /* Static scratch buffers (zero heap allocation, <3 KB stack frame in hot loop) */
    float zero_mean[CM2_FRAME_SIZE * CM2_FRAME_SIZE];
    float fft_re[CM2_FRAME_SIZE * CM2_FRAME_SIZE];
    float fft_im[CM2_FRAME_SIZE * CM2_FRAME_SIZE];
    Cm2ScratchUnion scratch;
    Cm2GridWorkspace grid;

    Cm2Lattice lattice;
    Cm2DecodeResult decode;
    Cm2VoState vo;
    Cm2Pose pose;

    float last_carrier_freq, last_scale;
    float last_rej_x, last_rej_y;
    uint8_t consecutive_rejections;
} Cm2Context;

void cm2_init(Cm2Context* ctx, const Cm2MapIndex* index, const Cm2Config* cfg);
void cm2_reset(Cm2Context* ctx);
Cm2FixStatus cm2_process_frame(Cm2Context* ctx, const uint8_t* gray_frame);
/* 3x2 diagnostic montage (192x128): [Raw|Lattice|FFT] / [Grid|Rank-1|BLPOC]. */
void cm2_render_montage(uint8_t* dst_192x128, const uint8_t* raw_64x64, const Cm2Context* ctx);
