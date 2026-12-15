#pragma once
#include "cm2_types.h"

typedef struct {
    float prev_fft_re[CM2_VO_SIZE * CM2_VO_SIZE], prev_fft_im[CM2_VO_SIZE * CM2_VO_SIZE];
    float cur_fft_re[CM2_VO_SIZE * CM2_VO_SIZE], cur_fft_im[CM2_VO_SIZE * CM2_VO_SIZE];
    float corr_re[CM2_VO_SIZE * CM2_VO_SIZE], corr_im[CM2_VO_SIZE * CM2_VO_SIZE];
    float prev_dx[2], prev_dy[2];
    float last_dx_px, last_dy_px, peak_ratio;
    bool has_prev, has_vel_history;
} Cm2VoState;

void cm2_vo_reset(Cm2VoState* vo);
/* Takita BLPOC + Guizar-Sicairos localized DFT subpixel VO on 64x64 zero_mean. */
bool cm2_vo_update(Cm2VoState* vo, const float* zero_mean, int frame_size, const Cm2Config* cfg);
