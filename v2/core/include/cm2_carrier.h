#pragma once
#include "cm2_types.h"

/* Separable O(1)/px local-mean removal to flatten vignetting & lighting gradients. */
void cm2_remove_local_mean(float* dst_zero_mean, const uint8_t* src_gray, float* scratch,
                           int size, int radius);

/* Apply center-concentrated Gaussian-Hann window (sigma = 0.22*size) to zero_mean. */
void cm2_apply_carrier_window(float* dst_win, const float* zero_mean, int size);

/* Estimate carrier lattice (k1, k2, center phase, and 8-DoF homography H) from zero_mean. */
bool cm2_estimate_lattice(Cm2Lattice* lattice, const float* zero_mean, float* fft_re,
                          float* fft_im, float* scratch_win, int size, const Cm2Config* cfg,
                          float hint_freq);

/* Fallback equal-pitch orthogonal lattice k2 = (-k1.y, k1.x) for directional motion blur. */
bool cm2_build_ortho_lattice_from_k1(Cm2Lattice* out, const Cm2Lattice* src,
                                     const float* zero_mean, float* scratch_win, int size);

bool cm2_homography_invert(Cm2Homography* inv, const Cm2Homography* H);
Cm2Vec2f cm2_homography_apply(const Cm2Homography* H, float x, float y);
