#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifndef CM2_FRAME_SIZE
#define CM2_FRAME_SIZE 64
#endif

#define CM2_VO_SIZE (CM2_FRAME_SIZE / 2)
#define CM2_GRID_RADIUS 16
#define CM2_GRID_DIM (2 * CM2_GRID_RADIUS + 1) /* 33x33 max sampled lattice */
#define CM2_PI_F 3.14159265358979323846f
#define CM2_TWO_PI_F 6.28318530717958647692f

typedef enum { CM2_FIX_NONE = 0, CM2_FIX_SINGLE_AXIS = 1, CM2_FIX_FULL = 2 } Cm2FixStatus;
typedef enum { CM2_AXIS_X = 0, CM2_AXIS_Y = 1, CM2_AXIS_NONE = 255 } Cm2AxisId;

typedef struct { float x, y; } Cm2Vec2f;

/* 3x3 homography mapping centered pixel (dx, dy) -> lattice cell (u, v). */
typedef struct { float h[9]; } Cm2Homography;

typedef struct {
    Cm2Vec2f k1, k2;         /* primary & secondary carrier wavevectors (cycles/frame) */
    float phase1, phase2;    /* carrier phase at frame center (cells in [-0.5, 0.5)) */
    float snr1, snr2;        /* radial-whitened spectral SNR */
    float pitch1, pitch2;    /* pixels per cell along each axis */
    Cm2Homography H, H_inv;  /* centered pixel <-> lattice (u, v) */
    float phase_residual;    /* RMS baseband phase residual (cells) */
    bool valid, perspective_refined;
} Cm2Lattice;

typedef struct {
    uint8_t world_axis;      /* CM2_AXIS_X, CM2_AXIS_Y, or CM2_AXIS_NONE */
    uint8_t reversed;        /* 1 if lattice direction opposes world axis */
    uint8_t inverted;        /* 1 if extracted bits were bitwise complemented */
    uint8_t bit_errors;      /* mismatches over verified span */
    uint16_t center_coord;   /* integer map coordinate of lattice cell (0, 0) */
    uint8_t span_matched;    /* matching bits across visible axis */
    uint8_t span_total;      /* total valid bits along visible axis */
    float soft_score;        /* normalized soft correlation in [0, 1] */
    bool valid;
} Cm2AxisDecode;

typedef struct {
    Cm2FixStatus status;
    float x, y, theta;       /* continuous sub-cell (x, y) & heading in [-pi, pi) */
    float scale;             /* geometric-mean cells per pixel */
    float quality;           /* overall decode confidence in [0, 1] */
    float rank1_r2;          /* Rank-1 SVD explained variance ratio */
    Cm2AxisDecode u_axis, v_axis;
    uint8_t used_odom_prior;
} Cm2DecodeResult;

typedef struct {
    float x, y, theta;       /* filtered pose & heading in [-pi, pi) */
    float vx, vy;            /* last frame world delta (cells/frame) */
    float corr_peak_ratio;   /* BLPOC peak-to-sum confidence */
    uint32_t drift_frames;   /* frames since last full absolute fix */
    uint32_t frame_count;
    bool initialized;
} Cm2Pose;

typedef struct {
    float min_freq, max_freq;       /* carrier search band in cycles/frame (13.0 .. 29.5) */
    float min_carrier_snr;          /* min radial-whitened carrier SNR (5.5) */
    float min_rank1_r2;             /* min Rank-1 SVD R^2 (0.42) */
    float min_soft_score;           /* min normalized soft correlation (0.58) */
    uint8_t min_verified_bits;      /* min matching bits along an axis (word_length) */
    uint8_t enable_perspective;     /* 1: baseband carrier 8-DoF homography refinement */
    uint8_t enable_chase;           /* 1: Chase-2 soft bit-flip decoding */
    uint8_t enable_odom_prior;      /* 1: odometry-guided local soft correlation first */
    uint8_t enable_single_axis;     /* 1: allow 1D survival updates under directional blur */
    float fusion_alpha;             /* complementary gain for full fixes (0.80) */
    float single_axis_alpha;        /* complementary gain for 1D fixes (0.45) */
    float max_innovation_cells;     /* outlier gate distance in cells (25.0) */
    uint8_t max_rejections;         /* consecutive consistent jumps before kidnap reset (5) */
    float vo_peak_threshold;        /* BLPOC peak/sum threshold (0.015) */
    uint8_t vo_bandlimit_radius;    /* BLPOC frequency cutoff radius in 32x32 (11) */
} Cm2Config;

static inline float cm2_wrap_angle(float a) {
    while (a >= CM2_PI_F) a -= CM2_TWO_PI_F;
    while (a < -CM2_PI_F) a += CM2_TWO_PI_F;
    return a;
}

static inline Cm2Config cm2_default_config(void) {
    Cm2Config c = {
            .min_freq = 13.0f,         .max_freq = 29.5f,          .min_carrier_snr = 5.5f,
            .min_rank1_r2 = 0.42f,     .min_soft_score = 0.58f,    .min_verified_bits = 16,
            .enable_perspective = 1,   .enable_chase = 1,          .enable_odom_prior = 1,
            .enable_single_axis = 1,   .fusion_alpha = 0.80f,      .single_axis_alpha = 0.45f,
            .max_innovation_cells = 25.0f, .max_rejections = 5,
            .vo_peak_threshold = 0.015f,   .vo_bandlimit_radius = 11,
    };
    return c;
}
