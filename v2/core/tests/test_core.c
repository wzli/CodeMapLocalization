#include "cm2_carrier.h"
#include "cm2_decoder.h"
#include "cm2_fft.h"
#include "cm2_index.h"
#include "cm2_pipeline.h"
#include "cm2_vo.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                 \
            return 1;                                                                       \
        }                                                                                   \
    } while (0)

/* 4x4 supersampled 3D projective camera renderer for the carrier-modulated CodeMap. */
static void render_frame(uint8_t* out, const Cm2MapIndex* idx, float cam_x, float cam_y,
                         float theta, float ppc, float pitch, float roll, float vig,
                         float grad_x, float noise_std, uint32_t* rng) {
    const int N = CM2_FRAME_SIZE;
    const float half_c = 0.5f * (float) (N - 1), f_px = 64.0f, z_cam = f_px / ppc;
    float cz = cosf(theta), sz = sinf(theta), cp = cosf(pitch), sp = sinf(pitch);
    float cr = cosf(roll),  sr = sinf(roll);
    float ryx[3][3] = {{cp, sp * sr, sp * cr}, {0.0f, cr, -sr}, {-sp, cp * sr, cp * cr}};
    float R[3][3];
    for (int c = 0; c < 3; ++c) {
        R[0][c] = cz * ryx[0][c] - sz * ryx[1][c];
        R[1][c] = sz * ryx[0][c] + cz * ryx[1][c];
        R[2][c] = ryx[2][c];
    }
    float c_t = z_cam / R[2][2];
    float ox = cam_x - c_t * R[0][2], oy = cam_y - c_t * R[1][2];

    for (int py = 0; py < N; ++py) {
        for (int px = 0; px < N; ++px) {
            float acc = 0.0f;
            for (int sy = 0; sy < 4; ++sy) {
                float ry = (((float) py + ((float) sy + 0.5f) * 0.25f - 0.5f) - half_c) / f_px;
                for (int sx = 0; sx < 4; ++sx) {
                    float rx = (((float) px + ((float) sx + 0.5f) * 0.25f - 0.5f) - half_c) / f_px;
                    float t = z_cam / (R[2][0] * rx + R[2][1] * ry + R[2][2]);
                    float gx = ox + t * (R[0][0] * rx + R[0][1] * ry + R[0][2]);
                    float gy = oy + t * (R[1][0] * rx + R[1][1] * ry + R[1][2]);
                    int ix = (int) lroundf(gx), iy = (int) lroundf(gy);
                    if (ix >= 0 && ix < idx->x_length && iy >= 0 && iy < idx->y_length &&
                        fabsf(gx - (float) ix) <= 0.3125f && fabsf(gy - (float) iy) <= 0.3125f) {
                        uint8_t bx = cm2_index_get_axis_bit(idx, CM2_AXIS_X, (uint16_t) ix);
                        uint8_t by = cm2_index_get_axis_bit(idx, CM2_AXIS_Y, (uint16_t) iy);
                        if (bx ^ by) acc += 255.0f;
                    }
                }
            }
            float nx = ((float) px - half_c) / half_c, ny = ((float) py - half_c) / half_c;
            float val = (acc * (1.0f / 16.0f)) * expf(-vig * (nx * nx + ny * ny)) * (1.0f + grad_x * nx);
            if (noise_std > 0.0f && rng) {
                *rng = (*rng) * 1664525u + 1013904223u;
                float u1 = ((float) ((*rng >> 8) & 0xFFFFu) + 1.0f) / 65537.0f;
                *rng = (*rng) * 1664525u + 1013904223u;
                float u2 = ((float) ((*rng >> 8) & 0xFFFFu)) / 65536.0f;
                val += noise_std * sqrtf(-2.0f * logf(u1)) * cosf(CM2_TWO_PI_F * u2);
            }
            out[py * N + px] = (val <= 0.0f) ? 0u : ((val >= 255.0f) ? 255u : (uint8_t) (val + 0.5f));
        }
    }
}

static int test_fft_roundtrip(void) {
    float re[64 * 64], im[64 * 64] = {0}, ref[64 * 64];
    for (int i = 0; i < 64 * 64; ++i) {
        re[i] = ref[i] = sinf(0.13f * (float) i) + 0.5f * cosf(0.37f * (float) i);
    }
    cm2_fft_2d(re, im, 64, false);
    cm2_fft_2d(re, im, 64, true);
    for (int i = 0; i < 64 * 64; ++i) {
        CHECK(fabsf(re[i] - ref[i]) < 1e-4f && fabsf(im[i]) < 1e-4f);
    }
    return 0;
}

static int test_index_exhaustive(void) {
    const Cm2MapIndex* idx = &CM2_DEFAULT_INDEX;
    const uint8_t n = idx->word_length, m = (uint8_t) (n - 1u);
    const uint32_t dmask = (1u << m) - 1u;

    for (uint8_t ax = 0; ax < 2; ++ax) {
        uint16_t len = cm2_index_axis_length(idx, ax);
        uint16_t base = (ax == CM2_AXIS_X) ? 0u : idx->y_offset;
        for (uint16_t c = 0; c + n <= len; ++c) {
            uint32_t w = cm2_index_get_raw_slice(idx, (uint16_t) (base + c), n);
            uint32_t d = (w ^ (w >> 1)) & dmask;
            Cm2IndexHit h = cm2_index_lookup_diff(idx, d);
            Cm2IndexHit rh = cm2_index_lookup_diff(idx, cm2_reverse_bits(d, m));
            CHECK(h.world_axis == ax && h.coord == c && h.reversed == 0);
            CHECK(rh.world_axis == ax && rh.coord == c && rh.reversed == 1);
        }
    }
    return 0;
}

static int test_vo_subpixel(void) {
    uint8_t f0[64 * 64], f1[64 * 64], blank[64 * 64];
    float z0[64 * 64], z1[64 * 64], zb[64 * 64], scr[64 * 64];
    Cm2Config cfg = cm2_default_config();
    Cm2VoState vo;
    cm2_vo_reset(&vo);

    float ppc = 3.2f;
    render_frame(f0, &CM2_DEFAULT_INDEX, 1000.0f, 2000.0f, 0, ppc, 0, 0, 0, 0, 0, NULL);
    render_frame(f1, &CM2_DEFAULT_INDEX, 1001.35f, 1999.20f, 0, ppc, 0, 0, 0, 0, 0, NULL);
    memset(blank, 100, sizeof(blank));
    cm2_remove_local_mean(z0, f0, scr, 64, 5);
    cm2_remove_local_mean(z1, f1, scr, 64, 5);
    cm2_remove_local_mean(zb, blank, scr, 64, 5);

    /* Blank frame between f0 and f1 must not corrupt prev_fft; f1 yields immediate shift. */
    CHECK(!cm2_vo_update(&vo, z0, 64, &cfg));
    CHECK(!cm2_vo_update(&vo, zb, 64, &cfg));
    CHECK(cm2_vo_update(&vo, z1, 64, &cfg));
    CHECK(fabsf(vo.last_dx_px - 1.35f * ppc) < 0.25f);
    CHECK(fabsf(vo.last_dy_px - (-0.80f * ppc)) < 0.25f);
    return 0;
}

static int test_pipeline_rotation_scale_subcell(void) {
    Cm2Context ctx;
    uint8_t frame[64 * 64];
    static const float thetas[6] = {0.0f, 0.65f, 1.5708f, 2.45f, -2.10f, -0.45f};
    static const float ppcs[4] = {2.6f, 3.0f, 3.5f, 3.8f};

    for (int ti = 0; ti < 6; ++ti) {
        for (int si = 0; si < 4; ++si) {
            cm2_init(&ctx, &CM2_DEFAULT_INDEX, NULL);
            float tx = 1234.32f + 17.0f * (float) ti, ty = 2345.78f + 23.0f * (float) si;
            render_frame(frame, &CM2_DEFAULT_INDEX, tx, ty, thetas[ti], ppcs[si], 0, 0, 0, 0, 0, NULL);
            CHECK(cm2_process_frame(&ctx, frame) == CM2_FIX_FULL);
            CHECK(fabsf(ctx.pose.x - tx) < 0.15f && fabsf(ctx.pose.y - ty) < 0.15f);
            CHECK(fabsf(cm2_wrap_angle(ctx.pose.theta - thetas[ti])) < 0.03f);
        }
    }
    return 0;
}

static int test_pipeline_perspective_and_robustness(void) {
    Cm2Context ctx;
    uint8_t frame[64 * 64], montage[192 * 128];
    uint32_t rng = 42u;
    float tx = 3100.40f, ty = 4200.65f;

    /* 1. 20/-15 deg perspective tilt */
    cm2_init(&ctx, &CM2_DEFAULT_INDEX, NULL);
    render_frame(frame, &CM2_DEFAULT_INDEX, tx, ty, 0.70f, 3.1f,
                 20.0f * CM2_PI_F / 180.0f, -15.0f * CM2_PI_F / 180.0f, 0, 0, 0, NULL);
    CHECK(cm2_process_frame(&ctx, frame) == CM2_FIX_FULL);
    CHECK(fabsf(ctx.pose.x - tx) < 0.30f && fabsf(ctx.pose.y - ty) < 0.30f);

    /* 2. Heavy vignette + lighting gradient + Gaussian noise + FFT montage check */
    cm2_init(&ctx, &CM2_DEFAULT_INDEX, NULL);
    render_frame(frame, &CM2_DEFAULT_INDEX, tx, ty, -1.2f, 3.1f, 0, 0, 1.4f, 0.35f, 18.0f, &rng);
    CHECK(cm2_process_frame(&ctx, frame) == CM2_FIX_FULL);
    CHECK(fabsf(ctx.pose.x - tx) < 0.25f && fabsf(ctx.pose.y - ty) < 0.25f);

    cm2_render_montage(montage, frame, &ctx);
    uint8_t fmin = 255, fmax = 0;
    for (int y = 0; y < 64; ++y) {
        for (int x = 0; x < 64; ++x) {
            uint8_t v = montage[y * 192 + 128 + x];
            if (v < fmin) fmin = v;
            if (v > fmax) fmax = v;
        }
    }
    CHECK(fmax >= 240 && fmin <= 80);

    /* 3. Blank uniform frame: no NaN, no false positive */
    memset(frame, 80, sizeof(frame));
    CHECK(cm2_process_frame(&ctx, frame) == CM2_FIX_NONE);
    CHECK(!isnan(ctx.pose.x) && !isnan(ctx.pose.y) && !isnan(ctx.pose.theta));

    /* 4. Kidnap consistency: scattered jumps never reset; consistent kidnapped frames recover */
    cm2_init(&ctx, &CM2_DEFAULT_INDEX, NULL);
    render_frame(frame, &CM2_DEFAULT_INDEX, 1000.0f, 1000.0f, 0.2f, 3.1f, 0, 0, 0, 0, 0, NULL);
    CHECK(cm2_process_frame(&ctx, frame) == CM2_FIX_FULL);
    for (int k = 0; k < 8; ++k) {
        render_frame(frame, &CM2_DEFAULT_INDEX, 2000.0f + 500.0f * (float) k,
                     2000.0f + 300.0f * (float) k, 0.2f, 3.1f, 0, 0, 0, 0, 0, NULL);
        CHECK(cm2_process_frame(&ctx, frame) == CM2_FIX_NONE);
    }
    CHECK(ctx.consecutive_rejections <= 1 && fabsf(ctx.pose.x - 1000.0f) < 50.0f);

    bool recovered = false;
    for (int k = 0; k < 8; ++k) {
        render_frame(frame, &CM2_DEFAULT_INDEX, 5000.0f, 4500.0f, -0.5f, 3.1f, 0, 0, 0, 0, 0, NULL);
        if (cm2_process_frame(&ctx, frame) == CM2_FIX_FULL &&
            fabsf(ctx.pose.x - 5000.0f) < 0.2f && fabsf(ctx.pose.y - 4500.0f) < 0.2f) {
            recovered = true;
            break;
        }
    }
    CHECK(recovered);
    return 0;
}

int main(void) {
    printf("Running CodeMapLocalization v2 C99 unit tests...\n");
    if (test_fft_roundtrip()) return 1;
    printf("  [PASS] test_fft_roundtrip\n");
    if (test_index_exhaustive()) return 1;
    printf("  [PASS] test_index_exhaustive (all 14,489 forward & reversed entries)\n");
    if (test_vo_subpixel()) return 1;
    printf("  [PASS] test_vo_subpixel\n");
    if (test_pipeline_rotation_scale_subcell()) return 1;
    printf("  [PASS] test_pipeline_rotation_scale_subcell (24 poses, <0.15 cell error)\n");
    if (test_pipeline_perspective_and_robustness()) return 1;
    printf("  [PASS] test_pipeline_perspective_and_robustness (tilt, lighting, montage, kidnap)\n");
    printf("ALL V2 CORE TESTS PASSED!\n");
    return 0;
}
