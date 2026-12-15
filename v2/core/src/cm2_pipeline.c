#include "cm2_pipeline.h"

#include "cm2_fft.h"
#include <math.h>
#include <string.h>

void cm2_init(Cm2Context* ctx, const Cm2MapIndex* index, const Cm2Config* cfg) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->index = index ? index : &CM2_DEFAULT_INDEX;
    ctx->cfg = cfg ? *cfg : cm2_default_config();
    if (ctx->cfg.min_verified_bits < ctx->index->word_length) {
        ctx->cfg.min_verified_bits = ctx->index->word_length;
    }
    const float max_nyq = (float) (CM2_FRAME_SIZE / 2) - 1.0f;
    if (ctx->cfg.max_freq > max_nyq) ctx->cfg.max_freq = max_nyq;
    if (ctx->cfg.min_freq < 2.0f)    ctx->cfg.min_freq = 2.0f;
}

void cm2_reset(Cm2Context* ctx) {
    const Cm2MapIndex* idx = ctx->index;
    Cm2Config cfg = ctx->cfg;
    cm2_init(ctx, idx, &cfg);
}

static void accept_full_pose(Cm2Context* ctx, float mean_f) {
    ctx->pose.x = ctx->decode.x;
    ctx->pose.y = ctx->decode.y;
    ctx->pose.theta = ctx->decode.theta;
    ctx->pose.initialized = true;
    ctx->pose.drift_frames = 0;
    ctx->last_scale = ctx->decode.scale;
    ctx->last_carrier_freq = mean_f;
    ctx->consecutive_rejections = 0;
}

Cm2FixStatus cm2_process_frame(Cm2Context* ctx, const uint8_t* gray_frame) {
    ++ctx->pose.frame_count;

    /* 1. Flatten vignetting / illumination gradients */
    cm2_remove_local_mean(ctx->zero_mean, gray_frame, ctx->scratch.img, CM2_FRAME_SIZE, 5);

    /* 2. Visual Odometry prediction (Takita BLPOC + Guizar-Sicairos) */
    bool vo_ok = cm2_vo_update(&ctx->vo, ctx->zero_mean, CM2_FRAME_SIZE, &ctx->cfg);
    ctx->pose.corr_peak_ratio = ctx->vo.peak_ratio;
    if (vo_ok && ctx->pose.initialized && ctx->last_scale > 0.0f) {
        float ct = cosf(ctx->pose.theta), st = sinf(ctx->pose.theta);
        float dx_c = ctx->vo.last_dx_px * ctx->last_scale;
        float dy_c = ctx->vo.last_dy_px * ctx->last_scale;
        ctx->pose.vx = dx_c * ct - dy_c * st;
        ctx->pose.vy = dx_c * st + dy_c * ct;
        ctx->pose.x += ctx->pose.vx;
        ctx->pose.y += ctx->pose.vy;
    } else {
        ctx->pose.vx = ctx->pose.vy = 0.0f;
    }
    ++ctx->pose.drift_frames;

    /* 3. Carrier lattice FFT + coarse-to-fine 8-DoF perspective homography */
    if (!cm2_estimate_lattice(&ctx->lattice, ctx->zero_mean, ctx->fft_re, ctx->fft_im,
                              ctx->scratch.img, CM2_FRAME_SIZE, &ctx->cfg,
                              ctx->last_carrier_freq)) {
        ctx->decode.status = CM2_FIX_NONE;
        return CM2_FIX_NONE;
    }

    /* 4. Rectified lattice sampling + masked Rank-1 grayscale SVD */
    cm2_sample_lattice(&ctx->grid, ctx->zero_mean, CM2_FRAME_SIZE, &ctx->lattice);
    cm2_rank1_svd(&ctx->grid, ctx->fft_re);

    /* Under directional blur (low R^2), test orthogonal equal-pitch lattice from k1 */
    if (ctx->grid.rank1_r2 < 0.65f) {
        Cm2Lattice ortho_lat;
        if (cm2_build_ortho_lattice_from_k1(&ortho_lat, &ctx->lattice, ctx->zero_mean,
                                            ctx->fft_im, CM2_FRAME_SIZE)) {
            cm2_sample_lattice(&ctx->scratch.grid_alt, ctx->zero_mean, CM2_FRAME_SIZE, &ortho_lat);
            cm2_rank1_svd(&ctx->scratch.grid_alt, ctx->fft_re);
            if (ctx->scratch.grid_alt.rank1_r2 > ctx->grid.rank1_r2 + 0.08f) {
                ctx->lattice = ortho_lat;
                ctx->grid = ctx->scratch.grid_alt;
            }
        }
    }

    /* 5. Odom-guided soft decode or global prefix-bucketed + Chase-2 decode */
    cm2_decode_grid(&ctx->decode, &ctx->grid, &ctx->lattice, ctx->index, &ctx->cfg, &ctx->pose);

    /* 6. Innovation gating, consistent kidnapping recovery, and complementary fusion */
    float gate = ctx->cfg.max_innovation_cells + 1.5f * (float) ctx->pose.drift_frames;
    if (ctx->decode.status == CM2_FIX_FULL) {
        float mean_f = 0.5f * ((float) CM2_FRAME_SIZE / ctx->lattice.pitch1 +
                               (float) CM2_FRAME_SIZE / ctx->lattice.pitch2);
        if (!ctx->pose.initialized) {
            accept_full_pose(ctx, mean_f);
            return CM2_FIX_FULL;
        }
        float dx = ctx->decode.x - ctx->pose.x, dy = ctx->decode.y - ctx->pose.y;
        if (sqrtf(dx * dx + dy * dy) <= gate) {
            float alpha = (ctx->pose.drift_frames >= 3) ? 0.95f : ctx->cfg.fusion_alpha;
            ctx->pose.x += alpha * dx;
            ctx->pose.y += alpha * dy;
            ctx->pose.theta = cm2_wrap_angle(
                    ctx->pose.theta + alpha * cm2_wrap_angle(ctx->decode.theta - ctx->pose.theta));
            ctx->pose.drift_frames = 0;
            ctx->last_scale = 0.7f * ctx->last_scale + 0.3f * ctx->decode.scale;
            ctx->last_carrier_freq = 0.7f * ctx->last_carrier_freq + 0.3f * mean_f;
            ctx->consecutive_rejections = 0;
            return CM2_FIX_FULL;
        }
        /* Kidnap recovery requires consecutive mutually consistent out-of-gate fixes */
        if (ctx->consecutive_rejections > 0) {
            float rdx = ctx->decode.x - ctx->last_rej_x, rdy = ctx->decode.y - ctx->last_rej_y;
            if (sqrtf(rdx * rdx + rdy * rdy) > ctx->cfg.max_innovation_cells) {
                ctx->consecutive_rejections = 0;
            }
        }
        ctx->last_rej_x = ctx->decode.x;
        ctx->last_rej_y = ctx->decode.y;
        if (++ctx->consecutive_rejections > ctx->cfg.max_rejections) {
            accept_full_pose(ctx, mean_f);
            return CM2_FIX_FULL;
        }
        ctx->decode.status = CM2_FIX_NONE;
        return CM2_FIX_NONE;
    }

    if (ctx->decode.status == CM2_FIX_SINGLE_AXIS) {
        if (ctx->pose.initialized) {
            const Cm2AxisDecode* good =
                    ctx->decode.u_axis.valid ? &ctx->decode.u_axis : &ctx->decode.v_axis;
            float a = ctx->cfg.single_axis_alpha;
            float* dst = (good->world_axis == CM2_AXIS_X) ? &ctx->pose.x : &ctx->pose.y;
            float meas = (good->world_axis == CM2_AXIS_X) ? ctx->decode.x : ctx->decode.y;
            if (fabsf(meas - *dst) <= gate) {
                *dst += a * (meas - *dst);
                ctx->pose.theta = cm2_wrap_angle(
                        ctx->pose.theta + a * cm2_wrap_angle(ctx->decode.theta - ctx->pose.theta));
            }
        }
        return CM2_FIX_SINGLE_AXIS;
    }
    return CM2_FIX_NONE;
}

static inline uint8_t clamp_u8(float v) {
    return (v <= 0.0f) ? 0u : ((v >= 255.0f) ? 255u : (uint8_t) (v + 0.5f));
}

void cm2_render_montage(uint8_t* dst_192x128, const uint8_t* raw_64x64, const Cm2Context* ctx) {
    const int W = 192, N = CM2_FRAME_SIZE;
    memset(dst_192x128, 128, (size_t) (W * 2 * N));

    /* (0,0) Raw 64x64  &  (0,1) Zero-mean + projected lattice */
    for (int y = 0; y < N; ++y) {
        memcpy(dst_192x128 + y * W, raw_64x64 + y * N, (size_t) N);
        for (int x = 0; x < N; ++x) {
            dst_192x128[y * W + N + x] = clamp_u8(128.0f + ctx->zero_mean[y * N + x]);
        }
    }
    if (ctx->lattice.valid) {
        float half_c = 0.5f * (float) (N - 1);
        for (int r = -CM2_GRID_RADIUS; r <= CM2_GRID_RADIUS; ++r) {
            for (int c = -CM2_GRID_RADIUS; c <= CM2_GRID_RADIUS; ++c) {
                Cm2Vec2f p = cm2_homography_apply(&ctx->lattice.H_inv, (float) c, (float) r);
                int ix = (int) lroundf(p.x + half_c), iy = (int) lroundf(p.y + half_c);
                if (ix >= 0 && ix < N && iy >= 0 && iy < N) {
                    dst_192x128[iy * W + N + ix] = (r == 0 && c == 0) ? 255u : 220u;
                }
            }
        }
    }

    /* (0,2) Genuine centered log-magnitude 2D FFT (static scratch: 0 stack, stripped on ESP32) */
    static float vis_re[CM2_FRAME_SIZE * CM2_FRAME_SIZE];
    static float vis_im[CM2_FRAME_SIZE * CM2_FRAME_SIZE];
    cm2_apply_carrier_window(vis_re, ctx->zero_mean, N);
    memset(vis_im, 0, sizeof(vis_im));
    cm2_fft_2d(vis_re, vis_im, N, false);
    float max_log = 1e-6f;
    for (int i = 0; i < N * N; ++i) {
        vis_re[i] = logf(1.0f + sqrtf(vis_re[i] * vis_re[i] + vis_im[i] * vis_im[i]));
        if (vis_re[i] > max_log) max_log = vis_re[i];
    }
    for (int y = 0; y < N; ++y) {
        int sy = (y + N / 2) & (N - 1);
        for (int x = 0; x < N; ++x) {
            int sx = (x + N / 2) & (N - 1);
            dst_192x128[y * W + 2 * N + x] = clamp_u8(255.0f * vis_re[sy * N + sx] / max_log);
        }
    }

    /* (1,0) Rectified grid samples  &  (1,1) Rank-1 binary reconstruction  &  (1,2) BLPOC peak */
    float max_s = 1.0f, max_c = 1e-9f;
    for (int i = 0; i < CM2_GRID_DIM * CM2_GRID_DIM; ++i) {
        float a = fabsf(ctx->grid.samples[i]);
        if (a > max_s) max_s = a;
    }
    for (int i = 0; i < CM2_VO_SIZE * CM2_VO_SIZE; ++i) {
        if (ctx->vo.corr_re[i] > max_c) max_c = ctx->vo.corr_re[i];
    }
    for (int y = 0; y < N; ++y) {
        int r = (y * CM2_GRID_DIM) / N;
        int ry = ((y / 2) + CM2_VO_SIZE / 2) & (CM2_VO_SIZE - 1);
        for (int x = 0; x < N; ++x) {
            int c = (x * CM2_GRID_DIM) / N;
            int idx = r * CM2_GRID_DIM + c;
            dst_192x128[(N + y) * W + x] =
                    ctx->grid.valid[idx]
                            ? clamp_u8(128.0f + 127.0f * ctx->grid.samples[idx] / max_s)
                            : 96u;
            uint8_t r1 = 128u;
            if (ctx->grid.valid_u[c] && ctx->grid.valid_v[r]) {
                r1 = ((ctx->grid.soft_u[c] > 0.0f) ^ (ctx->grid.soft_v[r] > 0.0f)) ? 255u : 0u;
            }
            dst_192x128[(N + y) * W + N + x] = r1;
            int rx = ((x / 2) + CM2_VO_SIZE / 2) & (CM2_VO_SIZE - 1);
            float cv = ctx->vo.corr_re[ry * CM2_VO_SIZE + rx];
            dst_192x128[(N + y) * W + 2 * N + x] = (cv > 0.0f) ? clamp_u8(255.0f * cv / max_c) : 0u;
        }
    }
}
