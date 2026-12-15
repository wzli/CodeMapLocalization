#include "cm2_carrier.h"

#include "cm2_fft.h"
#include <math.h>
#include <string.h>

static inline float wrap_half(float d) {
    while (d > 0.5f) d -= 1.0f;
    while (d < -0.5f) d += 1.0f;
    return d;
}

static inline int clamp_rbin(float mag) {
    int r = (int) lroundf(mag);
    return (r < 0) ? 0 : ((r >= CM2_FRAME_SIZE) ? (CM2_FRAME_SIZE - 1) : r);
}

void cm2_remove_local_mean(float* dst_zero_mean, const uint8_t* src_gray, float* scratch,
                           int size, int radius) {
    /* Separable exact-border box filter: horizontal pass into scratch, vertical pass into dst. */
    for (int y = 0; y < size; ++y) {
        const uint8_t* row = src_gray + y * size;
        float* out = scratch + y * size;
        float sum = 0.0f;
        int cnt = 0;
        for (int x = 0; x <= radius && x < size; ++x) { sum += (float) row[x]; ++cnt; }
        for (int x = 0; x < size; ++x) {
            out[x] = sum / (float) cnt;
            if (x + radius + 1 < size) { sum += (float) row[x + radius + 1]; ++cnt; }
            if (x - radius >= 0)       { sum -= (float) row[x - radius];     --cnt; }
        }
    }
    for (int x = 0; x < size; ++x) {
        float sum = 0.0f;
        int cnt = 0;
        for (int y = 0; y <= radius && y < size; ++y) { sum += scratch[y * size + x]; ++cnt; }
        for (int y = 0; y < size; ++y) {
            dst_zero_mean[y * size + x] = (float) src_gray[y * size + x] - sum / (float) cnt;
            if (y + radius + 1 < size) { sum += scratch[(y + radius + 1) * size + x]; ++cnt; }
            if (y - radius >= 0)       { sum -= scratch[(y - radius) * size + x];     --cnt; }
        }
    }
}

void cm2_apply_carrier_window(float* dst_win, const float* zero_mean, int size) {
    /* Center-concentrated Gaussian-Hann window keeps carrier sharp under 25-30 deg tilt. */
    float win1d[CM2_FRAME_SIZE];
    const float half_c = 0.5f * (float) (size - 1);
    const float inv_2sig2 = 1.0f / (2.0f * (0.22f * (float) size) * (0.22f * (float) size));
    for (int i = 0; i < size; ++i) {
        float d = (float) i - half_c;
        float hann = 0.5f * (1.0f - cosf(CM2_TWO_PI_F * (float) i / (float) (size - 1)));
        win1d[i] = hann * expf(-d * d * inv_2sig2);
    }
    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
            dst_win[y * size + x] = zero_mean[y * size + x] * win1d[y] * win1d[x];
        }
    }
}

Cm2Vec2f cm2_homography_apply(const Cm2Homography* H, float x, float y) {
    float w = H->h[6] * x + H->h[7] * y + H->h[8];
    float inv_w = (fabsf(w) > 1e-6f) ? (1.0f / w) : 0.0f;
    Cm2Vec2f out = {(H->h[0] * x + H->h[1] * y + H->h[2]) * inv_w,
                    (H->h[3] * x + H->h[4] * y + H->h[5]) * inv_w};
    return out;
}

bool cm2_homography_invert(Cm2Homography* inv, const Cm2Homography* H) {
    const float* m = H->h;
    float c[9] = {
            m[4] * m[8] - m[5] * m[7], m[2] * m[7] - m[1] * m[8], m[1] * m[5] - m[2] * m[4],
            m[5] * m[6] - m[3] * m[8], m[0] * m[8] - m[2] * m[6], m[2] * m[3] - m[0] * m[5],
            m[3] * m[7] - m[4] * m[6], m[1] * m[6] - m[0] * m[7], m[0] * m[4] - m[1] * m[3],
    };
    float det = m[0] * c[0] + m[1] * c[3] + m[2] * c[6];
    if (fabsf(det) < 1e-12f) return false;
    float idet = 1.0f / det;
    for (int i = 0; i < 9; ++i) inv->h[i] = c[i] * idet;
    return true;
}

/* Separable centered 2D DFT at continuous (fx, fy) cycles/frame using O(N) trig recurrence. */
static void eval_centered_dft(const float* win_img, int n, float fx, float fy, float* out_re,
                              float* out_im) {
    float cx_arr[CM2_FRAME_SIZE], sx_arr[CM2_FRAME_SIZE];
    float half_c = 0.5f * (float) (n - 1), inv_n = 1.0f / (float) n;

    float dtx = -CM2_TWO_PI_F * fx * inv_n;
    float c = cosf(-dtx * half_c), s = sinf(-dtx * half_c), dc = cosf(dtx), ds = sinf(dtx);
    for (int x = 0; x < n; ++x) {
        cx_arr[x] = c; sx_arr[x] = s;
        float nc = c * dc - s * ds;
        s = c * ds + s * dc; c = nc;
    }

    float dty = -CM2_TWO_PI_F * fy * inv_n;
    float cy = cosf(-dty * half_c), sy = sinf(-dty * half_c), dcy = cosf(dty), dsy = sinf(dty);
    float tot_re = 0.0f, tot_im = 0.0f;
    for (int y = 0; y < n; ++y) {
        const float* row = win_img + y * n;
        float rr = 0.0f, ri = 0.0f;
        for (int x = 0; x < n; ++x) { rr += row[x] * cx_arr[x]; ri += row[x] * sx_arr[x]; }
        tot_re += rr * cy - ri * sy;
        tot_im += rr * sy + ri * cy;
        float ncy = cy * dcy - sy * dsy;
        sy = cy * dsy + sy * dcy; cy = ncy;
    }
    *out_re = tot_re;
    *out_im = tot_im;
}

/* Coarse-to-fine 3x3 peak refinement (~0.03-bin precision) returning centered complex phase. */
static void refine_carrier_peak(const float* win_img, int n, float* fx, float* fy, float* out_re,
                                float* out_im) {
    float bfx = *fx, bfy = *fy, bre = 0.0f, bim = 0.0f;
    eval_centered_dft(win_img, n, bfx, bfy, &bre, &bim);
    float bpow = bre * bre + bim * bim;

    static const float steps[3] = {0.30f, 0.10f, 0.03f};
    for (int s = 0; s < 3; ++s) {
        float cfx = bfx, cfy = bfy;
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) continue;
                float tfx = cfx + (float) dx * steps[s], tfy = cfy + (float) dy * steps[s];
                float re, im;
                eval_centered_dft(win_img, n, tfx, tfy, &re, &im);
                float pw = re * re + im * im;
                if (pw > bpow) { bpow = pw; bfx = tfx; bfy = tfy; bre = re; bim = im; }
            }
        }
    }
    *fx = bfx; *fy = bfy; *out_re = bre; *out_im = bim;
}

static bool solve_8x8(float A[8][8], float b[8], float x[8]) {
    for (int col = 0; col < 8; ++col) {
        int piv = col;
        float max_v = fabsf(A[col][col]);
        for (int r = col + 1; r < 8; ++r) {
            if (fabsf(A[r][col]) > max_v) { max_v = fabsf(A[r][col]); piv = r; }
        }
        if (max_v < 1e-10f) return false;
        if (piv != col) {
            for (int c = col; c < 8; ++c) { float t = A[col][c]; A[col][c] = A[piv][c]; A[piv][c] = t; }
            float tb = b[col]; b[col] = b[piv]; b[piv] = tb;
        }
        float inv_piv = 1.0f / A[col][col];
        for (int r = col + 1; r < 8; ++r) {
            float f = A[r][col] * inv_piv;
            for (int c = col + 1; c < 8; ++c) A[r][c] -= f * A[col][c];
            b[r] -= f * b[col];
        }
    }
    for (int r = 7; r >= 0; --r) {
        float sum = b[r];
        for (int c = r + 1; c < 8; ++c) sum -= A[r][c] * x[c];
        x[r] = sum / A[r][r];
    }
    return true;
}

/* Fast cosine/sine of (-2*pi*cycles) via 256-entry LUT (eliminates 80k trig calls/frame). */
static float s_cos_lut[256];
static bool s_cos_lut_ready = false;

static void ensure_cos_lut(void) {
    if (s_cos_lut_ready) return;
    for (int i = 0; i < 256; ++i) {
        s_cos_lut[i] = cosf(CM2_TWO_PI_F * (float) i / 256.0f);
    }
    s_cos_lut_ready = true;
}

/* Demodulate zero_mean along homography row (row_off = 0 for u, 3 for v) onto 5x5 patches. */
static float demod_and_pool_5x5(const float* zero_mean, int size, const Cm2Homography* H,
                                int row_off, const float* gw, float step_px, float* scr_re,
                                float* scr_im, float raw_phase[5][5], float amp[5][5]) {
    ensure_cos_lut();
    const int PATCH_R = 8;
    const float half_c = 0.5f * (float) (size - 1);
    const float* r = H->h + row_off;

    for (int y = 0; y < size; ++y) {
        float dy = (float) y - half_c;
        float num_y = r[1] * dy + r[2];
        float den_y = H->h[7] * dy + H->h[8];
        for (int x = 0; x < size; ++x) {
            float dx = (float) x - half_c;
            float cyc = (r[0] * dx + num_y) / (H->h[6] * dx + den_y);
            int idx = ((int) floorf(cyc * 256.0f + 0.5f)) & 255;
            float val = zero_mean[y * size + x];
            /* exp(-i * 2*pi*cyc) = cos(2*pi*cyc) - i * sin(2*pi*cyc) */
            scr_re[y * size + x] = val * s_cos_lut[idx];
            scr_im[y * size + x] = -val * s_cos_lut[(idx - 64) & 255];
        }
    }

    float max_amp = 1e-6f;
    for (int pr = 0; pr < 5; ++pr) {
        int cy = (int) lroundf(half_c + ((float) pr - 2.0f) * step_px);
        for (int pc = 0; pc < 5; ++pc) {
            int cx = (int) lroundf(half_c + ((float) pc - 2.0f) * step_px);
            float sr = 0.0f, si = 0.0f;
            for (int dy = -PATCH_R; dy <= PATCH_R; ++dy) {
                int y = cy + dy;
                if (y < 0 || y >= size) continue;
                float wy = gw[dy + PATCH_R];
                const float* rrow = scr_re + y * size;
                const float* irow = scr_im + y * size;
                for (int dx = -PATCH_R; dx <= PATCH_R; ++dx) {
                    int x = cx + dx;
                    if (x < 0 || x >= size) continue;
                    float wt = wy * gw[dx + PATCH_R];
                    sr += wt * rrow[x]; si += wt * irow[x];
                }
            }
            float a = sqrtf(sr * sr + si * si);
            amp[pr][pc] = a;
            if (a > max_amp) max_amp = a;
            raw_phase[pr][pc] = atan2f(si, sr) / CM2_TWO_PI_F;
        }
    }
    return max_amp;
}

static void accum_gn_obs(float JTJ[8][8], float JTr[8], const float J[8], float resid, float wnorm) {
    if (wnorm <= 0.20f) return;
    float hub = (fabsf(resid) > 0.22f) ? (0.22f / fabsf(resid)) : 1.0f;
    float wt = wnorm * wnorm * hub;
    for (int a = 0; a < 8; ++a) {
        if (J[a] == 0.0f) continue;
        JTr[a] += wt * J[a] * resid;
        for (int b = a; b < 8; ++b) JTJ[a][b] += wt * J[a] * J[b];
    }
}

/*
 * Coarse-to-fine 8-DoF perspective homography refinement via 5x5 baseband carrier phase unwrapping.
 * Iterations 0..1 fit inner 3x3 patches (safe from phase wrap at 30 deg tilt); 2..4 fit all 5x5.
 */
static bool refine_perspective_homography(Cm2Lattice* lattice, const float* zero_mean, int size,
                                          float* scratch_re, float* scratch_im) {
    const int PATCH_R = 8;
    const float half_c = 0.5f * (float) (size - 1);
    const float step_px = (float) (size - 2 * PATCH_R - 4) / 4.0f;
    float gw[2 * 8 + 1];
    const float inv_2sig2 = 1.0f / (2.0f * 4.2f * 4.2f);
    for (int d = -PATCH_R; d <= PATCH_R; ++d) gw[d + PATCH_R] = expf(-(float) (d * d) * inv_2sig2);

    /* Center-outward BFS order for 5x5 patch phase unwrapping */
    static const int ord_r[25] = {2, 1, 2, 3, 2, 1, 1, 3, 3, 0, 2, 4, 2,
                                  0, 0, 1, 1, 3, 3, 4, 4, 0, 0, 4, 4};
    static const int ord_c[25] = {2, 2, 1, 2, 3, 1, 3, 1, 3, 2, 0, 2, 4,
                                  1, 3, 0, 4, 0, 4, 1, 3, 0, 4, 0, 4};
    static const int nr[4] = {-1, 1, 0, 0}, nc[4] = {0, 0, -1, 1};

    Cm2Homography H = lattice->H, best_H = H;
    float best_rms = 1e9f;

    for (int iter = 0; iter < 5; ++iter) {
        float du_raw[5][5], dv_raw[5][5], amp_u[5][5], amp_v[5][5];
        float max_au = demod_and_pool_5x5(zero_mean, size, &H, 0, gw, step_px,
                                          scratch_re, scratch_im, du_raw, amp_u);
        float max_av = demod_and_pool_5x5(zero_mean, size, &H, 3, gw, step_px,
                                          scratch_re, scratch_im, dv_raw, amp_v);

        /* Unwrap residual phases outward from center patch (2, 2) */
        float du[5][5], dv[5][5];
        uint8_t vis[5][5] = {{0}};
        du[2][2] = du_raw[2][2]; dv[2][2] = dv_raw[2][2]; vis[2][2] = 1;
        for (int idx = 1; idx < 25; ++idx) {
            int r = ord_r[idx], c = ord_c[idx];
            float ru = 0.0f, wu = 0.0f, rv = 0.0f, wv = 0.0f;
            for (int d = 0; d < 4; ++d) {
                int rr = r + nr[d], cc = c + nc[d];
                if (rr >= 0 && rr < 5 && cc >= 0 && cc < 5 && vis[rr][cc]) {
                    ru += amp_u[rr][cc] * du[rr][cc]; wu += amp_u[rr][cc];
                    rv += amp_v[rr][cc] * dv[rr][cc]; wv += amp_v[rr][cc];
                }
            }
            float pu = (wu > 0.0f) ? (ru / wu) : 0.0f, pv = (wv > 0.0f) ? (rv / wv) : 0.0f;
            du[r][c] = pu + wrap_half(du_raw[r][c] - pu);
            dv[r][c] = pv + wrap_half(dv_raw[r][c] - pv);
            vis[r][c] = 1;
        }

        float res_sum = 0.0f, wt_sum = 0.0f;
        for (int r = 0; r < 5; ++r) {
            for (int c = 0; c < 5; ++c) {
                float wu = amp_u[r][c] / max_au, wv = amp_v[r][c] / max_av;
                if (wu > 0.20f) { res_sum += wu * du[r][c] * du[r][c]; wt_sum += wu; }
                if (wv > 0.20f) { res_sum += wv * dv[r][c] * dv[r][c]; wt_sum += wv; }
            }
        }
        float rms = (wt_sum > 0.0f) ? sqrtf(res_sum / wt_sum) : 1.0f;
        if (rms < best_rms) { best_rms = rms; best_H = H; }
        if (iter >= 2 && rms < 0.004f) break;

        /* Assemble & solve 8x8 damped Gauss-Newton normal equations over active ring */
        float JTJ[8][8] = {{0}}, JTr[8] = {0}, dp[8];
        int ring = (iter < 2) ? 1 : 2;
        for (int pr = 2 - ring; pr <= 2 + ring; ++pr) {
            float py = ((float) pr - 2.0f) * step_px;
            for (int pc = 2 - ring; pc <= 2 + ring; ++pc) {
                float px = ((float) pc - 2.0f) * step_px;
                float w = H.h[6] * px + H.h[7] * py + H.h[8];
                if (fabsf(w) < 0.2f) continue;
                float inv_w = 1.0f / w;
                float uc = (H.h[0] * px + H.h[1] * py + H.h[2]) * inv_w;
                float vc = (H.h[3] * px + H.h[4] * py + H.h[5]) * inv_w;
                float Ju[8] = {px * inv_w, py * inv_w, inv_w, 0, 0, 0,
                               -uc * px * inv_w, -uc * py * inv_w};
                float Jv[8] = {0, 0, 0, px * inv_w, py * inv_w, inv_w,
                               -vc * px * inv_w, -vc * py * inv_w};
                accum_gn_obs(JTJ, JTr, Ju, du[pr][pc], amp_u[pr][pc] / max_au);
                accum_gn_obs(JTJ, JTr, Jv, dv[pr][pc], amp_v[pr][pc] / max_av);
            }
        }
        for (int a = 0; a < 8; ++a) {
            for (int b = 0; b < a; ++b) JTJ[a][b] = JTJ[b][a];
            JTJ[a][a] += (a >= 6) ? 1e-2f : 1e-4f;
        }
        if (!solve_8x8(JTJ, JTr, dp)) break;

        Cm2Homography cand = H;
        for (int a = 0; a < 8; ++a) cand.h[a] += dp[a];
        cand.h[8] = 1.0f;
        cand.h[2] = wrap_half(cand.h[2]);
        cand.h[5] = wrap_half(cand.h[5]);

        bool ok = true;
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sx = -1; sx <= 1; sx += 2) {
                float wc = cand.h[6] * ((float) sx * half_c) + cand.h[7] * ((float) sy * half_c) + 1.0f;
                if (wc < 0.25f || wc > 4.0f) ok = false;
            }
        }
        if (!ok) break;
        H = cand;
    }

    Cm2Homography best_inv;
    if (best_rms < 0.28f && cm2_homography_invert(&best_inv, &best_H)) {
        lattice->H = best_H;
        lattice->H_inv = best_inv;
        lattice->phase1 = best_H.h[2];
        lattice->phase2 = best_H.h[5];
        lattice->phase_residual = best_rms;
        lattice->perspective_refined = true;
        return true;
    }
    return false;
}

bool cm2_estimate_lattice(Cm2Lattice* lattice, const float* zero_mean, float* fft_re,
                          float* fft_im, float* scratch_win, int size, const Cm2Config* cfg,
                          float hint_freq) {
    memset(lattice, 0, sizeof(*lattice));
    cm2_apply_carrier_window(scratch_win, zero_mean, size);
    memcpy(fft_re, scratch_win, (size_t) (size * size) * sizeof(float));
    memset(fft_im, 0, (size_t) (size * size) * sizeof(float));
    cm2_fft_2d(fft_re, fft_im, size, false);

    /* Radial-shell whitening cancels isotropic optical defocus MTF exp(-2*pi^2*sigma^2*f^2). */
    const float fmin2 = cfg->min_freq * cfg->min_freq, fmax2 = cfg->max_freq * cfg->max_freq;
    const int half_n = size / 2;
    float rad_sum[CM2_FRAME_SIZE] = {0}, rad_mean[CM2_FRAME_SIZE];
    int rad_cnt[CM2_FRAME_SIZE] = {0};

    for (int fy = 0; fy <= half_n; ++fy) {
        for (int fx = -half_n + 1; fx <= half_n; ++fx) {
            if (fy == 0 && fx <= 0) continue;
            float f2 = (float) (fx * fx + fy * fy);
            if (f2 < fmin2 || f2 > fmax2) continue;
            int rbin = clamp_rbin(sqrtf(f2)), ix = (fx < 0) ? (fx + size) : fx;
            float re = fft_re[fy * size + ix], im = fft_im[fy * size + ix];
            rad_sum[rbin] += re * re + im * im;
            ++rad_cnt[rbin];
        }
    }
    for (int r = 0; r < CM2_FRAME_SIZE; ++r) {
        float s = 0.0f; int c = 0;
        for (int dr = -1; dr <= 1; ++dr) {
            if (r + dr >= 0 && r + dr < CM2_FRAME_SIZE) { s += rad_sum[r + dr]; c += rad_cnt[r + dr]; }
        }
        rad_mean[r] = (c > 0 && s > 1e-9f) ? (s / (float) c) : 1e-9f;
    }

    /* Find primary carrier peak k1 in upper half-plane */
    float best1_score = 0.0f, best1_snr = 0.0f;
    int best1_fx = 0, best1_fy = 0;
    for (int fy = 0; fy <= half_n; ++fy) {
        for (int fx = -half_n + 1; fx <= half_n; ++fx) {
            if (fy == 0 && fx <= 0) continue;
            float f2 = (float) (fx * fx + fy * fy);
            if (f2 < fmin2 || f2 > fmax2) continue;
            float r = sqrtf(f2);
            int ix = (fx < 0) ? (fx + size) : fx;
            float re = fft_re[fy * size + ix], im = fft_im[fy * size + ix];
            float pw = re * re + im * im, snr = pw / rad_mean[clamp_rbin(r)];
            float score = snr * sqrtf(sqrtf(pw));
            if (hint_freq > 0.0f) {
                float df = r - hint_freq;
                score *= 1.0f + 0.12f * expf(-0.08f * df * df);
            }
            if (score > best1_score) {
                best1_score = score; best1_snr = snr; best1_fx = fx; best1_fy = fy;
            }
        }
    }
    lattice->snr1 = best1_snr;
    if (lattice->snr1 < cfg->min_carrier_snr) return false;

    float k1x = (float) best1_fx, k1y = (float) best1_fy, c1_re = 0.0f, c1_im = 0.0f;
    refine_carrier_peak(scratch_win, size, &k1x, &k1y, &c1_re, &c1_im);
    float k1_mag = sqrtf(k1x * k1x + k1y * k1y);
    if (k1_mag < cfg->min_freq * 0.85f) return false;

    /* Guard against k1 locking onto diagonal sum harmonic (f1 + f2) at sqrt(2)*f */
    {
        float h1x = 0.5f * (k1x + k1y), h1y = 0.5f * (k1y - k1x);
        float h2x = 0.5f * (k1x - k1y), h2y = 0.5f * (k1x + k1y);
        float h_mag = sqrtf(h1x * h1x + h1y * h1y);
        if (h_mag >= cfg->min_freq) {
            float hr1, hi1, hr2, hi2;
            eval_centered_dft(scratch_win, size, h1x, h1y, &hr1, &hi1);
            eval_centered_dft(scratch_win, size, h2x, h2y, &hr2, &hi2);
            int rbh = clamp_rbin(h_mag);
            float hp1 = hr1 * hr1 + hi1 * hi1, hp2 = hr2 * hr2 + hi2 * hi2;
            float k1_pow = c1_re * c1_re + c1_im * c1_im;
            float hs1 = hp1 / rad_mean[rbh], hs2 = hp2 / rad_mean[rbh];
            if (hs1 >= cfg->min_carrier_snr && hs2 >= cfg->min_carrier_snr &&
                (hp1 + hp2) > 1.2f * k1_pow) {
                if (hp1 >= hp2) { k1x = h1x; k1y = h1y; lattice->snr1 = hs1; }
                else            { k1x = h2x; k1y = h2y; lattice->snr1 = hs2; }
                refine_carrier_peak(scratch_win, size, &k1x, &k1y, &c1_re, &c1_im);
                k1_mag = sqrtf(k1x * k1x + k1y * k1y);
            }
        }
    }

    /* Find secondary peak k2 roughly orthogonal to k1 (angle in [55,125] deg, |k2|/|k1| in [0.55,1.80]) */
    float best2_score = 0.0f, best2_snr = 0.0f;
    int best2_fx = 0, best2_fy = 0;
    for (int fy = -half_n + 1; fy <= half_n; ++fy) {
        for (int fx = -half_n + 1; fx <= half_n; ++fx) {
            float f2 = (float) (fx * fx + fy * fy);
            if (f2 < fmin2 || f2 > fmax2) continue;
            float r = sqrtf(f2);
            if (r < 0.55f * k1_mag || r > 1.80f * k1_mag) continue;
            if (k1x * (float) fy - k1y * (float) fx <= 0.0f) continue;
            float dot = k1x * (float) fx + k1y * (float) fy;
            if (fabsf(dot) > 0.5736f * k1_mag * r) continue;
            int ix = (fx < 0) ? (fx + size) : fx, iy = (fy < 0) ? (fy + size) : fy;
            float re = fft_re[iy * size + ix], im = fft_im[iy * size + ix];
            float pw = re * re + im * im, snr = pw / rad_mean[clamp_rbin(r)];
            float dr = (r - k1_mag) / k1_mag, cos_a = dot / (k1_mag * r);
            float score = snr * sqrtf(sqrtf(pw)) * (1.0f + 0.35f * expf(-4.0f * (dr * dr + cos_a * cos_a)));
            if (score > best2_score) {
                best2_score = score; best2_snr = snr; best2_fx = fx; best2_fy = fy;
            }
        }
    }

    lattice->snr2 = best2_snr;
    float k2x, k2y, c2_re = 1.0f, c2_im = 0.0f;
    bool two_axis = (lattice->snr2 >= cfg->min_carrier_snr * 0.70f);
    if (two_axis) {
        k2x = (float) best2_fx; k2y = (float) best2_fy;
        refine_carrier_peak(scratch_win, size, &k2x, &k2y, &c2_re, &c2_im);
        if (k1x * k2y - k1y * k2x < 0.0f) { k2x = -k2x; k2y = -k2y; c2_im = -c2_im; }

        /* Secondary diagonal-harmonic guard on (k1, k2) pair */
        float h1x = 0.5f * (k1x + k2x), h1y = 0.5f * (k1y + k2y);
        float h2x = 0.5f * (k2x - k1x), h2y = 0.5f * (k2y - k1y);
        float hm1 = sqrtf(h1x * h1x + h1y * h1y), hm2 = sqrtf(h2x * h2x + h2y * h2y);
        if (hm1 >= cfg->min_freq && hm2 >= cfg->min_freq) {
            float hr1, hi1, hr2, hi2;
            eval_centered_dft(scratch_win, size, h1x, h1y, &hr1, &hi1);
            eval_centered_dft(scratch_win, size, h2x, h2y, &hr2, &hi2);
            float hp1 = hr1 * hr1 + hi1 * hi1, hp2 = hr2 * hr2 + hi2 * hi2;
            float kpow = (c1_re * c1_re + c1_im * c1_im) + (c2_re * c2_re + c2_im * c2_im);
            float hs1 = hp1 / rad_mean[clamp_rbin(hm1)], hs2 = hp2 / rad_mean[clamp_rbin(hm2)];
            if (hs1 >= cfg->min_carrier_snr && hs2 >= cfg->min_carrier_snr * 0.70f &&
                (hp1 + hp2) > 0.8f * kpow) {
                k1x = h1x; k1y = h1y; k2x = h2x; k2y = h2y;
                refine_carrier_peak(scratch_win, size, &k1x, &k1y, &c1_re, &c1_im);
                refine_carrier_peak(scratch_win, size, &k2x, &k2y, &c2_re, &c2_im);
                if (k1x * k2y - k1y * k2x < 0.0f) { k2x = -k2x; k2y = -k2y; c2_im = -c2_im; }
                lattice->snr1 = hs1; lattice->snr2 = hs2;
            }
        }
    } else if (cfg->enable_single_axis && lattice->snr1 >= cfg->min_carrier_snr * 2.0f) {
        k2x = -k1y; k2y = k1x; /* Synthesize orthogonal axis for 1D directional-blur survival */
    } else {
        return false;
    }

    float k2_mag = sqrtf(k2x * k2x + k2y * k2y);
    k1_mag = sqrtf(k1x * k1x + k1y * k1y);
    if (k2_mag < cfg->min_freq * 0.85f) return false;

    float inv_n = 1.0f / (float) size;
    lattice->k1.x = k1x; lattice->k1.y = k1y;
    lattice->k2.x = k2x; lattice->k2.y = k2y;
    lattice->pitch1 = (float) size / k1_mag;
    lattice->pitch2 = (float) size / k2_mag;
    lattice->phase1 = atan2f(c1_im, c1_re) / CM2_TWO_PI_F;
    lattice->phase2 = two_axis ? (atan2f(c2_im, c2_re) / CM2_TWO_PI_F) : 0.0f;
    Cm2Homography H0 = {{k1x * inv_n, k1y * inv_n, lattice->phase1,
                         k2x * inv_n, k2y * inv_n, lattice->phase2, 0.0f, 0.0f, 1.0f}};
    lattice->H = H0;
    if (!cm2_homography_invert(&lattice->H_inv, &lattice->H)) return false;
    lattice->valid = true;

    if (cfg->enable_perspective && two_axis) {
        refine_perspective_homography(lattice, zero_mean, size, fft_re, fft_im);
    }
    return true;
}

bool cm2_build_ortho_lattice_from_k1(Cm2Lattice* out, const Cm2Lattice* src,
                                     const float* zero_mean, float* scratch_win, int size) {
    if (!src->valid) return false;
    *out = *src;
    float k1x = src->k1.x, k1y = src->k1.y, k2x = -k1y, k2y = k1x;
    cm2_apply_carrier_window(scratch_win, zero_mean, size);
    float c1_re, c1_im, c2_re, c2_im;
    eval_centered_dft(scratch_win, size, k1x, k1y, &c1_re, &c1_im);
    eval_centered_dft(scratch_win, size, k2x, k2y, &c2_re, &c2_im);

    float inv_n = 1.0f / (float) size;
    out->k2.x = k2x; out->k2.y = k2y; out->pitch2 = src->pitch1;
    out->phase1 = atan2f(c1_im, c1_re) / CM2_TWO_PI_F;
    out->phase2 = atan2f(c2_im, c2_re) / CM2_TWO_PI_F;
    Cm2Homography H0 = {{k1x * inv_n, k1y * inv_n, out->phase1,
                         k2x * inv_n, k2y * inv_n, out->phase2, 0.0f, 0.0f, 1.0f}};
    out->H = H0;
    out->perspective_refined = false;
    return cm2_homography_invert(&out->H_inv, &out->H);
}
