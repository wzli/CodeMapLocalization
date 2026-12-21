#include "cm2_vo.h"

#include "cm2_fft.h"
#include <math.h>
#include <string.h>

void cm2_vo_reset(Cm2VoState* vo) { memset(vo, 0, sizeof(*vo)); }

/*
 * Guizar-Sicairos (2008) localized DFT upsampling around integer BLPOC peak (shift_x, shift_y).
 * Evaluates a coarse 7x7 grid (0.20 px) then a fine 7x7 grid (0.05 px) over band-limited bins.
 */
static void guizar_sicairos_refine(const float* cps_re, const float* cps_im, int n, int max_r2,
                                   float* shift_x, float* shift_y) {
    const int half = n / 2;
    const float inv_n = 1.0f / (float) n;
    float best_x = *shift_x, best_y = *shift_y, best_val = -1e30f;
    static const float steps[2] = {0.20f, 0.05f};

    for (int pass = 0; pass < 2; ++pass) {
        float st = steps[pass], cx0 = best_x, cy0 = best_y;
        for (int dy = -3; dy <= 3; ++dy) {
            float ty = cy0 + (float) dy * st;
            float ey_re[CM2_VO_SIZE], ey_im[CM2_VO_SIZE];
            for (int iy = 0; iy < n; ++iy) {
                int ky = (iy <= half) ? iy : (iy - n);
                float a = CM2_TWO_PI_F * (float) ky * ty * inv_n;
                ey_re[iy] = cosf(a); ey_im[iy] = sinf(a);
            }
            for (int dx = -3; dx <= 3; ++dx) {
                float tx = cx0 + (float) dx * st;
                float ex_re[CM2_VO_SIZE], ex_im[CM2_VO_SIZE];
                for (int ix = 0; ix < n; ++ix) {
                    int kx = (ix <= half) ? ix : (ix - n);
                    float a = CM2_TWO_PI_F * (float) kx * tx * inv_n;
                    ex_re[ix] = cosf(a); ex_im[ix] = sinf(a);
                }
                float val = 0.0f;
                for (int iy = 0; iy < n; ++iy) {
                    int ky = (iy <= half) ? iy : (iy - n);
                    if (ky * ky > max_r2) continue;
                    float r_re = 0.0f, r_im = 0.0f;
                    const float* row_re = cps_re + iy * n;
                    const float* row_im = cps_im + iy * n;
                    for (int ix = 0; ix < n; ++ix) {
                        int kx = (ix <= half) ? ix : (ix - n);
                        if (kx * kx + ky * ky > max_r2) continue;
                        r_re += row_re[ix] * ex_re[ix] - row_im[ix] * ex_im[ix];
                        r_im += row_re[ix] * ex_im[ix] + row_im[ix] * ex_re[ix];
                    }
                    val += r_re * ey_re[iy] - r_im * ey_im[iy];
                }
                if (val > best_val) { best_val = val; best_x = tx; best_y = ty; }
            }
        }
    }
    *shift_x = best_x;
    *shift_y = best_y;
}

static inline float median3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { b = c; if (a > b) b = a; }
    return b;
}

bool cm2_vo_update(Cm2VoState* vo, const float* zero_mean, int frame_size, const Cm2Config* cfg) {
    const int n = CM2_VO_SIZE, half = n / 2;
    const size_t nbytes = (size_t) (n * n) * sizeof(float);
    (void) frame_size;

    /* 2x2 bin the 64x64 zero-mean frame into 32x32 with a 2D Hann window */
    float hann[CM2_VO_SIZE];
    for (int i = 0; i < n; ++i) {
        hann[i] = 0.5f * (1.0f - cosf(CM2_TWO_PI_F * (float) i / (float) (n - 1)));
    }
    float cur_energy = 0.0f;
    for (int y = 0; y < n; ++y) {
        const float* r0 = zero_mean + (2 * y) * CM2_FRAME_SIZE;
        const float* r1 = r0 + CM2_FRAME_SIZE;
        for (int x = 0; x < n; ++x) {
            float avg = 0.25f * (r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1]);
            float wv = avg * hann[y] * hann[x];
            cur_energy += wv * wv;
            vo->cur_fft_re[y * n + x] = wv;
            vo->cur_fft_im[y * n + x] = 0.0f;
        }
    }

    /* Never overwrite prev_fft with a blank/uniform frame */
    if (cur_energy < 1e-3f) {
        vo->last_dx_px = vo->last_dy_px = vo->peak_ratio = 0.0f;
        return false;
    }

    cm2_fft_2d(vo->cur_fft_re, vo->cur_fft_im, n, false);
    if (!vo->has_prev) {
        memcpy(vo->prev_fft_re, vo->cur_fft_re, nbytes);
        memcpy(vo->prev_fft_im, vo->cur_fft_im, nbytes);
        vo->has_prev = true;
        vo->last_dx_px = vo->last_dy_px = vo->peak_ratio = 0.0f;
        return false;
    }

    /*
     * Band-Limited Phase-Only Correlation (Takita et al. 2003):
     *   CPS = prev * conj(cur) / |prev * conj(cur)|  for 1 <= r <= vo_bandlimit_radius
     * Stash CPS in cur_fft_re/im after advancing prev_fft so zero stack buffers are needed.
     */
    const int rmax2 = (int) cfg->vo_bandlimit_radius * (int) cfg->vo_bandlimit_radius;
    for (int iy = 0; iy < n; ++iy) {
        int ky = (iy <= half) ? iy : (iy - n);
        for (int ix = 0; ix < n; ++ix) {
            int kx = (ix <= half) ? ix : (ix - n);
            int r2 = kx * kx + ky * ky, idx = iy * n + ix;
            if (r2 == 0 || r2 > rmax2) {
                vo->corr_re[idx] = vo->corr_im[idx] = 0.0f;
                continue;
            }
            float pr = vo->prev_fft_re[idx], pi = vo->prev_fft_im[idx];
            float cr = vo->cur_fft_re[idx],  ci = vo->cur_fft_im[idx];
            float xr = pr * cr + pi * ci,    xi = pi * cr - pr * ci;
            float mag = sqrtf(xr * xr + xi * xi);
            float inv_m = (mag > 1e-6f) ? (1.0f / mag) : 0.0f;
            vo->corr_re[idx] = xr * inv_m;
            vo->corr_im[idx] = xi * inv_m;
        }
    }

    memcpy(vo->prev_fft_re, vo->cur_fft_re, nbytes);
    memcpy(vo->prev_fft_im, vo->cur_fft_im, nbytes);
    memcpy(vo->cur_fft_re, vo->corr_re, nbytes);
    memcpy(vo->cur_fft_im, vo->corr_im, nbytes);
    cm2_fft_2d(vo->corr_re, vo->corr_im, n, true);

    float max_p = 0.0f, sum_p = 0.0f;
    int peak_x = 0, peak_y = 0;
    for (int y = 0; y < n; ++y) {
        for (int x = 0; x < n; ++x) {
            float v = vo->corr_re[y * n + x];
            float p = (v > 0.0f) ? (v * v) : 0.0f;
            sum_p += p;
            if (p > max_p) { max_p = p; peak_x = x; peak_y = y; }
        }
    }

    vo->peak_ratio = (sum_p > 1e-12f) ? (max_p / sum_p) : 0.0f;
    if (max_p <= 0.0f || vo->peak_ratio < cfg->vo_peak_threshold) {
        vo->last_dx_px = vo->last_dy_px = 0.0f;
        return false;
    }

    float sx = (peak_x > half) ? (float) (peak_x - n) : (float) peak_x;
    float sy = (peak_y > half) ? (float) (peak_y - n) : (float) peak_y;
    guizar_sicairos_refine(vo->cur_fft_re, vo->cur_fft_im, n, rmax2, &sx, &sy);

    /* Scale 2x-binned shift back to full 64x64 pixels with cold-start-free median3 filter */
    float raw_dx = 2.0f * sx, raw_dy = 2.0f * sy;
    if (!vo->has_vel_history) {
        vo->prev_dx[0] = vo->prev_dx[1] = vo->last_dx_px = raw_dx;
        vo->prev_dy[0] = vo->prev_dy[1] = vo->last_dy_px = raw_dy;
        vo->has_vel_history = true;
    } else {
        vo->last_dx_px = median3(raw_dx, vo->prev_dx[0], vo->prev_dx[1]);
        vo->last_dy_px = median3(raw_dy, vo->prev_dy[0], vo->prev_dy[1]);
        vo->prev_dx[1] = vo->prev_dx[0]; vo->prev_dx[0] = raw_dx;
        vo->prev_dy[1] = vo->prev_dy[0]; vo->prev_dy[0] = raw_dy;
    }
    return true;
}
