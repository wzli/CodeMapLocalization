#include "cm2_fft.h"
#include "cm2_types.h"

#include <math.h>

static void transpose_2d(float* re, float* im, int n) {
    for (int r = 0; r < n; ++r) {
        for (int c = r + 1; c < n; ++c) {
            int a = r * n + c, b = c * n + r;
            float tr = re[a], ti = im[a];
            re[a] = re[b]; im[a] = im[b];
            re[b] = tr;    im[b] = ti;
        }
    }
}

void cm2_fft_1d(float* re, float* im, int n, bool inverse) {
    /* Bit-reversal permutation */
    for (int i = 1, j = 0; i < n; ++i) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = re[i], ti = im[i];
            re[i] = re[j]; im[i] = im[j];
            re[j] = tr;    im[j] = ti;
        }
    }

    /* Iterative radix-2 Cooley-Tukey */
    const float sign = inverse ? 1.0f : -1.0f;
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        float ang = sign * CM2_TWO_PI_F / (float) len;
        float wlen_re = cosf(ang), wlen_im = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float w_re = 1.0f, w_im = 0.0f;
            for (int j = 0; j < half; ++j) {
                int u = i + j, v = u + half;
                float vr = re[v] * w_re - im[v] * w_im;
                float vi = re[v] * w_im + im[v] * w_re;
                re[v] = re[u] - vr; im[v] = im[u] - vi;
                re[u] += vr;        im[u] += vi;
                float next_re = w_re * wlen_re - w_im * wlen_im;
                w_im = w_re * wlen_im + w_im * wlen_re;
                w_re = next_re;
            }
        }
    }

    if (inverse) {
        float inv_n = 1.0f / (float) n;
        for (int i = 0; i < n; ++i) {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
}

void cm2_fft_2d(float* re, float* im, int n, bool inverse) {
    for (int r = 0; r < n; ++r) cm2_fft_1d(re + r * n, im + r * n, n, inverse);
    transpose_2d(re, im, n);
    for (int r = 0; r < n; ++r) cm2_fft_1d(re + r * n, im + r * n, n, inverse);
    transpose_2d(re, im, n);
}
