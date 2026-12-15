/* ESP32 SIMD-accelerated FFT backend (replaces core/src/cm2_fft.c under ESP-IDF). */

#include "cm2_fft.h"
#include "cm2_types.h"
#include "esp_dsp.h"

#include <assert.h>

static float s_interleaved[2 * CM2_FRAME_SIZE];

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
    assert(n <= CM2_FRAME_SIZE);
    const float isign = inverse ? -1.0f : 1.0f;
    for (int i = 0; i < n; ++i) {
        s_interleaved[2 * i] = re[i];
        s_interleaved[2 * i + 1] = isign * im[i];
    }
    esp_err_t err = dsps_fft2r_fc32(s_interleaved, n);
    err |= dsps_bit_rev_fc32(s_interleaved, n);
    assert(err == ESP_OK);
    (void) err;

    const float scale = inverse ? (1.0f / (float) n) : 1.0f;
    for (int i = 0; i < n; ++i) {
        re[i] = s_interleaved[2 * i] * scale;
        im[i] = s_interleaved[2 * i + 1] * (isign * scale);
    }
}

void cm2_fft_2d(float* re, float* im, int n, bool inverse) {
    for (int r = 0; r < n; ++r) cm2_fft_1d(re + r * n, im + r * n, n, inverse);
    transpose_2d(re, im, n);
    for (int r = 0; r < n; ++r) cm2_fft_1d(re + r * n, im + r * n, n, inverse);
    transpose_2d(re, im, n);
}
