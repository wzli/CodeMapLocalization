#pragma once
#include <stdbool.h>

/* Portable radix-2 FFT (swapped for esp-dsp in esp32/components/codemap2/cm2_fft_esp32.c). */
void cm2_fft_1d(float* re, float* im, int n, bool inverse);
void cm2_fft_2d(float* re, float* im, int n, bool inverse);
