/*
 * ESP32-CAM Reference Firmware for CodeMapLocalization v2.
 * Static Cm2Context (~94 KB DRAM, zero malloc, <3 KB stack), 32.1 KB flash index,
 * spinlock-safe Core 1 -> Core 0 telemetry, optional pulsed LED strobe for OV2640,
 * and CONFIG_CM2_QEMU_SELFTEST mode for full FreeRTOS + esp-dsp verification on QEMU.
 */

#include "cm2_pipeline.h"
#include "driver/gpio.h"
#include "esp_dsp.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifndef CONFIG_CM2_QEMU_SELFTEST
#include "esp_camera.h"
#else
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include <math.h>
#endif

#include <stdio.h>
#include <string.h>

static const char* TAG = "cm2_esp32";
static Cm2Context s_ctx;

#ifdef CONFIG_CM2_QEMU_SELFTEST
static uint8_t s_test_frame[CM2_FRAME_SIZE * CM2_FRAME_SIZE];

/* Compact 2x2 supersampled 3D projective renderer for on-target QEMU validation. */
static void render_qemu_frame(uint8_t* out, float cam_x, float cam_y, float theta, float ppc,
                              float pitch_deg, float roll_deg, float vig, float noise_std,
                              uint32_t* rng) {
    const int N = CM2_FRAME_SIZE;
    const float half_c = 0.5f * (float) (N - 1), f_px = 64.0f, z_cam = f_px / ppc;
    float cz = cosf(theta), sz = sinf(theta);
    float cp = cosf(pitch_deg * CM2_PI_F / 180.0f), sp = sinf(pitch_deg * CM2_PI_F / 180.0f);
    float cr = cosf(roll_deg * CM2_PI_F / 180.0f),  sr = sinf(roll_deg * CM2_PI_F / 180.0f);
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
            for (int sy = 0; sy < 2; ++sy) {
                float ry = (((float) py + ((float) sy + 0.5f) * 0.5f - 0.5f) - half_c) / f_px;
                for (int sx = 0; sx < 2; ++sx) {
                    float rx = (((float) px + ((float) sx + 0.5f) * 0.5f - 0.5f) - half_c) / f_px;
                    float t = z_cam / (R[2][0] * rx + R[2][1] * ry + R[2][2]);
                    float gx = ox + t * (R[0][0] * rx + R[0][1] * ry + R[0][2]);
                    float gy = oy + t * (R[1][0] * rx + R[1][1] * ry + R[1][2]);
                    int ix = (int) lroundf(gx), iy = (int) lroundf(gy);
                    if (ix >= 0 && ix < CM2_DEFAULT_INDEX.x_length && iy >= 0 &&
                        iy < CM2_DEFAULT_INDEX.y_length && fabsf(gx - (float) ix) <= 0.3125f &&
                        fabsf(gy - (float) iy) <= 0.3125f) {
                        uint8_t bx = cm2_index_get_axis_bit(&CM2_DEFAULT_INDEX, CM2_AXIS_X, (uint16_t) ix);
                        uint8_t by = cm2_index_get_axis_bit(&CM2_DEFAULT_INDEX, CM2_AXIS_Y, (uint16_t) iy);
                        if (bx ^ by) acc += 255.0f;
                    }
                }
            }
            float nx = ((float) px - half_c) / half_c, ny = ((float) py - half_c) / half_c;
            float val = (acc * 0.25f) * expf(-vig * (nx * nx + ny * ny));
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

static void qemu_selftest_task(void* arg) {
    (void) arg;
    vTaskDelay(pdMS_TO_TICKS(50)); /* let main_task finish cleanup before heap snapshot */
    Cm2Config cfg = cm2_default_config();
    uint32_t rng = 12345u;
    int passed = 0, total = 0;

    typedef struct {
        const char* name;
        float x, y, th, ppc, pitch, roll, vig, noise;
    } Case;
    static const Case cases[] = {
            {"clean_0deg_3.1",   1200.25f, 2400.75f,  0.00f, 3.1f,  0.0f,   0.0f, 0.0f,  0.0f},
            {"rot_2.4ppc",       3100.60f, 1500.30f,  1.23f, 2.4f,  0.0f,   0.0f, 0.0f,  0.0f},
            {"rot_3.7ppc",       4500.40f, 5200.80f, -2.35f, 3.7f,  0.0f,   0.0f, 0.0f,  0.0f},
            {"tilt_20_-15deg",   2200.40f, 3300.65f,  0.70f, 3.1f, 20.0f, -15.0f, 0.0f,  0.0f},
            {"vig_noise_18",     5100.20f, 4100.90f, -1.10f, 3.1f, 10.0f,  -8.0f, 1.3f, 18.0f},
    };

    printf("\n=== ESP32 (Xtensa LX6) QEMU SELF-TEST & CYCLE BENCHMARK ===\n");
    printf("sizeof(Cm2Context) = %u bytes (%.1f KB DRAM)\n",
           (unsigned) sizeof(Cm2Context), (double) sizeof(Cm2Context) / 1024.0);

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const Case* c = &cases[i];
        cm2_init(&s_ctx, &CM2_DEFAULT_INDEX, &cfg);
        render_qemu_frame(s_test_frame, c->x, c->y, c->th, c->ppc, c->pitch, c->roll, c->vig,
                          c->noise, &rng);
        uint32_t c0 = esp_cpu_get_cycle_count();
        Cm2FixStatus st = cm2_process_frame(&s_ctx, s_test_frame);
        uint32_t cyc = esp_cpu_get_cycle_count() - c0;
        float err = sqrtf((s_ctx.pose.x - c->x) * (s_ctx.pose.x - c->x) +
                          (s_ctx.pose.y - c->y) * (s_ctx.pose.y - c->y));
        float yerr = fabsf(cm2_wrap_angle(s_ctx.pose.theta - c->th)) * 180.0f / CM2_PI_F;
        bool ok = (st == CM2_FIX_FULL && err < 0.35f && yerr < 6.0f);
        ++total;
        if (ok) ++passed;
        printf("  [%s] %-16s st=%d err=%.3fc yaw=%.2fdeg R2=%.2f cycles=%lu (%.2f ms @240MHz)\n",
               ok ? "PASS" : "FAIL", c->name, (int) st, (double) err, (double) yerr,
               (double) s_ctx.grid.rank1_r2, (unsigned long) cyc, (double) cyc / 240000.0);
    }

    /* Multi-frame tracked trajectory (5 frames) + zero-malloc heap invariant check */
    cm2_init(&s_ctx, &CM2_DEFAULT_INDEX, &cfg);
    bool traj_ok = true;
    uint32_t tracked_cyc = 0;
    size_t heap_before = esp_get_free_heap_size();
    for (int k = 0; k < 5; ++k) {
        float tx = 1800.0f + 1.2f * (float) k, ty = 2900.0f - 0.7f * (float) k, th = 0.4f + 0.05f * (float) k;
        render_qemu_frame(s_test_frame, tx, ty, th, 3.1f, 8.0f, -5.0f, 0.7f, 8.0f, &rng);
        uint32_t c0 = esp_cpu_get_cycle_count();
        Cm2FixStatus st = cm2_process_frame(&s_ctx, s_test_frame);
        tracked_cyc = esp_cpu_get_cycle_count() - c0;
        float err = sqrtf((s_ctx.pose.x - tx) * (s_ctx.pose.x - tx) +
                          (s_ctx.pose.y - ty) * (s_ctx.pose.y - ty));
        if (st != CM2_FIX_FULL || err >= 0.45f) traj_ok = false;
    }
    size_t heap_after = esp_get_free_heap_size();
    ++total;
    if (traj_ok) ++passed;
    printf("  [%s] %-16s tracked_cycles=%lu (%.2f ms @240MHz -> %.1f FPS)\n",
           traj_ok ? "PASS" : "FAIL", "5f_trajectory", (unsigned long) tracked_cyc,
           (double) tracked_cyc / 240000.0, 240000000.0 / (double) tracked_cyc);

    /* Per-stage cycle breakdown on the last tracked frame (for embedded bottleneck analysis) */
    uint32_t t0 = esp_cpu_get_cycle_count();
    cm2_remove_local_mean(s_ctx.zero_mean, s_test_frame, s_ctx.scratch.img, CM2_FRAME_SIZE, 5);
    uint32_t t1 = esp_cpu_get_cycle_count();
    cm2_vo_update(&s_ctx.vo, s_ctx.zero_mean, CM2_FRAME_SIZE, &s_ctx.cfg);
    uint32_t t2 = esp_cpu_get_cycle_count();
    cm2_estimate_lattice(&s_ctx.lattice, s_ctx.zero_mean, s_ctx.fft_re, s_ctx.fft_im,
                         s_ctx.scratch.img, CM2_FRAME_SIZE, &s_ctx.cfg, s_ctx.last_carrier_freq);
    uint32_t t3 = esp_cpu_get_cycle_count();
    cm2_sample_lattice(&s_ctx.grid, s_ctx.zero_mean, CM2_FRAME_SIZE, &s_ctx.lattice);
    cm2_rank1_svd(&s_ctx.grid, s_ctx.fft_re);
    uint32_t t4 = esp_cpu_get_cycle_count();
    cm2_decode_grid(&s_ctx.decode, &s_ctx.grid, &s_ctx.lattice, s_ctx.index, &s_ctx.cfg, &s_ctx.pose);
    uint32_t t5 = esp_cpu_get_cycle_count();
    printf("  Stage breakdown (ms @240MHz): mean=%.2f  vo=%.2f  carrier+H=%.2f  sample+svd=%.2f  decode=%.2f\n",
           (double) (t1 - t0) / 240000.0, (double) (t2 - t1) / 240000.0,
           (double) (t3 - t2) / 240000.0, (double) (t4 - t3) / 240000.0,
           (double) (t5 - t4) / 240000.0);

    /* Blank frame safety check */
    memset(s_test_frame, 90, sizeof(s_test_frame));
    Cm2FixStatus blank_st = cm2_process_frame(&s_ctx, s_test_frame);
    bool blank_ok = (blank_st == CM2_FIX_NONE && !isnan(s_ctx.pose.x));
    ++total;
    if (blank_ok) ++passed;
    printf("  [%s] %-16s st=%d\n", blank_ok ? "PASS" : "FAIL", "blank_frame", (int) blank_st);

    UBaseType_t hwm_bytes = uxTaskGetStackHighWaterMark(NULL);
    bool mem_ok = (heap_before == heap_after) && (hwm_bytes >= 2048);
    printf("  Stack HWM remaining: %u / 8192 bytes (peak used: %u bytes)\n",
           (unsigned) hwm_bytes, (unsigned) (8192 - hwm_bytes));
    printf("  Free DRAM heap: before=%u after=%u delta=%d bytes\n",
           (unsigned) heap_before, (unsigned) heap_after, (int) (heap_after - heap_before));
    if (passed == total && mem_ok) {
        printf("ALL ESP32 QEMU TESTS PASSED (%d/%d)\n", passed, total);
    } else {
        printf("ESP32 QEMU TESTS FAILED (%d/%d, mem_ok=%d)\n", passed, total, (int) mem_ok);
    }
    fflush(stdout);
    vTaskDelete(NULL);
}

#else /* Production OV2640 ESP32-CAM firmware */

static uint8_t s_crop_buf[CM2_FRAME_SIZE * CM2_FRAME_SIZE];

typedef struct {
    int64_t timestamp_us;
    uint32_t frame, compute_us, drift_frames;
    int status;
    float x, y, theta, quality, rank1_r2, scale;
} Cm2TelemetrySnapshot;

static portMUX_TYPE s_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static Cm2TelemetrySnapshot s_snapshot;
static TaskHandle_t s_log_task = NULL;

#ifdef CONFIG_CM2_STROBE_GPIO
#define CM2_STROBE_GPIO ((gpio_num_t) CONFIG_CM2_STROBE_GPIO)
#else
#define CM2_STROBE_GPIO GPIO_NUM_4
#endif
#ifdef CONFIG_CM2_STROBE_US
#define CM2_STROBE_US CONFIG_CM2_STROBE_US
#else
#define CM2_STROBE_US 150
#endif

static const uint8_t* prepare_64x64_gray(const camera_fb_t* fb) {
    if (fb->format != PIXFORMAT_GRAYSCALE || fb->width < CM2_FRAME_SIZE ||
        fb->height < CM2_FRAME_SIZE) {
        return NULL;
    }
    if (fb->width == CM2_FRAME_SIZE && fb->height == CM2_FRAME_SIZE) return fb->buf;
    int x0 = ((int) fb->width - CM2_FRAME_SIZE) / 2;
    int y0 = ((int) fb->height - CM2_FRAME_SIZE) / 2;
    for (int y = 0; y < CM2_FRAME_SIZE; ++y) {
        memcpy(s_crop_buf + y * CM2_FRAME_SIZE, fb->buf + (y0 + y) * (int) fb->width + x0,
               CM2_FRAME_SIZE);
    }
    return s_crop_buf;
}

static void localization_task(void* arg) {
    (void) arg;
    Cm2Config cfg = cm2_default_config();
    cm2_init(&s_ctx, &CM2_DEFAULT_INDEX, &cfg);

    for (;;) {
#ifdef CONFIG_CM2_PULSED_STROBE_ENABLE
        gpio_set_level(CM2_STROBE_GPIO, 1);
        esp_rom_delay_us(CM2_STROBE_US);
        gpio_set_level(CM2_STROBE_GPIO, 0);
#endif
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) { ESP_LOGW(TAG, "Camera capture failed"); vTaskDelay(1); continue; }

        int64_t t0 = esp_timer_get_time();
        const uint8_t* frame64 = prepare_64x64_gray(fb);
        Cm2FixStatus st = frame64 ? cm2_process_frame(&s_ctx, frame64) : CM2_FIX_NONE;
        int64_t t1 = esp_timer_get_time();
        esp_camera_fb_return(fb);

        Cm2TelemetrySnapshot snap = {
                .timestamp_us = t0, .frame = s_ctx.pose.frame_count,
                .compute_us = (uint32_t) (t1 - t0), .drift_frames = s_ctx.pose.drift_frames,
                .status = (int) st, .x = s_ctx.pose.x, .y = s_ctx.pose.y,
                .theta = s_ctx.pose.theta, .quality = s_ctx.decode.quality,
                .rank1_r2 = s_ctx.grid.rank1_r2, .scale = s_ctx.last_scale,
        };
        taskENTER_CRITICAL(&s_snap_mux);
        s_snapshot = snap;
        taskEXIT_CRITICAL(&s_snap_mux);
        if (s_log_task) xTaskNotifyGive(s_log_task);
    }
}

static void telemetry_task(void* arg) {
    (void) arg;
    printf("/timestamp_us,/frame,/status,/x,/y,/theta,/quality,/rank1_r2,/scale,/drift_frames,/compute_us\n");
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        taskENTER_CRITICAL(&s_snap_mux);
        Cm2TelemetrySnapshot s = s_snapshot;
        taskEXIT_CRITICAL(&s_snap_mux);
        printf("%lld,%lu,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.4f,%lu,%lu\n", (long long) s.timestamp_us,
               (unsigned long) s.frame, s.status, (double) s.x, (double) s.y, (double) s.theta,
               (double) s.quality, (double) s.rank1_r2, (double) s.scale,
               (unsigned long) s.drift_frames, (unsigned long) s.compute_us);
    }
}
#endif

void app_main(void) {
    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, CM2_FRAME_SIZE));
    ESP_LOGI(TAG, "CodeMapLocalization v2 ready (MAP_ID=%llx, X=%u, Y=%u, n=%u)",
             (unsigned long long) CM2_MAP_ID, CM2_DEFAULT_INDEX.x_length,
             CM2_DEFAULT_INDEX.y_length, CM2_DEFAULT_INDEX.word_length);

#ifdef CONFIG_CM2_QEMU_SELFTEST
    xTaskCreatePinnedToCore(qemu_selftest_task, "cm2_qemu", 8192, NULL, 9, NULL, 1);
#else
    gpio_set_direction(CM2_STROBE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CM2_STROBE_GPIO, 0);

    camera_config_t cam_cfg = {
            .ledc_channel = LEDC_CHANNEL_0, .ledc_timer = LEDC_TIMER_0,
            .pin_d0 = 5,  .pin_d1 = 18, .pin_d2 = 19, .pin_d3 = 21,
            .pin_d4 = 36, .pin_d5 = 39, .pin_d6 = 34, .pin_d7 = 35,
            .pin_xclk = 0, .pin_pclk = 22, .pin_vsync = 25, .pin_href = 23,
            .pin_sscb_sda = 26, .pin_sscb_scl = 27, .pin_pwdn = 32, .pin_reset = -1,
            .xclk_freq_hz = 20000000, .pixel_format = PIXFORMAT_GRAYSCALE,
            .frame_size = FRAMESIZE_96X96, .fb_location = CAMERA_FB_IN_DRAM,
            .grab_mode = CAMERA_GRAB_LATEST, .fb_count = 3,
    };
    ESP_ERROR_CHECK(esp_camera_init(&cam_cfg));

    xTaskCreatePinnedToCore(telemetry_task, "cm2_log", 3072, NULL, 5, &s_log_task, 0);
    xTaskCreatePinnedToCore(localization_task, "cm2_loc", 8192, NULL, 9, NULL, 1);
#endif
}
