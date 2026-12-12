#include "test_utils.h"
#include "visual_odometry.h"

#define CONV_SIZE (8)

static inline bool latch_comp(Vector2f cur_val, Vector2f max_val) {
    return cabsf(cur_val.z) > cabsf(max_val.z);
}

static int test_phase_correlation() {
    ImageMatrixComplex frame = {(Vector2f[SQR(CONV_SIZE)]){{{0}}}, {CONV_SIZE, CONV_SIZE}};
    ImageMatrixComplex next_frame = {(Vector2f[SQR(CONV_SIZE)]){{{0}}}, {CONV_SIZE, CONV_SIZE}};

    IMG_FILL(frame, (Vector2f){0});
    IMG_FILL(next_frame, (Vector2f){0});

    PIXEL(frame, 2, 2).xy[0] = 1;
    PIXEL(next_frame, 3, 3).xy[0] = 1;

    img_phase_correlation(frame, next_frame, false);

#if 0
    FOR_EACH_PIXEL(frame) {
        if (!col) { puts(""); }
        printf("%3d ", (int16_t)(PIXEL(frame, row, col) & 0xFFFF));
    }
#endif
    Vector2f max_val = {0};
    int16_t max_x = -1;
    int16_t max_y = -1;
    IMG_PIXEL_LATCH_INDEX(max_val, max_y, max_x, latch_comp, frame);
    test_assert(max_x == 1);
    test_assert(max_y == 1);
    return 0;
}

static int test_empty_translation_estimate() {
    Correlation corr = {0};
    Vector2f img_buf[32 * 32] = {{{0}}};
    Vector2f prev_buf[32 * 32] = {{{0}}};
    uint8_t frame_buf[64 * 64] = {0};
    corr.image = (ImageMatrixComplex){img_buf, {32, 32}};
    corr.buffer = (ImageMatrixComplex){prev_buf, {32, 32}};
    corr.squared_magnitude_threshold = 0.01f;
    ImageMatrix frame = {frame_buf, {64, 64}};

    img_estimate_translation(&corr, frame);
    test_assert(corr.translation.xy[0] == 0.0f);
    test_assert(corr.translation.xy[1] == 0.0f);
    return 0;
}

int test_visual_odometry() {
    test_run(test_phase_correlation);
    test_run(test_empty_translation_estimate);
    return 0;
}
