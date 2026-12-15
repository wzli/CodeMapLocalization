#include "cm2_index.h"

#include <assert.h>

static inline uint32_t mask_bits(uint8_t n) { return n ? (~0u >> (32u - n)) : 0u; }

uint32_t cm2_reverse_bits(uint32_t x, uint8_t n) {
    uint32_t r = 0u;
    for (uint8_t i = 0; i < n; ++i) {
        r = (r << 1) | (x & 1u);
        x >>= 1;
    }
    return r;
}

uint32_t cm2_index_get_raw_slice(const Cm2MapIndex* idx, uint16_t raw_pos, uint8_t len) {
    assert(idx && len > 0 && len <= 32);
    uint32_t word_idx = (uint32_t) raw_pos >> 5;
    uint8_t off = (uint8_t) (raw_pos & 31u);
    uint32_t w = idx->sequence[word_idx] >> off;
    if ((uint32_t) off + (uint32_t) len > 32u) {
        w |= idx->sequence[word_idx + 1u] << (32u - off);
    }
    return w & mask_bits(len);
}

uint8_t cm2_index_get_axis_bit(const Cm2MapIndex* idx, uint8_t axis, uint16_t coord) {
    uint16_t raw = (axis == CM2_AXIS_X) ? coord : (uint16_t) (idx->y_offset + coord);
    return (uint8_t) ((idx->sequence[raw >> 5] >> (raw & 31u)) & 1u);
}

uint16_t cm2_index_axis_length(const Cm2MapIndex* idx, uint8_t axis) {
    return (axis == CM2_AXIS_X) ? idx->x_length : idx->y_length;
}

static uint16_t bucketed_bsearch(const Cm2MapIndex* idx, uint32_t diff_code) {
    uint8_t diff_bits = (uint8_t) (idx->word_length - 1u);
    uint32_t bucket = diff_code >> (uint8_t) (diff_bits - idx->prefix_bits);
    int32_t lo = (int32_t) idx->prefix_buckets[bucket];
    int32_t hi = (int32_t) idx->prefix_buckets[bucket + 1u] - 1;
    uint32_t dmask = mask_bits(diff_bits);
    while (lo <= hi) {
        int32_t mid = (lo + hi) >> 1;
        uint16_t pos = idx->sorted_positions[mid];
        uint32_t w = cm2_index_get_raw_slice(idx, pos, idx->word_length);
        uint32_t mid_code = (w ^ (w >> 1)) & dmask;
        if (diff_code > mid_code)      lo = mid + 1;
        else if (diff_code < mid_code) hi = mid - 1;
        else                           return pos;
    }
    return CM2_INDEX_NOT_FOUND;
}

Cm2IndexHit cm2_index_lookup_diff(const Cm2MapIndex* idx, uint32_t diff_code) {
    Cm2IndexHit hit = {0, CM2_INDEX_NOT_FOUND, CM2_AXIS_NONE, 0};
    uint8_t diff_bits = (uint8_t) (idx->word_length - 1u);
    diff_code &= mask_bits(diff_bits);

    uint16_t raw = bucketed_bsearch(idx, diff_code);
    uint8_t reversed = 0;
    if (raw == CM2_INDEX_NOT_FOUND) {
        raw = bucketed_bsearch(idx, cm2_reverse_bits(diff_code, diff_bits));
        reversed = 1;
    }
    if (raw == CM2_INDEX_NOT_FOUND) return hit;

    hit.raw_pos = raw;
    hit.reversed = reversed;
    if (raw < idx->x_length) {
        hit.world_axis = CM2_AXIS_X;
        hit.coord = raw;
    } else if (raw >= idx->y_offset && raw < idx->sequence_length) {
        hit.world_axis = CM2_AXIS_Y;
        hit.coord = (uint16_t) (raw - idx->y_offset);
    }
    return hit;
}
