#pragma once
#include "cm2_types.h"

#define CM2_INDEX_NOT_FOUND 0xFFFFu

typedef struct {
    const uint32_t* sequence;
    const uint16_t* sorted_positions;
    const uint16_t* prefix_buckets;
    uint16_t sequence_length, num_entries;
    uint16_t x_length, y_offset, y_length;
    uint8_t word_length, prefix_bits;
} Cm2MapIndex;

typedef struct {
    uint16_t coord, raw_pos;
    uint8_t world_axis, reversed;
} Cm2IndexHit;

extern const uint64_t CM2_MAP_ID;
extern const Cm2MapIndex CM2_DEFAULT_INDEX;

uint32_t cm2_reverse_bits(uint32_t x, uint8_t n);
uint32_t cm2_index_get_raw_slice(const Cm2MapIndex* idx, uint16_t raw_pos, uint8_t len);
uint8_t cm2_index_get_axis_bit(const Cm2MapIndex* idx, uint8_t axis, uint16_t coord);
uint16_t cm2_index_axis_length(const Cm2MapIndex* idx, uint8_t axis);
/* Prefix-bucketed differential lookup checking both forward and reversed orientations. */
Cm2IndexHit cm2_index_lookup_diff(const Cm2MapIndex* idx, uint32_t diff_code);
