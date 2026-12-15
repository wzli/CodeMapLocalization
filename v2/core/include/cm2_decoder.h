#pragma once
#include "cm2_index.h"
#include "cm2_types.h"

typedef struct {
    float samples[CM2_GRID_DIM * CM2_GRID_DIM];
    uint8_t valid[CM2_GRID_DIM * CM2_GRID_DIM];
    float soft_u[CM2_GRID_DIM], soft_v[CM2_GRID_DIM];
    uint8_t valid_u[CM2_GRID_DIM], valid_v[CM2_GRID_DIM];
    float rank1_r2;
} Cm2GridWorkspace;

void cm2_sample_lattice(Cm2GridWorkspace* grid, const float* zero_mean, int size,
                        const Cm2Lattice* lattice);
float cm2_rank1_svd(Cm2GridWorkspace* grid, float* scratch_centered);
void cm2_decode_grid(Cm2DecodeResult* out, const Cm2GridWorkspace* grid, const Cm2Lattice* lattice,
                     const Cm2MapIndex* index, const Cm2Config* cfg, const Cm2Pose* prior_pose);
