#include "cm2_decoder.h"

#include "cm2_carrier.h"
#include <math.h>
#include <string.h>

static inline float sample_bilinear(const float* img, int size, float x, float y) {
    int x0 = (int) floorf(x), y0 = (int) floorf(y);
    float fx = x - (float) x0, fy = y - (float) y0;
    if (x0 < 0)          { x0 = 0;        fx = 0.0f; }
    else if (x0 >= size - 1) { x0 = size - 2; fx = 1.0f; }
    if (y0 < 0)          { y0 = 0;        fy = 0.0f; }
    else if (y0 >= size - 1) { y0 = size - 2; fy = 1.0f; }
    const float* r0 = img + y0 * size;
    const float* r1 = r0 + size;
    float v0 = r0[x0] + fx * (r0[x0 + 1] - r0[x0]);
    float v1 = r1[x0] + fx * (r1[x0 + 1] - r1[x0]);
    return v0 + fy * (v1 - v0);
}

void cm2_sample_lattice(Cm2GridWorkspace* grid, const float* zero_mean, int size,
                        const Cm2Lattice* lattice) {
    memset(grid, 0, sizeof(*grid));
    if (!lattice->valid) return;
    const float half_c = 0.5f * (float) (size - 1), lim = (float) (size - 1) - 0.5f;
    /* 5-point dot-matched cross (+/- 0.16 cell, inside 0.625-duty dot) boosts pixel SNR */
    static const float ox[5] = {0, 0.16f, -0.16f, 0, 0}, oy[5] = {0, 0, 0, 0.16f, -0.16f};
    static const float ow[5] = {0.40f, 0.15f, 0.15f, 0.15f, 0.15f};

    for (int r = 0; r < CM2_GRID_DIM; ++r) {
        float v = (float) (r - CM2_GRID_RADIUS);
        for (int c = 0; c < CM2_GRID_DIM; ++c) {
            float u = (float) (c - CM2_GRID_RADIUS);
            Cm2Vec2f pc = cm2_homography_apply(&lattice->H_inv, u, v);
            float px = pc.x + half_c, py = pc.y + half_c;
            if (px < 0.5f || px > lim || py < 0.5f || py > lim) continue;
            float acc = 0.0f;
            for (int k = 0; k < 5; ++k) {
                Cm2Vec2f pk = cm2_homography_apply(&lattice->H_inv, u + ox[k], v + oy[k]);
                acc += ow[k] * sample_bilinear(zero_mean, size, pk.x + half_c, pk.y + half_c);
            }
            grid->samples[r * CM2_GRID_DIM + c] = acc;
            grid->valid[r * CM2_GRID_DIM + c] = 1;
        }
    }
}

/* Masked Rank-1 grayscale SVD via 5-step power iteration; returns explained variance R^2. */
float cm2_rank1_svd(Cm2GridWorkspace* grid, float* centered) {
    float mean = 0.0f;
    int total_valid = 0;
    for (int i = 0; i < CM2_GRID_DIM * CM2_GRID_DIM; ++i) {
        if (grid->valid[i]) { mean += grid->samples[i]; ++total_valid; }
    }
    if (total_valid < 64) { grid->rank1_r2 = 0.0f; return 0.0f; }
    mean /= (float) total_valid;

    float total_energy = 0.0f, best_re = -1.0f;
    int best_row = CM2_GRID_RADIUS;
    for (int r = 0; r < CM2_GRID_DIM; ++r) {
        float re = 0.0f; int rcnt = 0;
        for (int c = 0; c < CM2_GRID_DIM; ++c) {
            int idx = r * CM2_GRID_DIM + c;
            float val = grid->valid[idx] ? (grid->samples[idx] - mean) : 0.0f;
            centered[idx] = val;
            re += val * val;
            rcnt += grid->valid[idx];
        }
        total_energy += re;
        if (rcnt >= 8 && re > best_re) { best_re = re; best_row = r; }
    }
    if (total_energy < 1e-3f) { grid->rank1_r2 = 0.0f; return 0.0f; }

    float u[CM2_GRID_DIM], v[CM2_GRID_DIM] = {0};
    memcpy(u, centered + best_row * CM2_GRID_DIM, sizeof(u));

    for (int iter = 0; iter < 5; ++iter) {
        float vn2 = 0.0f, un2 = 0.0f;
        for (int r = 0; r < CM2_GRID_DIM; ++r) {
            float num = 0.0f, den = 0.0f; int cnt = 0;
            for (int c = 0; c < CM2_GRID_DIM; ++c) {
                int idx = r * CM2_GRID_DIM + c;
                if (grid->valid[idx]) { num += centered[idx] * u[c]; den += u[c] * u[c]; ++cnt; }
            }
            v[r] = (cnt >= 4 && den > 1e-6f) ? (num / den) : 0.0f;
            vn2 += v[r] * v[r];
        }
        float vinv = (vn2 > 1e-8f) ? (1.0f / sqrtf(vn2)) : 0.0f;
        for (int r = 0; r < CM2_GRID_DIM; ++r) v[r] *= vinv;

        for (int c = 0; c < CM2_GRID_DIM; ++c) {
            float num = 0.0f, den = 0.0f; int cnt = 0;
            for (int r = 0; r < CM2_GRID_DIM; ++r) {
                int idx = r * CM2_GRID_DIM + c;
                if (grid->valid[idx]) { num += centered[idx] * v[r]; den += v[r] * v[r]; ++cnt; }
            }
            u[c] = (cnt >= 4 && den > 1e-6f) ? (num / den) : 0.0f;
            un2 += u[c] * u[c];
        }
        float uinv = (un2 > 1e-8f) ? (1.0f / sqrtf(un2)) : 0.0f;
        for (int c = 0; c < CM2_GRID_DIM; ++c) u[c] *= uinv;
    }

    float num_s = 0.0f, den_s = 0.0f;
    for (int r = 0; r < CM2_GRID_DIM; ++r) {
        for (int c = 0; c < CM2_GRID_DIM; ++c) {
            int idx = r * CM2_GRID_DIM + c;
            if (grid->valid[idx]) { float p = v[r] * u[c]; num_s += centered[idx] * p; den_s += p * p; }
        }
    }
    float sigma = (den_s > 1e-8f) ? (num_s / den_s) : 0.0f;
    if (sigma < 0.0f) { sigma = -sigma; for (int c = 0; c < CM2_GRID_DIM; ++c) u[c] = -u[c]; }

    float res_e = 0.0f;
    for (int r = 0; r < CM2_GRID_DIM; ++r) {
        for (int c = 0; c < CM2_GRID_DIM; ++c) {
            int idx = r * CM2_GRID_DIM + c;
            if (grid->valid[idx]) { float e = centered[idx] - sigma * v[r] * u[c]; res_e += e * e; }
        }
    }
    float r2 = 1.0f - res_e / total_energy;
    grid->rank1_r2 = (r2 > 0.0f) ? r2 : 0.0f;

    /* Negate v so (soft_u > 0) ^ (soft_v > 0) == B(u, v) = S_X ^ S_Y (up to global complement). */
    for (int i = 0; i < CM2_GRID_DIM; ++i) {
        int cu = 0, cv = 0;
        for (int j = 0; j < CM2_GRID_DIM; ++j) {
            cu += grid->valid[j * CM2_GRID_DIM + i];
            cv += grid->valid[i * CM2_GRID_DIM + j];
        }
        grid->soft_u[i] = u[i];  grid->valid_u[i] = (uint8_t) (cu >= 5);
        grid->soft_v[i] = -v[i]; grid->valid_v[i] = (uint8_t) (cv >= 5);
    }
    return grid->rank1_r2;
}

static Cm2AxisDecode score_axis_hypothesis(const float* soft, const uint8_t* valid,
                                           const Cm2MapIndex* idx, uint8_t world_axis,
                                           int32_t center_coord, uint8_t reversed) {
    Cm2AxisDecode res = {0};
    res.world_axis = world_axis;
    res.reversed = reversed;
    const int32_t axis_len = (int32_t) cm2_index_axis_length(idx, world_axis);
    const int32_t dir = reversed ? -1 : 1;
    if (center_coord < 0 || center_coord >= axis_len) return res;

    float corr = 0.0f, abs_sum = 0.0f, sq_sum = 0.0f;
    uint8_t match_pos = 0, total = 0;
    for (int g = 0; g < CM2_GRID_DIM; ++g) {
        if (!valid[g]) continue;
        int32_t coord = center_coord + dir * (g - CM2_GRID_RADIUS);
        if (coord < 0 || coord >= axis_len) continue;
        uint8_t bit = cm2_index_get_axis_bit(idx, world_axis, (uint16_t) coord);
        float s = soft[g];
        corr += s * (bit ? 1.0f : -1.0f);
        abs_sum += fabsf(s);
        sq_sum += s * s;
        if (((s > 0.0f) ? 1u : 0u) == bit) ++match_pos;
        ++total;
    }
    if (total == 0 || abs_sum < 1e-6f) return res;

    /* Reject axes erased by ~1-cell motion blur (>25% of soft entries collapsed near zero). */
    float erase_thresh = 0.22f * sqrtf(sq_sum / (float) total);
    int erased = 0;
    for (int g = 0; g < CM2_GRID_DIM; ++g) {
        if (!valid[g]) continue;
        int32_t coord = center_coord + dir * (g - CM2_GRID_RADIUS);
        if (coord >= 0 && coord < axis_len && fabsf(soft[g]) < erase_thresh) ++erased;
    }
    if (erased * 4 > (int) total) return res;

    res.inverted = (corr < 0.0f) ? 1u : 0u;
    res.span_matched = res.inverted ? (uint8_t) (total - match_pos) : match_pos;
    res.bit_errors = (uint8_t) (total - res.span_matched);
    res.soft_score = fabsf(corr) / abs_sum;
    res.center_coord = (uint16_t) center_coord;
    res.span_total = total;
    res.valid = true;
    return res;
}

static inline bool is_better_axis(const Cm2AxisDecode* a, const Cm2AxisDecode* b) {
    if (!a->valid) return false;
    if (!b->valid) return true;
    return a->soft_score * (float) a->span_matched > b->soft_score * (float) b->span_matched;
}

/* Global prefix-bucketed differential lookup + Chase-2 soft bit-flip decoding on one axis. */
static Cm2AxisDecode decode_axis_global(const float* soft, const uint8_t* valid,
                                        const Cm2MapIndex* idx, const Cm2Config* cfg,
                                        int8_t req_axis, int8_t req_rev) {
    Cm2AxisDecode best = {0};
    best.world_axis = CM2_AXIS_NONE;
    const uint8_t n = idx->word_length, diff_bits = (uint8_t) (n - 1u);
    const uint32_t dmask = (1u << diff_bits) - 1u;

    for (int start = 0; start + (int) n <= CM2_GRID_DIM; ++start) {
        uint32_t hard = 0u;
        int weak1 = 0, weak2 = 1;
        float wmag1 = 1e9f, wmag2 = 1e9f;
        bool ok = true;
        for (int k = 0; k < (int) n; ++k) {
            if (!valid[start + k]) { ok = false; break; }
            float s = soft[start + k], mag = fabsf(s);
            if (s > 0.0f) hard |= 1u << (uint32_t) k;
            if (mag < wmag1)      { wmag2 = wmag1; weak2 = weak1; wmag1 = mag; weak1 = k; }
            else if (mag < wmag2) { wmag2 = mag;   weak2 = k; }
        }
        if (!ok) continue;

        uint32_t cands[4] = {hard, hard ^ (1u << (uint32_t) weak1), hard ^ (1u << (uint32_t) weak2),
                             hard ^ (1u << (uint32_t) weak1) ^ (1u << (uint32_t) weak2)};
        int nc = cfg->enable_chase ? 4 : 1;
        for (int ci = 0; ci < nc; ++ci) {
            uint32_t dcode = (cands[ci] ^ (cands[ci] >> 1)) & dmask;
            Cm2IndexHit hit = cm2_index_lookup_diff(idx, dcode);
            if (hit.world_axis == CM2_AXIS_NONE) continue;
            if (req_axis >= 0 && (int8_t) hit.world_axis != req_axis) continue;
            if (req_rev >= 0 && (int8_t) hit.reversed != req_rev) continue;

            int32_t cc = hit.reversed ? ((int32_t) hit.coord + (int32_t) (n - 1) - (CM2_GRID_RADIUS - start))
                                      : ((int32_t) hit.coord + (CM2_GRID_RADIUS - start));
            Cm2AxisDecode sc = score_axis_hypothesis(soft, valid, idx, hit.world_axis, cc, hit.reversed);
            uint8_t req_bits = (ci > 0) ? (uint8_t) (n + 1u) : cfg->min_verified_bits;
            if (sc.valid && sc.span_matched >= req_bits && sc.bit_errors <= 2u &&
                sc.soft_score >= cfg->min_soft_score &&
                (int) sc.span_matched * 10 >= (int) sc.span_total * 8 &&
                is_better_axis(&sc, &best)) {
                best = sc;
            }
            if (ci == 0 && best.valid && best.bit_errors == 0 && best.soft_score > 0.80f) break;
        }
    }
    return best;
}

static bool search_axis_local(const float* soft, const uint8_t* valid, const Cm2MapIndex* idx,
                              uint8_t world_axis, int32_t center_pred, uint8_t rev,
                              float min_soft, Cm2AxisDecode* out_best) {
    Cm2AxisDecode best = {0}, second = {0};
    for (int d = -6; d <= 6; ++d) {
        Cm2AxisDecode s = score_axis_hypothesis(soft, valid, idx, world_axis, center_pred + d, rev);
        if (is_better_axis(&s, &best))        { second = best; best = s; }
        else if (is_better_axis(&s, &second)) { second = s; }
    }
    *out_best = best;
    return best.valid && best.span_total >= idx->word_length && best.soft_score >= min_soft &&
           (best.soft_score - (second.valid ? second.soft_score : 0.0f) >= 0.18f);
}

/* Odometry-guided local soft correlation (+/-6 cells) tolerating ~25-30% bit errors. */
static bool try_odom_guided_decode(Cm2AxisDecode* out_u, Cm2AxisDecode* out_v,
                                   const Cm2GridWorkspace* grid, const Cm2Lattice* lattice,
                                   const Cm2MapIndex* idx, const Cm2Config* cfg,
                                   const Cm2Pose* prior) {
    if (!prior || !prior->initialized || prior->drift_frames > 10) return false;
    const float* hi = lattice->H_inv.h;
    if (fabsf(hi[8]) < 1e-6f) return false;
    float inv_w2 = 1.0f / (hi[8] * hi[8]);
    float px_u = (hi[0] * hi[8] - hi[2] * hi[6]) * inv_w2, py_u = (hi[3] * hi[8] - hi[5] * hi[6]) * inv_w2;
    float px_v = (hi[1] * hi[8] - hi[2] * hi[7]) * inv_w2, py_v = (hi[4] * hi[8] - hi[5] * hi[7]) * inv_w2;
    float ct = cosf(prior->theta), st = sinf(prior->theta);
    float wx_u = px_u * ct - py_u * st, wy_u = px_u * st + py_u * ct;
    float wx_v = px_v * ct - py_v * st, wy_v = px_v * st + py_v * ct;

    uint8_t u_ax = (fabsf(wx_u) >= fabsf(wy_u)) ? CM2_AXIS_X : CM2_AXIS_Y;
    uint8_t v_ax = (u_ax == CM2_AXIS_X) ? CM2_AXIS_Y : CM2_AXIS_X;
    uint8_t u_rev = (((u_ax == CM2_AXIS_X) ? wx_u : wy_u) < 0.0f) ? 1u : 0u;
    uint8_t v_rev = (((v_ax == CM2_AXIS_X) ? wx_v : wy_v) < 0.0f) ? 1u : 0u;

    int32_t c_u = (int32_t) lroundf(((u_ax == CM2_AXIS_X) ? prior->x : prior->y) -
                                    (u_rev ? -lattice->H.h[2] : lattice->H.h[2]));
    int32_t c_v = (int32_t) lroundf(((v_ax == CM2_AXIS_X) ? prior->x : prior->y) -
                                    (v_rev ? -lattice->H.h[5] : lattice->H.h[5]));
    float min_s = cfg->min_soft_score + 0.05f;
    Cm2AxisDecode bu, bv;
    bool ok_u = search_axis_local(grid->soft_u, grid->valid_u, idx, u_ax, c_u, u_rev, min_s, &bu);
    bool ok_v = search_axis_local(grid->soft_v, grid->valid_v, idx, v_ax, c_v, v_rev, min_s, &bv);
    if (ok_u && ok_v && bu.inverted == bv.inverted) { *out_u = bu; *out_v = bv; return true; }
    return false;
}

/* Physical chirality: camera observing a flat floor always has det(d(X,Y)/d(x,y)) > 0. */
static bool is_right_handed_pair(const Cm2AxisDecode* u, const Cm2AxisDecode* v, float det_uv) {
    if (!u->valid || !v->valid || u->world_axis == v->world_axis || u->inverted != v->inverted) {
        return false;
    }
    float su = u->reversed ? -1.0f : 1.0f, sv = v->reversed ? -1.0f : 1.0f;
    float swap_s = (u->world_axis == CM2_AXIS_X) ? 1.0f : -1.0f;
    return (swap_s * su * sv * det_uv) > 0.0f;
}

static void partner_constraint(const Cm2AxisDecode* known, bool known_is_u, float det_uv,
                               int8_t* out_axis, int8_t* out_rev) {
    *out_axis = (int8_t) ((known->world_axis == CM2_AXIS_X) ? CM2_AXIS_Y : CM2_AXIS_X);
    bool u_is_x = (known_is_u == (known->world_axis == CM2_AXIS_X));
    float p_dir = (u_is_x ? 1.0f : -1.0f) * (known->reversed ? -1.0f : 1.0f) *
                  ((det_uv >= 0.0f) ? 1.0f : -1.0f);
    *out_rev = (p_dir < 0.0f) ? 1 : 0;
}

void cm2_decode_grid(Cm2DecodeResult* out, const Cm2GridWorkspace* grid, const Cm2Lattice* lattice,
                     const Cm2MapIndex* index, const Cm2Config* cfg, const Cm2Pose* prior_pose) {
    memset(out, 0, sizeof(*out));
    out->status = CM2_FIX_NONE;
    out->rank1_r2 = grid->rank1_r2;
    if (!lattice->valid || grid->rank1_r2 < cfg->min_rank1_r2) return;

    const float* h = lattice->H.h;
    float du_dx = h[0] - h[2] * h[6], du_dy = h[1] - h[2] * h[7];
    float dv_dx = h[3] - h[5] * h[6], dv_dy = h[4] - h[5] * h[7];
    float det_uv = du_dx * dv_dy - du_dy * dv_dx;
    out->scale = sqrtf(fabsf(det_uv));

    Cm2AxisDecode u_res = {.world_axis = CM2_AXIS_NONE}, v_res = {.world_axis = CM2_AXIS_NONE};
    bool odom_hit = cfg->enable_odom_prior && prior_pose && prior_pose->initialized &&
                    try_odom_guided_decode(&u_res, &v_res, grid, lattice, index, cfg, prior_pose) &&
                    is_right_handed_pair(&u_res, &v_res, det_uv);
    if (!odom_hit) {
        u_res = decode_axis_global(grid->soft_u, grid->valid_u, index, cfg, -1, -1);
        v_res = decode_axis_global(grid->soft_v, grid->valid_v, index, cfg, -1, -1);
        /* Repair chirality / polarity conflicts by re-decoding each axis constrained to the other */
        if (u_res.valid && v_res.valid && !is_right_handed_pair(&u_res, &v_res, det_uv)) {
            int8_t rv_ax, rv_rev, ru_ax, ru_rev;
            partner_constraint(&u_res, true, det_uv, &rv_ax, &rv_rev);
            partner_constraint(&v_res, false, det_uv, &ru_ax, &ru_rev);
            Cm2AxisDecode v_fix = decode_axis_global(grid->soft_v, grid->valid_v, index, cfg, rv_ax, rv_rev);
            Cm2AxisDecode u_fix = decode_axis_global(grid->soft_u, grid->valid_u, index, cfg, ru_ax, ru_rev);
            bool pa = is_right_handed_pair(&u_res, &v_fix, det_uv);
            bool pb = is_right_handed_pair(&u_fix, &v_res, det_uv);
            float sa = pa ? (u_res.soft_score * (float) u_res.span_matched + v_fix.soft_score * (float) v_fix.span_matched) : -1.0f;
            float sb = pb ? (u_fix.soft_score * (float) u_fix.span_matched + v_res.soft_score * (float) v_res.span_matched) : -1.0f;
            if (pa && sa >= sb) v_res = v_fix;
            else if (pb)        u_res = u_fix;
            else                { u_res.valid = false; v_res.valid = false; }
        }
    }

    out->u_axis = u_res;
    out->v_axis = v_res;
    out->used_odom_prior = odom_hit ? 1u : 0u;

    if (is_right_handed_pair(&u_res, &v_res, det_uv)) {
        bool u_is_x = (u_res.world_axis == CM2_AXIS_X);
        float du = u_res.reversed ? -1.0f : 1.0f, dv = v_res.reversed ? -1.0f : 1.0f;
        out->x = u_is_x ? ((float) u_res.center_coord + du * h[2]) : ((float) v_res.center_coord + dv * h[5]);
        out->y = u_is_x ? ((float) v_res.center_coord + dv * h[5]) : ((float) u_res.center_coord + du * h[2]);
        float dX_dx = u_is_x ? (du * du_dx) : (dv * dv_dx);
        float dX_dy = u_is_x ? (du * du_dy) : (dv * dv_dy);
        float dY_dx = u_is_x ? (dv * dv_dx) : (du * du_dx);
        float dY_dy = u_is_x ? (dv * dv_dy) : (du * du_dy);
        /* Polar-decomposed heading from both axes cancels pitch*roll skew */
        out->theta = cm2_wrap_angle(atan2f(dY_dx - dX_dy, dX_dx + dY_dy));
        out->quality = grid->rank1_r2 * 0.5f * (u_res.soft_score + v_res.soft_score);
        out->status = CM2_FIX_FULL;
        return;
    }

    /* Single-axis 1D survival under directional blur (disjoint S_X / S_Y identifies axis). */
    if (cfg->enable_single_axis && (u_res.valid ^ v_res.valid)) {
        bool use_u = u_res.valid;
        const Cm2AxisDecode* g = use_u ? &u_res : &v_res;
        if (g->bit_errors <= 1 && g->span_matched >= index->word_length + 2 &&
            g->soft_score >= cfg->min_soft_score + 0.14f) {
            float dg = g->reversed ? -1.0f : 1.0f;
            float coord = (float) g->center_coord + dg * (use_u ? h[2] : h[5]);
            float gx = dg * (use_u ? du_dx : dv_dx), gy = dg * (use_u ? du_dy : dv_dy);
            if (g->world_axis == CM2_AXIS_X) {
                out->x = coord; out->y = prior_pose ? prior_pose->y : 0.0f;
                out->theta = cm2_wrap_angle(atan2f(-gy, gx));
            } else {
                out->x = prior_pose ? prior_pose->x : 0.0f; out->y = coord;
                out->theta = cm2_wrap_angle(atan2f(gx, gy));
            }
            out->quality = grid->rank1_r2 * g->soft_score * 0.6f;
            out->status = CM2_FIX_SINGLE_AXIS;
        }
    }
}
