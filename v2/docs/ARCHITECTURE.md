# CodeMapLocalization v2 — Architecture & Deep Technical Guide

This document explains how every stage of **CodeMapLocalization v2** works from first principles—the math, data structures, design trade-offs, memory/stack constraints on ESP32-CAM, tuning parameters, and how to diagnose issues using the simulation and QEMU tools.

---

## 1. End-to-End Pipeline Overview

Every 64×64 grayscale camera frame passes through six deterministic, zero-heap-allocation stages inside [`cm2_process_frame()`](../core/src/cm2_pipeline.c):

```mermaid
flowchart TD
    A["Raw 64x64 uint8 Frame"] --> B["Stage 1: Local-Mean Removal<br/>(Separable 11x11 box filter)"]
    B --> C["Stage 2: Visual Odometry<br/>(32x32 Takita BLPOC + Guizar-Sicairos)"]
    C -->|"Predict pose (x, y) via<br/>last_scale & theta"| F
    B --> D["Stage 3: Carrier Lattice + 8-DoF Homography<br/>(Gaussian-Hann 2D FFT -> Radial Whitening -> 5x5 Phase Unwrap GN)"]
    D --> E["Stage 4: Rectified 5-pt Sampling +<br/>Masked Rank-1 Grayscale SVD"]
    E -->|"R^2 < 0.65?"| E2["Ortho Lattice Fallback<br/>k2 = (-k1.y, k1.x)"]
    E2 -->|"Higher R^2"| F
    E --> F["Stage 5: Axis Decoding<br/>(Odom-Guided Soft Corr OR Prefix-Bucket + Chase-2 + Chirality Repair)"]
    F --> G["Stage 6: Innovation Gating,<br/>Consistent Kidnap Recovery & Fusion"]
    G --> H["Filtered Pose (x, y, theta)<br/>+ Fix Status (FULL / 1D / NONE)"]
```

### Coordinate & Sign Conventions

Keeping every stage consistent with one coordinate convention avoids subtle sign/half-cell bugs between the printed map, renderer, VO, and homography:

- **Camera image frame:** Pixel indices $(x, y) \in [0, 63]^2$ with $+x$ right, $+y$ down, and optical center at $(c_x, c_y) = (31.5, 31.5)$. Centered pixel coordinates are $(dx, dy) = (x - 31.5, y - 31.5)$.
- **World / floor map frame:** Continuous cell coordinates $(X, Y)$ with $+X$ right and $+Y$ down when heading $\theta = 0$.
  - Moving $(dx, dy)$ pixels in camera space moves in world cells by:
    $$\begin{bmatrix} dX \\ dY \end{bmatrix} = s \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix} \begin{bmatrix} dx \\ dy \end{bmatrix}$$
    where $s$ is `scale` in cells/pixel ($\approx 1 / \text{px\_per\_cell}$).
  - Integer cell $(u, v)$ is centered at continuous world coordinate $(u, v)$ and spans $[u - 0.5, u + 0.5) \times [v - 0.5, v + 0.5)$. In a printed `.pgm` at $p$ pixels/cell (`map_gen`), cell $(u, v)$'s dot center sits at PGM pixel $((u + 0.5)p - 0.5,\ (v + 0.5)p - 0.5)$.
- **Homography $H$ (`Cm2Homography`):** Maps centered camera pixels $(dx, dy)$ to continuous lattice coordinates $(u, v)$ where $(u, v) = (0, 0)$ is the integer lattice cell nearest the optical center:
  $$w = h_6 dx + h_7 dy + h_8, \qquad u = \frac{h_0 dx + h_1 dy + h_2}{w}, \qquad v = \frac{h_3 dx + h_4 dy + h_5}{w}$$
  with $h_8 = 1$. At the optical center $(dx, dy) = (0, 0)$, the sub-cell offset of the optical center relative to lattice cell $(0, 0)$ is directly $(u_c, v_c) = (h_2, h_5) \in [-0.5, 0.5)^2$.
- **Physical chirality:** A real camera looking down at a flat floor can rotate, scale, and tilt the floor, but **cannot mirror-reflect it**. Therefore the Jacobian determinant $\det\!\left(\frac{\partial(X, Y)}{\partial(x, y)}\right)$ must strictly satisfy $\det J_{\text{world}} > 0$.

---

## 2. Sequence Theory: Gabrić–Sawada $\text{OS}_2(m) \to \text{DMLS}(n)$

**Files:** [`seq_gen/gabric_sawada.cpp`](../seq_gen/gabric_sawada.cpp), [`sequences/gs_dmls_16.yaml`](../sequences/gs_dmls_16.yaml), [`sequences/gs_dmls_18.yaml`](../sequences/gs_dmls_18.yaml)

### Why Differential Encoding Makes 4-Way DMLS Exact

In an outer-XOR 2D pattern $B(u, v) = S_X[u] \oplus S_Y[v]$, factoring $B$ via SVD recovers $S_X$ and $S_Y$ only **up to a global bitwise complement** ($\bar{S}_X \oplus \bar{S}_Y = S_X \oplus S_Y$), and a 180°/90° camera rotation can **reverse** either axis. Thus, every length-$n$ window $w$ in $S$ must be unique across all **4 symmetries**: $\{w,\ \bar{w},\ w^R,\ \bar{w}^R\}$.

Define the first-difference sequence $D[i] = S[i] \oplus S[i+1]$ of length $L - 1$:
- Complementing $S \mapsto \bar{S}$ leaves $D$ **completely unchanged**: $\bar{S}[i] \oplus \bar{S}[i+1] = S[i] \oplus S[i+1] = D[i]$.
- Reversing $S \mapsto S^R$ reverses $D \mapsto D^R$.
- Complement-reversing $\bar{S}^R$ also maps to $D^R$.

**Key Theorem:** $S$ is a valid order-$n$ DMLS **if and only if** $D$ is a binary **Orientable Sequence of order $m = n - 1$** ($\text{OS}_2(m)$: no length-$m$ substring equals any other length-$m$ substring in forward or reverse order).

This has two immediate payoffs:
1. **Optimal generation in milliseconds** using Gabrić & Sawada (CPM 2024).
2. **Half as many decode lookups:** Differentiating an observed $n$-bit word (`d = w ^ (w >> 1)`) removes polarity ambiguity *before* searching, cutting lookups from 4 down to 2 (`d` and `rev(d)`).

### How `gabric_sawada.cpp` Constructs $\text{OS}_2(m)$

1. **PCR Necklace Partitioning:** Partition all $2^m$ binary words into Pure Cycling Register (left-rotation) cycles (necklaces).
2. **Asymmetric Bracelet Selection:** Pair each necklace cycle with its bit-reversed cycle. Discard **symmetric bracelets** (where a rotation equals its own reverse, since they cannot appear in an orientable sequence without colliding with their reverse). For each asymmetric bracelet, canonically select the lexicographically smaller necklace.
3. **Cycle-Joining Graph & Giant Component:** Two distinct cycles $c_0, c_1$ can be joined whenever there exists an $(m-1)$-bit suffix $\alpha$ such that $0\alpha \in c_0$ and $1\alpha \in c_1$ (a **conjugate pair**). Swapping their PCR successors (`succ[0α] ↔ succ[1α]`) merges the two cycles into one Hamiltonian cycle. A Disjoint-Set Union (DSU) builds a spanning tree of the largest connected component.
4. **Disconnected Bracelet Absorption:** Any asymmetric bracelet not yet in the giant component is checked in its *reversed* orientation; if that touches the giant component, it is flipped and absorbed until convergence.
5. **Cycle Walk, Linearization & Integration:** Walk the joined successor table to emit $D$, append the first $m - 1$ bits so cyclic windows become contiguous linear substrings, integrate $S[0] = 0,\ S[i+1] = S[i] \oplus D[i]$, and run an exhaustive 4-symmetry verifier over all windows.

### Practical Trade-Offs to Remember

- **Small $n$ ($n \le 9$):** Because Gabrić–Sawada discards *entire* symmetric necklaces (not just palindromic words), it is shorter than backtracking/greedy DMLS for $n \le 9$ (and yields 0 windows at $n = 6$ where no asymmetric bracelets exist). Above $n \ge 14$, symmetric necklaces become negligible and Gabrić–Sawada reaches **81%–96.5%** of the $2^{n-2}$ ceiling (`n=16`: 14,520 windows; `n=20`: 252,434 windows — 4.39× v1's 57,537).
- **Run-length / weight clustering:** PCR cycle-joining visits necklaces ordered by Hamming weight in $D$. Low-weight $D$ regions correspond to longer constant runs in $S$ (`0000...` / `1111...`), and neighboring cycles differ by 1 bit. This makes the erased-bit motion-blur guard in Stage 5 especially important (see Section 6).
- **Lookup table vs. algebraic decoding:** Gabrić–Sawada generates bits fast, but *inverting* (`window → position`, i.e., ranking) has no known fast closed-form algorithm. Our flash table for `n=16` is only **32.1 KB** (0.8% of ESP32 flash). If a future map exceeds ~65k cells/axis or needs <2 KB flash, replace the single sequence with a **2-track CRT** (two short coprime orientable tracks of length ~255 & 256) at the cost of a slightly wider window (~20–24 bits).

---

## 3. Map Pattern & Prefix-Bucketed Flash Index

**Files:** [`map_gen/map_gen.cpp`](../map_gen/map_gen.cpp), [`core/src/cm2_index.c`](../core/src/cm2_index.c), [`core/src/cm2_map_index.c`](../core/src/cm2_map_index.c)

### Carrier-Modulated Binary Outer-XOR Pattern

In v1, cells were solid black or white squares (`duty = 1.0`). A solid-square outer-XOR pattern has strong energy at low/mid code frequencies, making rotation and scale estimation rely on noisy gradient/FFT heuristics and a 30-step bitvector scale sweep.

In v2, cell $(u, v)$ computes $B(u, v) = S_X[u] \oplus S_Y[v] \in \{0, 1\}$, and renders:
- $B = 1$: a **centered white square** of width/height `duty = 0.625` cells on a black cell background.
- $B = 0$: a **solid black cell**.

Why `duty = 0.625` works so well:
- Because $\mathbb{E}[B(u, v)] = 0.5 > 0$, the floor image decomposes as:
  $$I(x, y) = \underbrace{0.5 \cdot \text{comb}_{\mathbf{k}_1, \mathbf{k}_2}(x, y) * \text{rect}_{0.625}}_{\text{Strong periodic 2D carrier!}} \;+\; \underbrace{\big(B(u, v) - 0.5\big) \cdot \text{rect}_{0.625}}_{\text{Rank-1 outer-XOR data modulation}}$$
- The periodic carrier puts **four razor-sharp delta peaks** in the 2D FFT at $(\pm\mathbf{k}_1, \pm\mathbf{k}_2)$, directly giving rotation, arbitrary scale (2.2–4.0 px/cell), affine shear, and sub-0.01-cell center phase in **one FFT** — with **zero** scale search loop!
- Meanwhile, sampling the dot interior (`±0.16` cells around cell centers) still reads exact $B(u, v) = S_X[u] \oplus S_Y[v]$ with zero cross-talk from neighboring cells.
- `duty = 0.625` maximizes the product of fundamental carrier energy $\propto \operatorname{sinc}^2(d)$ and dot SNR under defocus/pixel quantization.

### Disjoint $S_X \neq S_Y$ Split

`map_gen` splits the single Gabrić–Sawada sequence $S$ (length 14,535 for `n=16`) into two non-overlapping halves separated by an $n$-bit guard gap:
- $S_X = S[0 \dots 7258]$ (`x_length = 7259`)
- Guard gap: $S[7259 \dots 7274]$ (never indexed, so no $n$-bit window can straddle X and Y)
- $S_Y = S[7275 \dots 14534]$ (`y_length = 7260`)

Because no $n$-bit window appears in both $S_X$ and $S_Y$, **a single decoded axis immediately tells you whether it is World X or World Y** — enabling single-axis 1D localization even when directional motion blur wipes out the orthogonal axis.

### Keyless 10-Bit Prefix-Bucketed Differential Index

Instead of storing 4-byte keys alongside positions (which would triple flash size), `cm2_map_index.c` stores only:
1. `CM2_SEQUENCE`: bit-packed `uint32_t` array (`1,820` B)
2. `CM2_SORTED_POSITIONS`: `uint16_t` start indices sorted by their 15-bit differential code (`28,978` B)
3. `CM2_PREFIX_BUCKETS`: `1025 × uint16_t` table indexed by the top 10 bits of the 15-bit differential code (`2,050` B)

Total: **32,852 bytes (32.1 KB flash)** for 14,489 indexed windows. Each bucket holds an average of $14489 / 1024 \approx 14.1$ entries, so binary search finishes in **~4 comparisons (~1 flash cache line, ~90 µs on ESP32)**.

---

## 4. Stage 1 & Stage 2: Local-Mean Removal & BLPOC Visual Odometry

**Files:** [`core/src/cm2_carrier.c`](../core/src/cm2_carrier.c) (`cm2_remove_local_mean`), [`core/src/cm2_vo.c`](../core/src/cm2_vo.c)

### Stage 1: Separable Local-Mean Removal

`cm2_remove_local_mean()` subtracts an exact-border 11×11 (`radius = 5`) box-filtered local mean from the raw 64×64 image using two $O(1)$/px sliding sums (horizontal into `ctx->scratch.img`, vertical into `ctx->zero_mean`).
- Eliminates radial LED vignetting ("tunnel effect"), uneven illumination gradients, and OV2640 auto-exposure brightness offsets.
- Costs only **`0.71 ms`** on emulated ESP32.

### Stage 2: Takita BLPOC + Guizar-Sicairos Subpixel VO

1. **2×2 Binning & Blank Guard:** Downsamples 64×64 `zero_mean` to 32×32 and multiplies by a 2D Hann window. If frame energy `< 1e-3`, returns `false` *without* overwriting `prev_fft_re/im` (preventing a blackout frame from corrupting the reference FFT).
2. **Band-Limited Phase-Only Correlation (Takita et al., 2003):**
   Computes the normalized cross-power spectrum only inside radius $r \le R_{\text{BL}} = 11$ (zeroing DC and noisy high-frequency bins):
   $$\text{CPS}(k_x, k_y) = \begin{cases} \dfrac{F_{\text{prev}} F_{\text{cur}}^*}{|F_{\text{prev}} F_{\text{cur}}^*|}, & 1 \le k_x^2 + k_y^2 \le R_{\text{BL}}^2 \\ 0, & \text{otherwise} \end{cases}$$
   To avoid stack allocation, `cm2_vo_update()` writes `CPS` into `corr_re/im`, advances `prev_fft ← cur_fft`, stashes `CPS` into the now-free `cur_fft_re/im`, and runs the 32×32 inverse FFT on `corr_re/im`.
3. **Why no 90° quadrant wrap bug exists in v2:** v1 ran VO on the *derotated* image (which jumped 90° whenever FFT yaw crossed a quadrant boundary, causing blind VO frames). v2 runs BLPOC directly on the raw camera frame, which is smooth across all 360°.
4. **Guizar-Sicairos (2008) Localized DFT Refinement:** Instead of v1's biased 3-point Foroosh side-peak ratio, `guizar_sicairos_refine()` evaluates the exact inverse DFT of `CPS` on a coarse 7×7 grid (0.20 px) then a fine 7×7 grid (0.05 px) around the integer peak (~0.02 px accuracy), scales by 2× back to 64×64 pixels, and applies a cold-start-free 3-sample median filter (`has_vel_history` seeds the history on frame 1 so there is zero initial lag).
5. **World Prediction:** Rotates pixel delta by current `pose.theta` and scales by `last_scale` into `(vx, vy)` to propagate `(pose.x, pose.y)` ahead of Stage 5.

---

## 5. Stage 3: Carrier Lattice FFT & 8-DoF Perspective Homography

**File:** [`core/src/cm2_carrier.c`](../core/src/cm2_carrier.c)

### Step 3a: Windowed 2D FFT & Radial-Shell Spectral Whitening

1. **Gaussian-Hann Window (`cm2_apply_carrier_window`):** Multiplies `zero_mean` by $\text{Hann}(i) \cdot \exp\!\left(-\frac{(i - c)^2}{2(0.22 N)^2}\right)$. Concentrating energy near the image center keeps the carrier peak sharp even under **25°–30° perspective tilt**, where the spatial frequency varies strongly toward the far and near edges.
2. **Radial-Shell Spectral Whitening:** Optical defocus blur attenuates spatial frequencies by $e^{-2\pi^2 \sigma^2 f^2}$. On raw FFT power, heavy defocus makes low-frequency code blobs taller than the carrier peak! Computing the smoothed ring average `rad_mean[r]` over $[r-1, r, r+1]$ and forming $\text{SNR}(f_x, f_y) = P(f_x, f_y) / \text{rad\_mean}[r]$ **cancels isotropic defocus MTF exactly**.
3. **Peak Scoring:** Ranks candidate bins by $\text{SNR} \cdot P^{1/4}$ (mild raw-power tie-breaker so true fundamentals beat weaker high-frequency diagonal harmonics at $\sqrt{2} f$), with a gentle $+12\%$ prior near `hint_freq` during tracking.

### Step 3b: Sub-Bin Refinement & Diagonal-Harmonic Unaliasing

- `refine_carrier_peak()` evaluates the exact centered 2D DFT via $O(N)$ trig recurrence (`eval_centered_dft`) on 3 coarse-to-fine 3×3 grids (`0.30 → 0.10 → 0.03` cycles/frame), returning both refined $(\mathbf{k}_1, \mathbf{k}_2)$ and exact center phases $\phi_1, \phi_2 \in [-0.5, 0.5)$ via `atan2(im, re) / 2π`.
- **Dual Diagonal-Harmonic Guards:** Because the 2D dot array also has weaker peaks at the $\pm 45^\circ$ diagonal harmonics $\mathbf{f}_1 \pm \mathbf{f}_2$ (frequency $\sqrt{2} f$), both after refining $\mathbf{k}_1$ and after refining $(\mathbf{k}_1, \mathbf{k}_2)$, the code probes the half-diagonals $\frac{1}{2}(\mathbf{k}_1 \pm \mathbf{k}_2)$. If both half-diagonals have strong whitened SNR **and** higher combined power (`> 1.2×` or `> 0.8×`), it unaliases down to the true fundamentals.
- **Single-Axis Blur Fallback:** If $\mathbf{k}_2$ is smeared below threshold by directional motion blur while $\mathbf{k}_1$ is strong (`snr1 >= 2 * min_carrier_snr`), it synthesizes an orthogonal $\mathbf{k}_2 = (-k_{1y}, k_{1x})$ so Stage 5 can still recover a 1D fix.

### Step 3c: Coarse-to-Fine 5×5 Baseband Carrier Homography Refinement

Perspective tilt makes the local carrier frequency vary smoothly across the image according to an 8-DoF projective homography $H$ (with $h_8 = 1$). Rather than detecting corner markers or running RANSAC, `refine_perspective_homography()` solves directly for $H$ in 5 damped Gauss-Newton iterations:

1. **Baseband Demodulation (`demod_and_pool_5x5`):** Multiplies `zero_mean(x, y)` by $e^{-i 2\pi u_H(x, y)}$ (and separately $e^{-i 2\pi v_H(x, y)}$) using a **256-entry cosine LUT** (replacing ~82,000 `cosf`/`sinf` calls/frame for a **3.4× ESP32 speedup**), then integrates with Gaussian weights ($\sigma = 4.2$ px) over a **5×5 grid of overlapping patches**. Each patch yields a wrapped residual phase error $\Delta u_{\text{raw}}, \Delta v_{\text{raw}} \in [-0.5, 0.5)$ and carrier amplitude `amp`.
2. **Center-Outward BFS Phase Unwrapping:** Starting at center patch `(2, 2)`, visits patches in BFS rings outward, unwrapping each patch relative to the amplitude-weighted average of its already-visited 4-neighbors: $\Delta u = \bar{u} + \operatorname{wrap}_{[-0.5, 0.5)}(\Delta u_{\text{raw}} - \bar{u})$.
3. **Coarse-to-Fine Ring Schedule:**
   - **Iterations 0–1 (`ring = 1`, inner 3×3 patches):** Near the center (±11 px), phase error stays well below $\pm 0.5$ cycles even at 30° tilt, locking in the projective terms $(h_6, h_7)$ without unwrapping slips.
   - **Iterations 2–4 (`ring = 2`, all 5×5 patches):** Refines all 8 parameters across the full 64×64 frame down to `< 0.004` cell RMS residual.
4. **Robust Damped Gauss-Newton:** Each observation uses Huber weighting (threshold `0.22` cells) and squared normalized patch amplitude, with Levenberg-style diagonal damping (`1e-4` on affine terms $h_0 \dots h_5$, `1e-2` on projective terms $h_6, h_7$). Updates are rejected if any image corner denominator $w_c \notin [0.25, 4.0]$; the lowest-RMS homography is kept if `best_rms < 0.28`.

---

## 6. Stage 4 & Stage 5: Lattice Sampling, Masked Rank-1 SVD & Decoding

**File:** [`core/src/cm2_decoder.c`](../core/src/cm2_decoder.c)

### Stage 4: 5-Point Cross Sampling & Masked Rank-1 SVD

1. **Direct Homography Sampling (`cm2_sample_lattice`):** Projects every integer lattice cell $(u, v) \in [-16, +16]^2$ back to camera pixels via `H_inv`. For every in-bounds cell (`margin = 0.5 px`), samples a 5-point dot-matched cross (`center` weight 0.40, `±0.16` cell along $u, v$ weight 0.15 each) via bilinear interpolation—staying strictly inside the `0.625` dot while boosting pixel SNR.
2. **Zero-Library Masked Rank-1 Grayscale SVD (`cm2_rank1_svd`):**
   - Subtracts the global valid-cell mean so $B \in \{0, 1\}$ maps symmetrically to $\{-A, +A\}$.
   - Runs **5 iterations of masked alternating least squares** (power iteration) initialized from the highest-energy row:
     $$v_r \leftarrow \frac{\sum_{c \in \mathcal{V}_r} M_{r,c} u_c}{\sum_{c \in \mathcal{V}_r} u_c^2}, \qquad u_c \leftarrow \frac{\sum_{r \in \mathcal{V}_c} M_{r,c} v_r}{\sum_{r \in \mathcal{V}_c} v_r^2}$$
     normalizing $\|v\| = \|u\| = 1$ each step. Computes optimal scalar $\sigma$ and explained variance $R^2 = 1 - \frac{\|M - \sigma v u^T\|_F^2}{\|M\|_F^2}$.
   - **Sign convention:** Because $B = 1$ is white ($+$) when $S_X \ne S_Y$ and $B = 0$ is black ($-$) when $S_X = S_Y$, we have $M_{r,c} \propto -(-1)^{S_X[c]} (-1)^{S_Y[r]}$. Negating `soft_v[r] = -v[r]` makes `(soft_u[c] > 0) ^ (soft_v[r] > 0) == B(c, r)` directly (up to flipping *both* `soft_u` and `soft_v`).
   - **Low-$R^2$ Ortho Fallback (`cm2_pipeline.c`):** If `rank1_r2 < 0.65`, tests an equal-pitch orthogonal lattice from $\mathbf{k}_1$ alone (`cm2_build_ortho_lattice_from_k1`) into `ctx->scratch.grid_alt` and adopts it if $R^2$ jumps by `> 0.08` (crucial when directional blur corrupts $\mathbf{k}_2$).

### Stage 5: Soft Scoring, Blur Erasure Guard, Chase-2 & Chirality Repair

1. **Axis Hypothesis Scoring (`score_axis_hypothesis`):** Evaluates a candidate `(world_axis, center_coord, reversed)` across *all* visible valid bits along the axis (typically 18–26 bits, well beyond the 16-bit lookup window!), computing normalized soft correlation $\text{soft\_score} = |\sum s_g e_g| / \sum |s_g|$, polarity `inverted`, `span_matched`, and `bit_errors`.
2. **Motion-Blur Erasure Guard:** Under ~1.0-cell directional motion blur along an axis, bit transitions average to $\frac{1}{2}(+1 - 1) = 0$, collapsing ~40–50% of `soft` entries near zero while shrinking runs of `1`s into another valid low-weight Gabrić–Sawada window. Any axis where **> 25% of valid entries have $|s_g| < 0.22 \cdot \text{rms}(s)$** is rejected immediately—yielding **0 false positives** across all 280 motion-blur/rolling-shutter trials and cleanly activating 1D survival on the sharp orthogonal axis.
3. **Decoding Hierarchy (`cm2_decode_grid`):**
   - **Path A — Odometry-Guided Local Soft Correlation (`try_odom_guided_decode`):** When `pose.initialized` and `drift_frames <= 10`, maps the lattice Jacobian through `prior_pose.theta` to predict `(world_axis, reversed, center_coord)` and searches `±6` cells directly by soft correlation (requiring `soft_score >= min_soft_score + 0.05`, margin `>= 0.18` over 2nd-best, matching XOR polarity, and right-handed chirality). Tolerates ~25–30% bit errors!
   - **Path B — Global Prefix-Bucketed Differential Lookup + Chase-2 (`decode_axis_global`):** Slides every valid $n$-bit window, computes the 15-bit differential code, and queries `cm2_index_lookup_diff()`. If the zero-flip hit isn't spotless, **Chase-2** probes the 3 flips of the two lowest-confidence bits (`weak1`, `weak2`, `{weak1, weak2}`), requiring at least `n + 1` verified matching bits on flipped candidates to block random collisions.
   - **Chirality & Polarity Repair:** If both axes decode independently but violate `is_right_handed_pair()` ($\det J_{\text{world}} > 0$, distinct world axes, `u.inverted == v.inverted`), each axis is re-decoded constrained to the physically valid `(req_axis, req_rev)` partner of the other. If neither repair succeeds, both conflicting axes are discarded rather than leaking a false fix.
4. **Continuous Sub-Cell Pose & Polar-Decomposed Heading:**
   - World coordinates add the homography center phase: $X = c_X + d_X \cdot \phi_X$, $Y = c_Y + d_Y \cdot \phi_Y$.
   - Under simultaneous 3D pitch and roll, the single-axis tangent $\operatorname{atan2}(dY/dx, dX/dx)$ is skewed by $\operatorname{atan2}(\sin\text{pitch}\sin\text{roll}, \cos\text{roll})$. Using the exact 2D polar decomposition of the center Jacobian:
     $$\theta = \operatorname{atan2}\!\left(\frac{\partial Y}{\partial x} - \frac{\partial X}{\partial y},\; \frac{\partial X}{\partial x} + \frac{\partial Y}{\partial y}\right)$$
     cancels shear and cuts pitch+roll yaw bias cleanly.
5. **Single-Axis 1D Survival (`CM2_FIX_SINGLE_AXIS`):** If exactly one axis decodes with high confidence (`bit_errors <= 1`, `span_matched >= n + 2`, `soft_score >= min_soft_score + 0.14`), it emits an exact 1D coordinate (X or Y) plus full 360° heading $\theta$.

---

## 7. Stage 6: Gating, Kidnapping Recovery & Complementary Fusion

**File:** [`core/src/cm2_pipeline.c`](../core/src/cm2_pipeline.c)

- **Drift-Scaled Innovation Gate:** $\text{gate} = \text{max\_innovation\_cells} + 1.5 \cdot \text{drift\_frames}$ (default base 25 cells).
- **In-Gate Full Fix:** Blends predicted VO pose with the absolute fix using `alpha = cfg.fusion_alpha` (`0.80`), jumping to `0.95` after $\ge 3$ frames of drift for snappy re-convergence after blackouts (1-frame recovery in benchmark). Smooths `last_scale` and `last_carrier_freq` with a 0.7/0.3 EMA.
- **Consistent Kidnapping Recovery:** Out-of-gate full fixes are rejected unless `> max_rejections` (default 5) consecutive rejected fixes are **mutually consistent** with each other (each within `max_innovation_cells` of `(last_rej_x, last_rej_y)`). Scattered outliers reset the counter to 0; a true teleportation locks cleanly in 5–6 frames.
- **Single-Axis Update:** When initialized, fuses the surviving axis coordinate (X or Y) and heading $\theta$ with gain `single_axis_alpha` (`0.45`) when within `gate`.

---

## 8. Embedded Design, Memory Layout & ESP32 Performance

**Files:** [`core/include/cm2_pipeline.h`](../core/include/cm2_pipeline.h), [`esp32/components/codemap2/cm2_fft_esp32.c`](../esp32/components/codemap2/cm2_fft_esp32.c), [`esp32/main/app_main.c`](../esp32/main/app_main.c)

### Static SRAM & Stack Budget (Verified in ESP-IDF v5.4 + QEMU)

| Component | Size | Where | Notes |
| --- | ---: | --- | --- |
| `Cm2Context.zero_mean` | 16,384 B | Static DRAM (`.bss`) | 64×64 float |
| `Cm2Context.fft_re` + `fft_im` | 32,768 B | Static DRAM (`.bss`) | 2 × 64×64 float (also scratch for homography & SVD) |
| `Cm2Context.scratch` (`Cm2ScratchUnion`) | 16,384 B | Static DRAM (`.bss`) | Shared union: `float img[64*64]` / `Cm2GridWorkspace grid_alt` |
| `Cm2Context.vo` (`Cm2VoState`) | 24,600 B | Static DRAM (`.bss`) | 6 × 32×32 float (`prev`, `cur`, `corr`) + filter state |
| `Cm2Context.grid` + structs | 6,088 B | Static DRAM (`.bss`) | 33×33 workspace + lattice + decode + pose |
| **Total `Cm2Context`** | **96,224 B (94.0 KB)** | Static DRAM | **0 bytes heap allocated** (`delta = 0 B` in QEMU) |
| `s_crop_buf` (OV2640 `96×96 → 64×64`) | 4,096 B | Static DRAM (`.bss`) | Zero-copy pass-through if custom 64×64 window used |
| `s_interleaved` (`cm2_fft_esp32.c`) | 512 B | Static DRAM (`.bss`) | Single-row interleaved buffer for `dsps_fft2r_fc32` |
| Core-1 `localization_task` peak stack | **3,648 / 8,192 B** | FreeRTOS task stack | Compile-enforced `-Wstack-usage=3072` per function |
| `libcodemap2.a` code + map index | **32.3 KB `.text` + 33.3 KB `.rodata`** | SPI Flash | `cm2_render_montage` GC'd automatically on ESP32 |

### Per-Stage Timing on Emulated Xtensa LX6 @ 240 MHz (`make esp32-qemu`)

| Stage | Time (ms) | Share | Bottleneck / Future Optimization Lever |
| --- | ---: | ---: | --- |
| Stage 1 (`mean`) | 0.71 ms | 4.1% | Already $O(1)$/px separable box filter |
| Stage 2 (`vo`) | 2.35 ms | 13.7% | `guizar_sicairos_refine` 2×(7×7) DFTs; narrowing to 5×5 cuts ~40% |
| Stage 3 (`carrier+H`) | 12.86 ms | 75.1% | 5-iter 5×5 homography + 3×3 DFT peak refine; skipping full-5×5 GN when `iter==2` RMS is tiny or seeding `H` from previous frame when tracking can push ESP32 >100 FPS |
| Stage 4 (`sample+svd`) | 1.12 ms | 6.5% | Hardware FPU makes float Rank-1 SVD nearly free |
| Stage 5 (`decode`) | 0.09 ms | 0.5% | 10-bit prefix bucket + odom soft corr |
| **Tracked Frame Total** | **18.04 ms (~55.4 FPS)** | **100%** | *(QEMU virtual-cycle estimate; validate SPI flash cache hit rate on silicon)* |

### Dual-Core FreeRTOS & Pulsed LED Strobe (`esp32/main/app_main.c`)

- **Core 1 (priority 9, 8 KB stack):** Runs `cm2_process_frame()` exclusively and publishes a compact `Cm2TelemetrySnapshot` under a FreeRTOS spinlock (`portMUX_TYPE`), then notifies Core 0 via `xTaskNotifyGive()`.
- **Core 0 (priority 5, 3 KB stack):** Formats and prints CSV telemetry over UART without ever blocking or racing with Core 1.
- **Shrouded Pulsed-LED Pseudo-Global Shutter:** Enabling `CONFIG_CM2_PULSED_STROBE_ENABLE` pulses GPIO 4 (`150 µs` default) inside a light-tight shroud around the downward OV2640 lens. Because the floor is otherwise dark, only the `150 µs` pulse exposes the sensor—collapsing rolling-shutter skew and motion smear to `< 0.3` cells even at ~2 m/s. For exact alignment at top speed, trigger the pulse from a rising-edge GPIO ISR on `pin_vsync` (GPIO 25).
- **Future DRAM trim (if adding Wi-Fi + HTTP server):** `zero_mean` can be stored as `int16_t` (−8 KB) and VO's `cur_fft_re/im` + `corr_im` can reuse `fft_re/im` (−12 KB), trimming `Cm2Context` from 94 KB down to ~74 KB with zero algorithmic change.

---

## 9. Configuration Reference & Debugging Guide

### `Cm2Config` Parameters ([`core/include/cm2_types.h`](../core/include/cm2_types.h))

| Field | Default | Meaning & When to Tune |
| --- | ---: | --- |
| `min_freq` / `max_freq` | `13.0` / `29.5` | Carrier search band in cycles/frame (corresponds to `64/29.5 = 2.17` to `64/13.0 = 4.92` px/cell). Must keep `min_freq` high enough that ≥16 cells fit in frame and code-spectrum energy is excluded. |
| `min_carrier_snr` | `5.5` | Minimum radial-whitened peak SNR for $\mathbf{k}_1$ (`0.70×` for $\mathbf{k}_2$). Lower slightly for extreme defocus; raise to reject featureless floors. |
| `min_rank1_r2` | `0.42` | Minimum Rank-1 SVD explained variance $R^2$ to attempt decoding. Clean frames score `0.90–0.99`; heavy blur/noise/occlusion scores `0.50–0.85`; blank/off-map frames score `< 0.30`. |
| `min_soft_score` | `0.58` | Minimum normalized soft correlation along an axis. Higher = fewer false positives, lower = more aggressive noise tolerance. |
| `min_verified_bits` | `16` | Clamped to `>= index->word_length`. Increasing to 17–18 tightens FP rejection at the expense of max zoom (`px/cell`). |
| `enable_perspective` | `1` | Runs 5×5 baseband carrier homography refinement. Set to `0` on a rigidly perpendicular camera to cut `carrier+H` time ~3×. |
| `enable_chase` | `1` | Enables Chase-2 soft bit-flip error correction (2 weakest bits per window). |
| `enable_odom_prior` | `1` | Tries ±6-cell odometry-guided soft correlation before global prefix-bucket search. |
| `enable_single_axis` | `1` | Allows 1D survival updates when directional blur erases one axis. |
| `fusion_alpha` / `single_axis_alpha` | `0.80` / `0.45` | Complementary filter gains blending absolute fixes onto VO predictions. |
| `max_innovation_cells` / `max_rejections` | `25.0` / `5` | Outlier gate (cells) and consecutive consistent jumps required to trigger a kidnapping reset. |
| `vo_peak_threshold` / `vo_bandlimit_radius` | `0.015` / `11` | BLPOC peak/sum confidence cutoff and frequency radius in the 32×32 VO FFT. |

### How to Diagnose Failures Visually

Run `make sim` (interactive OpenCV GUI) or `make dataset && make eval-dataset` (which exports `datasets/*_traj.png` and `datasets/07_combined_gauntlet_replay.mp4`). The 3×2 diagnostic montage (`cm2_render_montage`) shows every intermediate stage live:

| Top-Left `(0,0)` | Top-Center `(0,1)` | Top-Right `(0,2)` |
| --- | --- | --- |
| **Raw 64×64 input** | **Zero-mean + projected lattice dots** (bright dot = cell `(0,0)`) | **Centered log-magnitude 2D FFT** (4 bright carrier peaks at $\pm\mathbf{k}_1, \pm\mathbf{k}_2$) |
| **Bottom-Left `(1,0)`** | **Bottom-Center `(1,1)`** | **Bottom-Right `(1,2)`** |
| **Sampled rectified 33×33 grid** (should look like crisp aligned checkerboard rows/cols) | **Rank-1 SVD reconstructed binary XOR** (compare visually against `(1,0)`) | **32×32 BLPOC correlation surface** (sharp bright dot = strong VO lock) |

**Quick triage checklist:**
- Lattice dots in `(0,1)` don't sit on white dot centers → check `snr1/snr2`, `phase_residual`, or whether `px/cell` drifted outside `[2.2, 4.0]`.
- `(0,1)` looks aligned but `(1,1)` looks wrong / `rank1_r2 < 0.42` → check for extreme blur, glare saturation, or heavy occlusion.
- `(1,1)` looks crisp (`R^2 > 0.85`) but `Fix: NONE` → check `u_axis`/`v_axis` `span_total` (need ≥16 visible cells along each axis) or whether camera lens distortion pushed outer cells off-grid.
- Trajectory drifts during blackouts → check `(1,2)` BLPOC peak sharpness and `vo.peak_ratio`.
