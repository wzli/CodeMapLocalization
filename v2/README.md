# CodeMapLocalization v2

Absolute 2D+yaw indoor localization from a single 64×64 grayscale camera frame (designed for the same **ESP32-CAM / OV2640** hardware as v1), rebuilt from scratch around:

> **Deep technical guide:** See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for the full mathematical derivation, pipeline walkthrough, memory/stack budget, tuning reference, and visual debugging guide.

1. **Gabrić–Sawada (CPM 2024) Binary Orientable Sequences ($\text{OS}_2(n-1)$)** integrated to provably near-optimal **Differential M-Like Sequences (DMLS)** in milliseconds ($n = 20 \Rightarrow 252{,}453$ bits in 10.4 ms — **4.39× longer** than v1's greedy search).
2. **Carrier-Modulated Binary Outer-XOR Map** ($B(u,v) = S_X[u] \oplus S_Y[v]$, rendered as centered white squares of duty `0.625` on black), injecting sharp carrier peaks at $(\pm\mathbf{k}_1, \pm\mathbf{k}_2)$ in the 2D FFT for single-shot rotation, arbitrary scale (2.2–4.0 px/cell), affine shear, and sub-0.01-cell phase without any brute-force pitch sweep.
3. **Coarse-to-Fine 8-DoF Perspective Homography Refinement** via 3×3 $\to$ 5×5 baseband carrier phase unwrapping + damped Gauss-Newton in pure C99 (handles up to 30° pitch and combined 25°/15° pitch+roll tilt).
4. **Zero-Library Masked Grayscale Rank-1 SVD** (5-step power iteration) directly on rectified float samples — no hard binarization threshold, invariant to heavy vignetting, illumination gradients, defocus, and partial occlusion.
5. **Disjoint $S_X \neq S_Y$ Sequences + 10-Bit Prefix-Bucketed Differential Index + Chase-2 Soft Error Correction + Odometry-Guided Soft Correlation** — fits in **32.1 KB flash** (7,259 × 7,260 unique cells, 52.7 million unique cell coordinates), supports single-axis 1D survival under severe directional motion blur (1.0–1.5 cells), and rejects blurred erased axes with zero false positives.
6. **Band-Limited Phase-Only Correlation (Takita BLPOC + Guizar-Sicairos Subpixel VO)** with spinlock-safe telemetry and optional pulsed-LED pseudo-global-shutter strobe support on ESP32-CAM.

## Resource Footprint & Performance

| Metric | Value | Notes |
| --- | --- | --- |
| Hot-loop SRAM (`Cm2Context`) | **94.0 KB** (`96,224` B on Xtensa / `96,232` B x86_64) | Static allocation, **0 B heap delta**, **3,648 / 8,192 B** peak stack verified in QEMU |
| Flash map index (`n=16`, disjoint X/Y) | **32.1 KB** (`33.3 KB` `.rodata` in ELF) | 7,259 × 7,260 cells, 14,489 entries, avg bucket 14.1 |
| Host C99 (`-O3`) throughput | **0.49 ms/frame (~2,049 FPS)** | Pure C99 (`-Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Werror`) |
| Emulated ESP32 (Xtensa LX6 @ 240 MHz) | **18.0 ms/frame (~55.4 FPS)** | Verified in `qemu-system-xtensa` w/ `esp-dsp 1.8.2` (`mean 0.71 + vo 2.35 + carrier+H 12.86 + svd 1.12 + dec 0.09 ms`) |

## Repository Structure

```text
CodeMapLocalizationV2/
├── docs/                    # Deep technical architecture, math, tuning & debugging guide (ARCHITECTURE.md)
├── seq_gen/                 # C++17 Gabrić–Sawada OS_2(m) -> DMLS(m+1) generator + 4-symmetry verifier
├── sequences/               # Generated YAML sequences (gs_dmls_16.yaml, gs_dmls_18.yaml)
├── map_gen/                 # C++17 map tile (PGM) & prefix-bucketed C index generator
├── core/                    # Pure C99 localization engine (shared by sim & ESP32)
│   ├── include/             #   cm2_types, cm2_fft, cm2_index, cm2_carrier, cm2_decoder, cm2_vo, cm2_pipeline
│   ├── src/                 #   Portable C99 implementation + generated cm2_map_index.c
│   └── tests/               #   C99 unit tests (FFT, exhaustive 14,489-entry index, VO, 24-pose & tilt tests)
├── sim/                     # Python ctypes bindings, perspective/blur/lighting renderer, GUI & benchmark
│   ├── codemap2/            #   core.py (ABI-verified ctypes wrapper), renderer.py
│   ├── sim_gui.py           #   Interactive OpenCV simulator (WASD/QE + sliders + --snapshot)
│   └── benchmark.py         #   Headless stress-test & throughput suite
├── esp32/                   # ESP-IDF reference firmware & esp-dsp component
│   ├── components/codemap2/ #   IDF component swapping cm2_fft.c -> cm2_fft_esp32.c
│   └── main/                #   Dual-core FreeRTOS app_main.c + Kconfig.projbuild (pulsed strobe)
└── Makefile                 # Top-level build, test, benchmark, sim, and map regeneration targets
```

## Quickstart (Simulation & Tests)

### Prerequisites
- `gcc`, `g++`, `make`
- Python 3 with `numpy` and `opencv-python` (defaults to `.venv/bin/python`; override with `PYTHON=python3`)

### Build, Test & Benchmark

```bash
make all           # Build seq_gen, map_gen, and core (libcodemap2.so + test_core)
make test          # Run C99 unit tests (including exhaustive 14,489-entry index check)
make benchmark     # Run ABI check + scale/tilt/blur/lighting/trajectory/FPS stress benchmark
make dataset       # Generate 7 lossless 64x64 synthetic trajectory videos (2,850 frames) in datasets/
make eval-dataset  # Run C99 core on the 7 videos, emit JSON/MD report, *_traj.png plots & replay MP4
make sim           # Launch interactive OpenCV simulator
make esp32-build   # Cross-compile production ESP32-CAM firmware via ESP-IDF (podman or native)
make esp32-qemu    # Build & run FreeRTOS + esp-dsp self-test on emulated ESP32 in QEMU
```

Generate a single headless diagnostic montage image (3×2 panels: raw, zero-mean + projected lattice, FFT power spectrum, rectified grid, Rank-1 reconstruction, BLPOC peak):

```bash
.venv/bin/python sim/sim_gui.py --snapshot /tmp/cm2_snapshot.png
```

Regenerate the sequence, C index table, and a 256×256 printable/inspectable tile (`sim/test_map_256.pgm`):

```bash
make regenerate-map
```

Generate larger sequences (e.g., $n=20$):

```bash
./seq_gen/build/seq_gen 20 /tmp/gs_dmls_20.yaml
```

## Gabrić–Sawada Sequence Generator Benchmarks

| Order $n$ | Diff order $m=n-1$ | Generated Length | Theoretical Upper Bound ($2^{n-2}$) | Efficiency | Runtime | Disjoint X × Y Map |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 15 | 14 | 6,930 | 8,192 | 84.60% | 0.28 ms | 3,457 × 3,458 |
| **16** | **15** | **14,535** | **16,384** | **88.71%** | **0.54 ms** | **7,259 × 7,260** |
| 17 | 16 | 29,824 | 32,768 | 91.02% | 1.16 ms | 14,903 × 14,904 |
| 18 | 17 | 61,217 | 65,536 | 93.41% | 1.98 ms | 30,599 × 30,600 |
| 19 | 18 | 124,386 | 131,072 | 94.90% | 4.69 ms | 62,183 × 62,184 |
| 20 | 19 | 252,453 | 262,144 | 96.30% | 10.41 ms | 126,216 × 126,217 |

*(v1's greedy search at $n=20$ produced 57,537 bits; Gabrić–Sawada yields **4.39×** the map dimension — **19.3×** the floor area — in 10 ms.)*

## Simulation Benchmark Summary (`make benchmark`)

Measured on `n=16` disjoint map (7,259 × 7,260 cells), 40 randomized 360° poses per condition:

- **Scale sweep (2.20 – 4.00 px/cell, no scale search loop):**
  - 95.0% – 100.0% full 2D fix (100.0% at 2.20, 2.40, 2.70, 3.30, 3.60, 3.80 px/cell)
  - 0.003 – 0.005 cell RMS position error, 0.011° – 0.024° RMS yaw error
- **Perspective tilt sweep (3.1 px/cell):**
  - `+0/+0°`: 100.0% Full (0.003 cell RMS, 0.010° yaw)
  - `+10/+0°`: 100.0% Full (0.003 cell RMS, 0.016° yaw)
  - `+15/+10°`: 97.5% Full (0.004 cell RMS)
  - `+20/+0°`: 92.5% Full + 5.0% 1D (0.005 cell RMS, 0.014° yaw, 0 FP)
  - `+20/-15°`: 95.0% Full + 2.5% 1D (0.005 cell RMS, 0 FP)
  - `+30/+0°`: 90.0% Full (0.019 cell RMS, 0.074° yaw, 0 FP)
- **Motion blur & rolling shutter (0 false positives across all 280 trials):**
  - Pulsed strobe (0.3 cell blur): **100.0% Full**, 0.002 cell RMS, 0 FP
  - Rolling shutter (1.0 / 2.0 cell skew): **100.0% / 97.5% Full**, 0.005 / 0.009 cell RMS, 0 FP
  - Directional blur 0.6 cell (axis-X): **87.5% Full + 7.5% 1D** (95.0% total, 0 FP)
  - Directional blur 1.0 cell (axis-X): **17.5% Full + 80.0% 1D** (97.5% total, 0 FP)
  - Directional blur 1.5 cell (axis-X): **45.0% Full + 55.0% 1D** (100.0% total, 0 FP)
- **Lighting, defocus, noise & occlusion:**
  - Heavy vignette (1.8), lighting gradient (0.55), and combined vignette+grad: **100.0% Full, 0 FP**
  - Optical defocus $\sigma = 0.8$ / $1.1$ px: **97.5% / 95.0% Full (+2.5% 1D), 0 FP**
  - Additive Gaussian noise $\sigma = 25$ / $40$: **97.5% / 97.5% Full, 0 FP**
  - Central occlusion ($r = 12$ px): **97.5% Full + 2.5% 1D (100.0%), 0 FP**
  - Combined harsh (15°/-10° tilt + vignette 1.2 + grad 0.3 + defocus 0.6 + noise 15): **95.0% Full**, 0.008 cell RMS
- **Dynamic 250-frame trajectory (figure-8 + dynamic pitch/roll + 12-frame heavy occlusion + kidnapping at frame 180):**
  - **RMS pos = 0.142 cells (P95 = 0.114 cells)**, **RMS yaw = 1.29°**
  - **97.6% Full + 0.4% 1D** fix rate; **5-frame** kidnapping recovery

## Synthetic Video Trajectory Benchmark (`make dataset && make eval-dataset`)

7 deterministic lossless 64×64 grayscale videos (`FFV1` `.mkv`, 2,850 frames total) with radial barrel distortion, dynamic suspension pitch/roll, variable altitude, strobe vs. unstrobed directional motion blur, rolling shutter, rotating lighting gradients, OV2640 AEC flicker, occlusions, 15-frame blackouts, 12°/frame spins, and teleportation kidnappings:

| Scenario | <0.5 cell | <1.0 cell | <2.0 cell | ATE Med | ATE RMSE | ATE P95 | Yaw RMSE | Full% | 1D% | >5c Out% | Recovery |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `01_nominal_warehouse` | 100.0% | 100.0% | 100.0% | 0.013 | 0.022 | 0.040 | 0.77° | 99.2% | 0.0% | 0.0% | — |
| `02_perspective_rough_floor` | 98.5% | 99.5% | 99.8% | 0.038 | 0.165 | 0.118 | 1.93° | 96.0% | 0.2% | 0.0% | — |
| `03_high_speed_strobe_vs_blur` | 92.5% | 93.8% | 97.0% | 0.011 | 0.503 | 1.454 | 0.35° | 87.5% | 11.0% | 0.0% | — |
| `04_harsh_lighting_defocus` | 96.5% | 97.0% | 98.5% | 0.021 | 0.516 | 0.235 | 3.28° | 88.8% | 3.8% | 0.2% | — |
| `05_occlusions_and_dropouts` | 94.3% | 98.4% | 100.0% | 0.014 | 0.219 | 0.627 | 0.51° | 100.0% | 0.0% | 0.0% | blackout `[1, 1]` |
| `06_kidnapping_and_spins` | 95.4% | 95.4% | 95.4% | 0.026 | 0.137 | 0.342 | 2.16° | 95.1% | 0.0% | 0.0% | kidnap `[5, 6, 5]` |
| `07_combined_gauntlet` | 96.5% | 97.8% | 98.2% | 0.027 | 0.356 | 0.202 | 1.50° | 94.9% | 1.4% | 0.2% | kidnap `[5]`, blackout `[1]` |

## ESP32-CAM Deployment & QEMU Hardware Verification

The `esp32/` project compiles the exact same `core/src/*.c` engine for Xtensa LX6 (`espressif/esp-dsp 1.8.2` + `espressif/esp32-camera 2.2.0`).

- **Cross-compile production ESP32-CAM firmware** (uses native `idf.py` if active, or `docker.io/espressif/idf:v5.4` via `podman`):
  ```bash
  make esp32-build
  ```
  Verified binary size: **373 KB** (64% of 1 MB app partition free), **124.9 / 180.7 KB** static DRAM (`libcodemap2.a`: `512 B` DRAM, `32.3 KB` `.text`, `33.3 KB` `.rodata`).
- **Run emulated ESP32 FreeRTOS + `esp-dsp` self-test in QEMU (`qemu-system-xtensa -machine esp32`):**
  ```bash
  make esp32-qemu
  ```
  Verified **7/7 PASS** on emulated Xtensa LX6 @ 240 MHz: `0.002–0.016` cell error across clean, rotated, scaled, 20°/-15° tilted, and vignetted/noisy frames, **`18.04 ms/frame` (~55.4 FPS)** tracked trajectory, **`3,648 / 8,192 B`** peak Core-1 task stack, and **`0 B`** heap allocation delta.
- **High-speed motion blur mitigation (shrouded pulsed-LED strobe):**
  Enable `CONFIG_CM2_PULSED_STROBE_ENABLE` (`100–200 µs` pulse on GPIO 4 inside a light-tight shroud) to turn the rolling-shutter OV2640 into a pseudo-global shutter. For peak speed, fire the pulse from a rising-edge GPIO ISR on `pin_vsync` (GPIO 25).

