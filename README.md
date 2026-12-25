# CodeMapLocalization

Experimental C99/C++11 research prototype for absolute 2D localization and visual odometry over a printed binary **code map** using a low-resolution (64×64) grayscale camera, targeting resource-constrained microcontrollers (ESP32-CAM) as well as desktop Python and ROS 2 setups.

The map encodes orthogonal row and column **DMLS** (directional/de-Bruijn-like maximal-length sequence) bit patterns—each row/column XOR combination produces a 2D binary grid where any local window uniquely identifies its `(x, y)` coordinate and orientation (modulo inversion/reversal handled during generation and lookup).

> **Status:** Experimental / early prototype (`0.0.0` in ROS 2 packages; `stash/` contains scratch scripts). No formal releases or benchmark numbers are published here.

## Features & Pipeline

- **Sequence generation (`dmls_gen`)** — Generates 1D binary DMLS sequences whose substrings of length `word_length` remain unique under reversal and bit inversion.
- **Map & index generation (`map_index_gen`)** — Validates a DMLS YAML file, builds a sorted binary-search lookup table (`core/src/mls_index.c`), and exports binary P4 PBM map image(s) (`code_map_<x>_<y>.pbm`).
- **Embedded C99 core (`core`)** — Runs frame-by-frame localization on 64×64 8-bit grayscale images with no dynamic allocation inside the main loop:
  1. Histogram & Otsu thresholding (`img_histogram`, `img_compute_otsu_threshold`).
  2. Dominant-orientation estimation & derotation (`img_estimate_rotation`, `img_derotate`).
  3. Phase-correlation visual odometry with 2D FFT, median filtering, and quadrant tracking (`odom_update`, `img_phase_correlation`, `img_subpixel_registration`).
  4. Hyper-sharpening, edge masking, and binarization into a 64×64 `BitMatrix64` (`img_hyper_sharpen`, `img_to_bm64`).
  5. Axis-code extraction and scale search decoded against the sorted `MlsIndex` (`bm64_extract_axiscodes`, `ac64_scale_search_location`).
  6. Temporal outlier rejection and odometry correction (`outlier_filter_location`, `odom_set_location`).
- **ESP32-CAM firmware (`esp32_app`)** — Captures 64×64 grayscale frames, substitutes `esp-dsp` FFT via `fft.c`, runs `run_all_tests()` at boot, logs CSV (serial and optional SD card) and optional MJPEG recordings, controls optional PWM/auto-intensity LED illumination, and serves a gzip-compressed HTTP web UI with JSON telemetry and live camera tuning.
- **Python bindings & apps (`python_app`)** — Builds `libcodemap.so` via `ctypes` (`codemap/core.py`) for an interactive OpenCV simulator (`sim_app.py`), live webcam demo (`webcam_app.py`), and 115200-baud serial CSV reader (`serial_app.py`).
- **ROS 2 wrapper (`ros2`)** — Exposes `serial` and `webcam` nodes publishing `geometry_msgs/msg/PoseStamped` on `pose` and custom `code_map_localization_msgs/msg/Localization` on `localization`.

```mermaid
flowchart LR
    dmls["dmls_gen (DMLS generator)"] --> yaml["sequences/*.yaml"]
    yaml --> idx["map_index_gen (Index and PBM generator)"]
    idx --> mls["core/src/mls_index.c"]
    idx --> pbm["code_map_x_y.pbm"]
    mls --> core["core (C99 localization library)"]
    core --> esp["esp32_app (ESP32-CAM firmware)"]
    core --> py["python_app (libcodemap.so and apps)"]
    core --> ros["ros2 (ROS 2 packages)"]
    pbm --> sim["python_app/sim_app.py"]
```

Shared code between modules (`bitwise_utils.{h,c}`, `mls_query.{h,c}`, `core/include/`, `core/src/`, `python_app/codemap/`, and submodule paths) is linked via repository symlinks rather than copied.

## Project Structure

| Path | Description |
| --- | --- |
| `core/` | Core C99 localization library (`include/`, `src/`), unit tests (`src/tests/`), compiled sequence index (`src/mls_index.c`), and test/replay runner (`test.c`). |
| `dmls_gen/` | C++11 CLI tool that searches for long DMLS binary sequences and writes YAML files. |
| `map_index_gen/` | C++11 CLI tool that validates DMLS YAML sequences, generates `mls_index.c`, and outputs tiled or full `code_map_<x>_<y>.pbm` files. |
| `sequences/` | Pre-generated DMLS YAML files for word lengths 15–20 (`dmls_15_5005_2152db51a1538b22.yaml` matches the checked-in `core/src/mls_index.c`). |
| `esp32_app/` | ESP-IDF firmware project (`main/`, `components/code_map_localization/`), Kconfig options (`main/Kconfig.projbuild`), embedded web UI (`main/www/`), and `esp-dsp` FFT wrapper (`fft.c`). |
| `python_app/` | Builds `libcodemap.so`; contains `codemap/` helpers, `sim_app.py`, `webcam_app.py`, `serial_app.py`, `requirements.txt`, and checked-in `code_map_0_0.pbm` (5005×5005). |
| `ros2/` | Three ROS 2 packages: `code_map_localization_msgs`, `code_map_localization_core`, and `code_map_localization` (nodes, launch files, lint tests). |
| `scripts/` | Utility shell scripts: `mjpeg2raw.sh` (`ffmpeg` conversion helper) and `autoformat.sh` (`clang-format` / `yapf`). |
| `submodules/` | Git submodules: `micro_image_utils`, `mxgen`, `esp32-camera`, and `esp-dsp`. |
| `stash/` | Scratch/prototyping files (`autodecoder/`, `mls_gen/`, `lookup_gen.py`, `mecanum.ino`, `mouse_capture.py`). |
| `common.mk` | Shared GNU Make rules (`-std=c99`/`-std=c++11`, `-Wall -Wextra -Wpedantic -Wshadow`, `-Ofast -DNDEBUG` default or `mode=debug`). |
| `.clang-format` | Formatting configuration used by `scripts/autoformat.sh`. |
| `LICENSE` | MIT License. |

## Requirements

### Submodules (Required)

Initialize submodules before building `core`, `python_app`, `esp32_app`, or `ros2`:

```bash
git submodule update --init --recursive
```

Configured in `.gitmodules`:

- `submodules/micro_image_utils` ([wzli/micro_image_utils](https://github.com/wzli/micro_image_utils)) — image primitives, Otsu threshold, rotation, FFT, and test helpers used by `core`.
- `submodules/mxgen` ([wzli/mxgen](https://github.com/wzli/mxgen)) — C macro serialization for JSON/CSV messages in `core/include/msg_defs.h`.
- `submodules/esp32-camera` ([wzli/esp32-camera](https://github.com/wzli/esp32-camera)) — camera driver fork used by `esp32_app`.
- `submodules/esp-dsp` ([espressif/esp-dsp](https://github.com/espressif/esp-dsp)) — FFT acceleration used by `esp32_app/components/code_map_localization/fft.c`.

> `dmls_gen` and `map_index_gen` only depend on `core/{include,src}/bitwise_utils.*` and `core/{include,src}/mls_query.*`, so they build without initialized submodules.

### Toolchains & Libraries

- **C/C++ tools:** `gcc` (`-std=c99`), `g++` (`-std=c++11`), GNU `make`, `libm`, and `libstdc++`.
- **ESP32 firmware (`esp32_app`):** ESP-IDF (both CMake/`idf.py` via `CMakeLists.txt` and legacy GNU Make via `Makefile` are present) targeting `esp32`, plus a supported camera module (`WROVER-KIT`, `ESP-EYE`, `M5Stack PSRAM`, `M5Stack Wide`, `AI-Thinker ESP32-CAM`, or custom pinout).
- **Python (`python_app`):** Python 3 with:
  - `opencv-python` (listed in `python_app/requirements.txt`)
  - `numpy` (imported by `codemap/core.py`, `sim_app.py`, and `webcam_app.py`)
  - `pyserial` (imported as `serial` by `codemap/serial.py`)
- **ROS 2 (`ros2`):** `colcon`, `ament_cmake`, `ament_python`, `rosidl_default_generators`, `rclpy`, `geometry_msgs`, `python3-opencv`, and `pyserial` (for the `serial` node). Note that the launch files use `node_executable` and the Python nodes access `declare_parameter(...)._value`, matching an older ROS 2 release API (pre-Foxy).
- **Optional helpers:** `ffmpeg` (`scripts/mjpeg2raw.sh`), `clang-format` and `yapf` (`scripts/autoformat.sh`), `gzip` (`esp32_app/main/www/compress_pages.sh`).

## Build & Run

All `common.mk`-based builds default to `-Ofast -DNDEBUG` and output under `./build/`; pass `mode=debug` for `-Og -g -DDEBUG`.

### Host C/C++ Tools & Shared Library

```bash
# Sequence generator -> dmls_gen/build/dmls_gen
make -C dmls_gen

# Map & index generator -> map_index_gen/build/map_index_gen
make -C map_index_gen

# Core unit test & raw-frame replay binary -> core/build/test
make -C core

# Python shared library -> python_app/build/libcodemap.so
make -C python_app
```

Install Python dependencies:

```bash
pip install -r python_app/requirements.txt
pip install numpy pyserial
```

### ESP32-CAM Firmware

Configure WiFi, camera model, exposure/gain, LED illuminator, and SD recording options under **Code Map Localization** in `menuconfig` (defined in `esp32_app/main/Kconfig.projbuild`). Do not commit real WiFi credentials into `esp32_app/sdkconfig`.

With ESP-IDF (`idf.py` / CMake):

```bash
cd esp32_app
idf.py menuconfig
idf.py build flash monitor
```

Or with the legacy GNU Make flow (requires `IDF_PATH`):

```bash
cd esp32_app
make menuconfig
make flash monitor
```

The default `esp32_app/sdkconfig` targets `esp32` with `CONFIG_CAMERA_MODEL_AI_THINKER=y`. If you edit `esp32_app/main/www/index.html`, recompress the embedded asset before building:

```bash
cd esp32_app/main/www && ./compress_pages.sh
```

Note that `esp32_app/components/code_map_localization/CMakeLists.txt` excludes `micro_image_utils/mfft.c` and compiles `fft.c`, which implements `fast_fourier_transform` and `fft_2d` using `esp-dsp`.

### ROS 2 Packages

From a ROS 2 workspace (or the repository root):

```bash
colcon build --base-paths ros2
source install/setup.bash
```

`code_map_localization_core` runs `make` in `ros2/code_map_localization_core` and installs `build/libcodemap.so` into `lib`.

## Usage

### 1. Generate a DMLS Sequence

```bash
./dmls_gen/build/dmls_gen <word_length>
```

- `word_length` must be between `1` and `32`.
- `dmls_gen/src/main.cpp` invokes `DmlsGen::generate_dmls` with `iterations = 0` (which wraps `uint64_t` in the loop), running continuously and writing `dmls_<word_length>_<sequence_length>_<hash>.yaml` in the current directory whenever a longer sequence is found. Stop with `Ctrl+C`.

Pre-generated sequences included in `sequences/`:

| File | Word Length | Sequence Length | Hash |
| --- | ---: | ---: | --- |
| `dmls_15_5005_2152db51a1538b22.yaml` | 15 | 5005 | `0x2152db51a1538b22` |
| `dmls_16_7260_3eb8a687eeee976e.yaml` | 16 | 7260 | `0x3eb8a687eeee976e` |
| `dmls_17_14421_b05759b4f239efb4.yaml` | 17 | 14421 | `0xb05759b4f239efb4` |
| `dmls_18_20584_145d0113cea4f6f1.yaml` | 18 | 20584 | `0x145d0113cea4f6f1` |
| `dmls_19_40094_e1720f1d1a9cbdc9.yaml` | 19 | 40094 | `0xe1720f1d1a9cbdc9` |
| `dmls_19_40523_ace6f320fb5ca7b2.yaml` | 19 | 40523 | `0xace6f320fb5ca7b2` |
| `dmls_20_57537_5d3d452419b7b353.yaml` | 20 | 57537 | `0x5d3d452419b7b353` |

The checked-in `core/src/mls_index.c` and `python_app/code_map_0_0.pbm` (5005×5005) correspond to `sequences/dmls_15_5005_2152db51a1538b22.yaml`.

### 2. Generate Map Index & PBM Map

```bash
./map_index_gen/build/map_index_gen [-w width_limit] [-h height_limit] sequences/dmls_15_5005_2152db51a1538b22.yaml
```

- `-w` / `-h` split the output into tiles of at most `width_limit` × `height_limit` pixels (default `0` outputs a single full map).
- Writes `mls_index.c` and `code_map_<x>_<y>.pbm` (binary P4 PBM) into the current working directory.
- To switch the compiled sequence, replace `core/src/mls_index.c` with the generated file and rebuild targets.

### 3. Core C API

Primary headers under `core/include/`:

- `localization_loop.h` — `LocalizationContext`, `localization_loop_run(ctx, image)`, `img_derotate(dst, src, bg_fill)`.
- `visual_odometry.h` — `VisualOdometry`, `Correlation`, `odom_update`, `odom_set_location`, `img_estimate_rotation`, `img_estimate_translation`, `img_phase_correlation`, `img_subpixel_registration`.
- `code_extraction.h` — `AxisCode`, `img_hyper_sharpen`, `img_to_bm64`, `bm64_extract_axiscodes`, `ac64_downsample` (plus 32-bit variants).
- `location_decode.h` — `AxisPosition`, `Location`, `ScaleMatch`, `OutlierFilter`, `ac64_scale_search_location`, `ac64_decode_position`, `deduce_location`, `outlier_filter_location`.
- `mls_query.h` — `MLS_ID`, `MLS_INDEX`, `mlsq_position_from_code`, `mlsq_sort_code_positions`.
- `msg_defs.h` & `debug_prints.h` — `mxgen`-generated `LocationMatchMsg`, `OdometryMsg`, `CorrelationMsg`, `LocalizationMsg` structs and helpers (`write_localization_msg`, `LocalizationContext_to_json`, `generate_pipeline_montage`, `bm64_save_to_pgm`).

Default parameters used across `core/test.c`, `esp32_app/main/app_main.c`, and `python_app/codemap/core.py`:

- `scale_step = 0.015f`
- `outlier_filter.quality_threshold = 0.05f`
- `outlier_filter.distance_threshold = 200`
- `outlier_filter.match_length_threshold = 3`
- `outlier_filter.xor_error_ratio_threshold = 4`
- `outlier_filter.max_rejection_count = 10`
- `odom.correlation.squared_magnitude_threshold = 0.01f`

### 4. Python Apps

Run `sim_app.py` and `webcam_app.py` from `python_app/` so they find `build/libcodemap.so` (and `code_map_0_0.pbm` for the simulator):

```bash
cd python_app

# Interactive simulator over code_map_0_0.pbm
python3 sim_app.py

# Live webcam localization (capture device 0, center-cropped and resized to 64x64)
python3 webcam_app.py

# Serial CSV stream reader (115200 baud) with optional CSV log output
python3 serial_app.py /dev/ttyUSB0 -c output.csv
```

Simulator (`sim_app.py`) controls:
- **Keys:** `w`/`a`/`s`/`d` pan, `q`/`e` rotate ±2°, `r`/`f` adjust zoom, `Esc` exit.
- **Mouse:** left-drag on `Navigate` pans; right-drag on `Navigate` rotates and zooms; right-click/drag on `CodeMap` jumps to a coordinate.
- **Trackbars:** `Rotation` and `Zoom` (`Navigate`); `Blur`, `Tunnel`, and `Noise` (`Pipeline`).

### 5. ESP32-CAM HTTP Endpoints

Served by `esp32_app/main/app_httpd.c` (default AP IP in `Kconfig.projbuild` is `192.168.4.1`; STA/AP credentials are configured via `menuconfig`):

- `GET /` — gzip-compressed web UI (`www/index.html.gz`).
- `GET /location` — JSON localization telemetry plus `extracted` and `decoded` axis-code words.
- `GET /capture?stream=<0..3>&lossless=<0|1>` — frame snapshot (JPEG by default, P5 PGM when `lossless` is non-zero).
- `GET /cam_params` — JSON snapshot of sensor parameters and `led_intensity`.
- `GET /stats` — heap statistics (and FreeRTOS task/runtime stats when enabled in SDK config).
- `GET /set_led_intensity?val=<n>` — sets LED illuminator duty / auto-intensity setpoint.
- `GET /set_<param>?val=<n>` — sets sensor parameters: `contrast`, `aec`, `aec2`, `aec_value`, `ae_level`, `agc`, `agc_gain`, `gainceiling`, `raw_gma`, `lenc`, `bpc`, `wpc`, `hmirror`, `vflip`.

CSV logs are printed over serial every frame by `app_record.c` and optionally written to `<run_index>/<CONFIG_RECORD_CSV_LOG_FILENAME>` on the mounted SD card (default `data.csv`). Raw MJPEG recording can also be enabled via `CONFIG_RECORD_RAW_FRAMES_ENABLE` (default `recording.mjpeg`).

### 6. ROS 2 Nodes

```bash
# Serial bridge (defaults: serial_device=/dev/ttyUSB0, csv_file='None', frame_id=map)
ros2 launch code_map_localization serial.launch.py

# Webcam node (defaults: capture_device='0', frame_id=map)
ros2 launch code_map_localization webcam.launch.py
```

Both nodes publish:
- `pose` (`geometry_msgs/msg/PoseStamped`)
- `localization` (`code_map_localization_msgs/msg/Localization`)

### 7. Helper Scripts

```bash
# Convert video/MJPEG to raw video (defaults to frames.raw)
./scripts/mjpeg2raw.sh input.mjpeg [output.raw]

# Format C/C++/Arduino and Python sources (skips mls_index.c, build/, esp32-camera/, esp-dsp/, submodules)
./scripts/autoformat.sh
```

## Testing

### Core C Unit Tests

```bash
make -C core
./core/build/test
```

With no arguments, `core/test.c` calls `run_all_tests()` (`core/include/tests.h`), which executes:
- `test_micro_image_utils`
- `test_bitwise_utils`
- `test_mls_query`
- `test_code_extraction`
- `test_visual_odometry`
- `test_location_decode`
- `test_localization_loop`

Returns `0` if all tests pass. `esp32_app/main/app_main.c` also calls `assert(!run_all_tests())` during startup.

### Offline Raw-Frame Replay

Passing a file path to `./core/build/test` reads contiguous 64×64 8-bit grayscale frames (4096 bytes each), prints CSV telemetry to stdout, and writes pipeline montage images (`00001.pgm`, `00002.pgm`, ...) in the current working directory:

```bash
./core/build/test path/to/frames_64x64_gray.raw
```

### ROS 2 Lint Tests

```bash
colcon test --packages-select code_map_localization code_map_localization_core
```

Runs `test_flake8.py` and `test_pep257.py` in `ros2/code_map_localization/test/` and `ament_lint_auto` in `ros2/code_map_localization_core/CMakeLists.txt`.

## Related Repositories

- [wzli/micro_image_utils](https://github.com/wzli/micro_image_utils) — lightweight image processing library for embedded microcontrollers.
- [wzli/mfft](https://github.com/wzli/mfft) — minimalist portable Fast Fourier Transform for small applications.
- [wzli/distance_transform](https://github.com/wzli/distance_transform) — in-place 2D distance transform without dynamic memory allocation.
- [wzli/mxgen](https://github.com/wzli/mxgen) — minimal C macros for struct serialization to JSON and CSV.
- [wzli/esp32-camera](https://github.com/wzli/esp32-camera) — fork of `espressif/esp32-camera` used by `esp32_app`.

## License

Licensed under the [MIT License](LICENSE) (Copyright (c) 2019 WenZheng Li).
