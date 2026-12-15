"""Python ctypes bindings for CodeMapLocalization v2 C99 core library."""

import ctypes as C
import os
from pathlib import Path
import numpy as np

CM2_FRAME_SIZE = 64
CM2_VO_SIZE = CM2_FRAME_SIZE // 2
CM2_GRID_RADIUS = 16
CM2_GRID_DIM = 2 * CM2_GRID_RADIUS + 1

CM2_FIX_NONE, CM2_FIX_SINGLE_AXIS, CM2_FIX_FULL = 0, 1, 2
CM2_AXIS_X, CM2_AXIS_Y, CM2_AXIS_NONE = 0, 1, 255


class Cm2Vec2f(C.Structure):
    _fields_ = [("x", C.c_float), ("y", C.c_float)]


class Cm2Homography(C.Structure):
    _fields_ = [("h", C.c_float * 9)]


class Cm2Lattice(C.Structure):
    _fields_ = [
        ("k1", Cm2Vec2f), ("k2", Cm2Vec2f),
        ("phase1", C.c_float), ("phase2", C.c_float),
        ("snr1", C.c_float), ("snr2", C.c_float),
        ("pitch1", C.c_float), ("pitch2", C.c_float),
        ("H", Cm2Homography), ("H_inv", Cm2Homography),
        ("phase_residual", C.c_float), ("valid", C.c_bool), ("perspective_refined", C.c_bool),
    ]


class Cm2AxisDecode(C.Structure):
    _fields_ = [
        ("world_axis", C.c_uint8), ("reversed", C.c_uint8), ("inverted", C.c_uint8),
        ("bit_errors", C.c_uint8), ("center_coord", C.c_uint16), ("span_matched", C.c_uint8),
        ("span_total", C.c_uint8), ("soft_score", C.c_float), ("valid", C.c_bool),
    ]


class Cm2DecodeResult(C.Structure):
    _fields_ = [
        ("status", C.c_int), ("x", C.c_float), ("y", C.c_float), ("theta", C.c_float),
        ("scale", C.c_float), ("quality", C.c_float), ("rank1_r2", C.c_float),
        ("u_axis", Cm2AxisDecode), ("v_axis", Cm2AxisDecode), ("used_odom_prior", C.c_uint8),
    ]


class Cm2Pose(C.Structure):
    _fields_ = [
        ("x", C.c_float), ("y", C.c_float), ("theta", C.c_float),
        ("vx", C.c_float), ("vy", C.c_float), ("corr_peak_ratio", C.c_float),
        ("drift_frames", C.c_uint32), ("frame_count", C.c_uint32), ("initialized", C.c_bool),
    ]


class Cm2Config(C.Structure):
    _fields_ = [
        ("min_freq", C.c_float), ("max_freq", C.c_float), ("min_carrier_snr", C.c_float),
        ("min_rank1_r2", C.c_float), ("min_soft_score", C.c_float),
        ("min_verified_bits", C.c_uint8), ("enable_perspective", C.c_uint8),
        ("enable_chase", C.c_uint8), ("enable_odom_prior", C.c_uint8),
        ("enable_single_axis", C.c_uint8), ("fusion_alpha", C.c_float),
        ("single_axis_alpha", C.c_float), ("max_innovation_cells", C.c_float),
        ("max_rejections", C.c_uint8), ("vo_peak_threshold", C.c_float),
        ("vo_bandlimit_radius", C.c_uint8),
    ]


class Cm2MapIndex(C.Structure):
    _fields_ = [
        ("sequence", C.POINTER(C.c_uint32)), ("sorted_positions", C.POINTER(C.c_uint16)),
        ("prefix_buckets", C.POINTER(C.c_uint16)), ("sequence_length", C.c_uint16),
        ("num_entries", C.c_uint16), ("x_length", C.c_uint16), ("y_offset", C.c_uint16),
        ("y_length", C.c_uint16), ("word_length", C.c_uint8), ("prefix_bits", C.c_uint8),
    ]


class Cm2GridWorkspace(C.Structure):
    _fields_ = [
        ("samples", C.c_float * (CM2_GRID_DIM * CM2_GRID_DIM)),
        ("valid", C.c_uint8 * (CM2_GRID_DIM * CM2_GRID_DIM)),
        ("soft_u", C.c_float * CM2_GRID_DIM), ("soft_v", C.c_float * CM2_GRID_DIM),
        ("valid_u", C.c_uint8 * CM2_GRID_DIM), ("valid_v", C.c_uint8 * CM2_GRID_DIM),
        ("rank1_r2", C.c_float),
    ]


class Cm2VoState(C.Structure):
    _fields_ = [
        ("prev_fft_re", C.c_float * (CM2_VO_SIZE * CM2_VO_SIZE)),
        ("prev_fft_im", C.c_float * (CM2_VO_SIZE * CM2_VO_SIZE)),
        ("cur_fft_re", C.c_float * (CM2_VO_SIZE * CM2_VO_SIZE)),
        ("cur_fft_im", C.c_float * (CM2_VO_SIZE * CM2_VO_SIZE)),
        ("corr_re", C.c_float * (CM2_VO_SIZE * CM2_VO_SIZE)),
        ("corr_im", C.c_float * (CM2_VO_SIZE * CM2_VO_SIZE)),
        ("prev_dx", C.c_float * 2), ("prev_dy", C.c_float * 2),
        ("last_dx_px", C.c_float), ("last_dy_px", C.c_float), ("peak_ratio", C.c_float),
        ("has_prev", C.c_bool), ("has_vel_history", C.c_bool),
    ]


class Cm2ScratchUnion(C.Union):
    _fields_ = [
        ("img", C.c_float * (CM2_FRAME_SIZE * CM2_FRAME_SIZE)),
        ("grid_alt", Cm2GridWorkspace),
    ]


class Cm2Context(C.Structure):
    _fields_ = [
        ("cfg", Cm2Config), ("index", C.POINTER(Cm2MapIndex)),
        ("zero_mean", C.c_float * (CM2_FRAME_SIZE * CM2_FRAME_SIZE)),
        ("fft_re", C.c_float * (CM2_FRAME_SIZE * CM2_FRAME_SIZE)),
        ("fft_im", C.c_float * (CM2_FRAME_SIZE * CM2_FRAME_SIZE)),
        ("scratch", Cm2ScratchUnion), ("grid", Cm2GridWorkspace),
        ("lattice", Cm2Lattice), ("decode", Cm2DecodeResult),
        ("vo", Cm2VoState), ("pose", Cm2Pose),
        ("last_carrier_freq", C.c_float), ("last_scale", C.c_float),
        ("last_rej_x", C.c_float), ("last_rej_y", C.c_float),
        ("consecutive_rejections", C.c_uint8),
    ]


def load_library(lib_path=None):
    if lib_path is None:
        lib_path = Path(__file__).resolve().parents[2] / "core" / "build" / "libcodemap2.so"
    lib = C.CDLL(os.fspath(lib_path))
    u8p = C.POINTER(C.c_uint8)
    sigs = {
        "cm2_init": ([C.POINTER(Cm2Context), C.POINTER(Cm2MapIndex), C.POINTER(Cm2Config)], None),
        "cm2_reset": ([C.POINTER(Cm2Context)], None),
        "cm2_process_frame": ([C.POINTER(Cm2Context), u8p], C.c_int),
        "cm2_render_montage": ([u8p, u8p, C.POINTER(Cm2Context)], None),
        "cm2_index_get_axis_bit": ([C.POINTER(Cm2MapIndex), C.c_uint8, C.c_uint16], C.c_uint8),
    }
    for name, (args, res) in sigs.items():
        fn = getattr(lib, name)
        fn.argtypes, fn.restype = args, res
    return lib


class CodeMapV2:
    """High-level Python wrapper around the C99 Cm2Context."""

    def __init__(self, lib=None, cfg=None):
        self.lib = lib if lib is not None else load_library()
        self.ctx = Cm2Context()
        self.default_index = Cm2MapIndex.in_dll(self.lib, "CM2_DEFAULT_INDEX")
        self.lib.cm2_init(C.byref(self.ctx), C.byref(self.default_index), C.byref(cfg) if cfg else None)
        self._last_frame = np.zeros((CM2_FRAME_SIZE, CM2_FRAME_SIZE), dtype=np.uint8)

    def reset(self):
        self.lib.cm2_reset(C.byref(self.ctx))

    def process(self, frame: np.ndarray) -> int:
        arr = np.ascontiguousarray(frame, dtype=np.uint8)
        if arr.shape != (CM2_FRAME_SIZE, CM2_FRAME_SIZE):
            raise ValueError(f"Expected {(CM2_FRAME_SIZE, CM2_FRAME_SIZE)}, got {arr.shape}")
        self._last_frame = arr
        return int(self.lib.cm2_process_frame(C.byref(self.ctx), arr.ctypes.data_as(C.POINTER(C.c_uint8))))

    def montage(self) -> np.ndarray:
        out = np.empty((2 * CM2_FRAME_SIZE, 3 * CM2_FRAME_SIZE), dtype=np.uint8, order="C")
        self.lib.cm2_render_montage(
            out.ctypes.data_as(C.POINTER(C.c_uint8)),
            self._last_frame.ctypes.data_as(C.POINTER(C.c_uint8)),
            C.byref(self.ctx),
        )
        return out

    def get_axis_sequences(self):
        idx_p = C.byref(self.default_index)
        x_len, y_len = int(self.default_index.x_length), int(self.default_index.y_length)
        sx = np.fromiter((self.lib.cm2_index_get_axis_bit(idx_p, CM2_AXIS_X, i) for i in range(x_len)), np.uint8, x_len)
        sy = np.fromiter((self.lib.cm2_index_get_axis_bit(idx_p, CM2_AXIS_Y, i) for i in range(y_len)), np.uint8, y_len)
        return sx, sy
