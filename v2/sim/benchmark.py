#!/usr/bin/env python3
"""Headless ABI, stress-test & throughput benchmark suite for CodeMapLocalization v2."""

import ctypes
import math
import subprocess
import tempfile
import time
from pathlib import Path
import numpy as np

from codemap2 import CM2_FIX_FULL, CM2_FIX_SINGLE_AXIS, CodeMapV2
from codemap2.core import Cm2Config, Cm2Context, Cm2DecodeResult, Cm2Lattice, Cm2Pose, Cm2VoState
from codemap2.renderer import CodeMapRenderer


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def verify_abi():
    repo = Path(__file__).resolve().parents[1]
    structs = [Cm2Config, Cm2Lattice, Cm2DecodeResult, Cm2VoState, Cm2Pose, Cm2Context]
    names = [s.__name__ for s in structs]
    src = '#include <stdio.h>\n#include "cm2_pipeline.h"\nint main(void){printf("' + \
          " ".join(["%zu"] * len(names)) + '\\n",' + ",".join(f"sizeof({n})" for n in names) + ");return 0;}"
    with tempfile.TemporaryDirectory() as td:
        exe = Path(td) / "abi_probe"
        subprocess.run(["gcc", "-std=c99", "-I", str(repo / "core" / "include"), "-x", "c", "-", "-o", str(exe)],
                       input=src.encode(), check=True)
        c_sizes = [int(x) for x in subprocess.check_output([str(exe)]).decode().split()]
    for name, cs, cls in zip(names, c_sizes, structs):
        if cs != ctypes.sizeof(cls):
            raise AssertionError(f"ABI mismatch for {name}: C={cs} != Python={ctypes.sizeof(cls)}")
    print(f"[ABI OK] All 6 C/Python structs match exact byte sizes (Cm2Context = {c_sizes[-1]} bytes = {c_sizes[-1]/1024:.1f} KB SRAM)")


def eval_batch(cm: CodeMapV2, renderer: CodeMapRenderer, trials: int, rng: np.random.Generator, **kwargs):
    full_ok = single_ok = fp = 0
    pos_errs, th_errs = [], []
    for _ in range(trials):
        cm.reset()
        tx = float(rng.uniform(200.0, len(renderer.sx) - 200.0))
        ty = float(rng.uniform(200.0, len(renderer.sy) - 200.0))
        th = float(rng.uniform(-math.pi, math.pi))
        params = dict(kwargs)
        if params.pop("random_motion_angle", False):
            params["motion_angle_rad"] = float(rng.uniform(-math.pi, math.pi))
        st = cm.process(renderer.render(tx, ty, theta=th, rng=rng, **params))
        if st == CM2_FIX_FULL:
            err = math.hypot(cm.ctx.pose.x - tx, cm.ctx.pose.y - ty)
            eth = abs(wrap_angle(cm.ctx.pose.theta - th))
            if err < 1.5 and eth < 0.25:
                full_ok += 1; pos_errs.append(err); th_errs.append(math.degrees(eth))
            else:
                fp += 1
        elif st == CM2_FIX_SINGLE_AXIS:
            good = cm.ctx.decode.u_axis if cm.ctx.decode.u_axis.valid else cm.ctx.decode.v_axis
            err1d = abs(cm.ctx.decode.x - tx) if good.world_axis == 0 else abs(cm.ctx.decode.y - ty)
            if err1d < 1.5: single_ok += 1
            else:           fp += 1
    rms = lambda xs: float(np.sqrt(np.mean(np.square(xs)))) if xs else float("nan")
    return 100.0 * full_ok / trials, 100.0 * single_ok / trials, fp, rms(pos_errs), rms(th_errs)


def run_trajectory_test(cm: CodeMapV2, renderer: CodeMapRenderer, rng: np.random.Generator):
    cm.reset()
    pos_errs, th_errs = [], []
    full_cnt = single_cnt = 0
    kidnap_frames = None
    for k in range(250):
        t = k * 0.04
        if k < 180:
            tx, ty = 1500.0 + 35.0 * math.sin(t), 2500.0 + 25.0 * math.sin(2.0 * t)
            vx, vy = 35.0 * 0.04 * math.cos(t), 25.0 * 0.04 * 2.0 * math.cos(2.0 * t)
        else:  # Kidnapped to a distant floor region at frame 180
            t2 = (k - 180) * 0.04
            tx, ty = 5200.0 + 20.0 * math.cos(t2), 4100.0 + 20.0 * math.sin(t2)
            vx, vy = -20.0 * 0.04 * math.sin(t2), 20.0 * 0.04 * math.cos(t2)
        th = math.atan2(vy, vx)
        frame = renderer.render(
            tx, ty, theta=th, px_per_cell=3.1 + 0.3 * math.sin(t * 0.7),
            pitch_deg=8.0 * math.sin(t * 1.3), roll_deg=6.0 * math.cos(t * 1.1),
            motion_blur_cells=math.hypot(vx, vy) * 0.20, motion_angle_rad=th,
            vignette=0.8, lighting_grad=0.2, noise_std=8.0,
            occlusion_radius=18.0 if (90 <= k < 102) else 0.0, rng=rng,
        )
        st = cm.process(frame)
        full_cnt += (st == CM2_FIX_FULL)
        single_cnt += (st == CM2_FIX_SINGLE_AXIS)
        err = math.hypot(cm.ctx.pose.x - tx, cm.ctx.pose.y - ty)
        if k < 180:
            pos_errs.append(err); th_errs.append(math.degrees(abs(wrap_angle(cm.ctx.pose.theta - th))))
        elif kidnap_frames is None and err < 1.0:
            kidnap_frames = k - 180
    return (float(np.sqrt(np.mean(np.square(pos_errs)))), float(np.percentile(pos_errs, 95)),
            float(np.sqrt(np.mean(np.square(th_errs)))), 100.0 * full_cnt / 250,
            100.0 * single_cnt / 250, kidnap_frames)


def main():
    verify_abi()
    cm = CodeMapV2()
    renderer = CodeMapRenderer(*cm.get_axis_sequences())
    rng = np.random.default_rng(2026)

    print("\n=== 1. SCALE SWEEP (360-deg random poses, 40 trials each) ===")
    print(f"{'px/cell':>8} | {'Full%':>6} | {'1D%':>5} | {'FP':>3} | {'RMS pos (cell)':>14} | {'RMS yaw (deg)':>13}")
    for ppc in [2.2, 2.4, 2.7, 3.0, 3.3, 3.6, 3.8, 4.0]:
        f, s, fp, rp, rt = eval_batch(cm, renderer, 40, rng, px_per_cell=ppc)
        print(f"{ppc:8.2f} | {f:6.1f} | {s:5.1f} | {fp:3d} | {rp:14.3f} | {rt:13.3f}")

    print("\n=== 2. PERSPECTIVE TILT SWEEP (px/cell=3.1, 40 random yaw trials each) ===")
    print(f"{'Pitch/Roll':>12} | {'Full%':>6} | {'1D%':>5} | {'FP':>3} | {'RMS pos (cell)':>14} | {'RMS yaw (deg)':>13}")
    for pitch, roll in [(0, 0), (10, 0), (15, 10), (20, 0), (20, -15), (25, 0), (25, 15), (30, 0)]:
        f, s, fp, rp, rt = eval_batch(cm, renderer, 40, rng, px_per_cell=3.1, pitch_deg=pitch, roll_deg=roll)
        print(f"{f'{pitch:+d}/{roll:+d}deg':>12} | {f:6.1f} | {s:5.1f} | {fp:3d} | {rp:14.3f} | {rt:13.3f}")

    for title, width, cases in [
        ("3. MOTION BLUR & ROLLING SHUTTER SWEEP (px/cell=3.1, 40 trials each)", 24, [
            ("Strobe 0.3 cell blur", dict(motion_blur_cells=0.3, random_motion_angle=True)),
            ("Blur 0.6 cell (axis-X)", dict(motion_blur_cells=0.6, motion_angle_rad=0.0)),
            ("Blur 1.0 cell (axis-X)", dict(motion_blur_cells=1.0, motion_angle_rad=0.0)),
            ("Blur 1.5 cell (axis-X)", dict(motion_blur_cells=1.5, motion_angle_rad=0.0)),
            ("Blur 0.8 cell (random)", dict(motion_blur_cells=0.8, random_motion_angle=True)),
            ("Rolling shutter 1.0 cell", dict(rolling_shutter_cells=1.0, motion_angle_rad=0.0)),
            ("Rolling shutter 2.0 cell", dict(rolling_shutter_cells=2.0, motion_angle_rad=0.0)),
        ]),
        ("4. LIGHTING, DEFOCUS, NOISE & OCCLUSION (px/cell=3.1, 40 trials each)", 28, [
            ("Heavy Vignette (tunnel=1.8)", dict(vignette=1.8)),
            ("Lighting Grad (0.55)", dict(lighting_grad=0.55)),
            ("Vignette 1.5 + Grad 0.4", dict(vignette=1.5, lighting_grad=0.4)),
            ("Defocus sigma=0.8 px", dict(defocus_sigma=0.8)),
            ("Defocus sigma=1.1 px", dict(defocus_sigma=1.1)),
            ("Gaussian Noise sigma=25", dict(noise_std=25.0)),
            ("Gaussian Noise sigma=40", dict(noise_std=40.0)),
            ("Occlusion r=12 px", dict(occlusion_radius=12.0)),
            ("Combined harsh real-world", dict(pitch_deg=15, roll_deg=-10, vignette=1.2, lighting_grad=0.3, defocus_sigma=0.6, noise_std=15.0)),
        ]),
    ]:
        print(f"\n=== {title} ===")
        print(f"{'Condition':>{width}} | {'Full%':>6} | {'1D%':>5} | {'FP':>3} | {'RMS pos':>8}")
        for label, kw in cases:
            f, s, fp, rp, _ = eval_batch(cm, renderer, 40, rng, px_per_cell=3.1, **kw)
            print(f"{label:>{width}} | {f:6.1f} | {s:5.1f} | {fp:3d} | {rp:8.3f}")

    print("\n=== 5. DYNAMIC TRAJECTORY (250 frames: figure-8 + tilt + occlusion + kidnapping) ===")
    rp, p95, rt, fpct, spct, kid = run_trajectory_test(cm, renderer, rng)
    print(f"  RMS pos = {rp:.3f} cells (P95 = {p95:.3f} cells), RMS yaw = {rt:.2f} deg")
    print(f"  Fix rates: Full = {fpct:.1f}%, 1D = {spct:.1f}%, Kidnap recovery = {kid} frames")

    print("\n=== 6. THROUGHPUT BENCHMARK ===")
    frame = renderer.render(1500.25, 2500.75, theta=0.42, px_per_cell=3.1, pitch_deg=15, roll_deg=-10)
    cm.reset()
    t0 = time.perf_counter()
    for _ in range(500):
        cm.process(frame)
    ms = 1000.0 * (time.perf_counter() - t0) / 500
    print(f"  Host C99 (-O3): {ms:.3f} ms/frame ({1000.0/ms:.0f} FPS)")


if __name__ == "__main__":
    main()
