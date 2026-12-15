#!/usr/bin/env python3
"""
Synthetic Trajectory Video Benchmark Dataset Generator for CodeMapLocalization v2.

Generates 7 deterministic, lossless grayscale 64x64 videos (.mkv, FFV1 codec) with exact
per-frame ground truth (_gt.csv) covering realistic robot trajectories, dynamic perspective
tilt, lens barrel distortion, speed/blur/rolling-shutter regimes, harsh lighting/AEC flicker,
occlusions/blackouts, rapid spins, and kidnapping events.
"""

import argparse
import csv
import json
import math
import subprocess
from pathlib import Path
import numpy as np

from codemap2 import CodeMapV2
from codemap2.renderer import CodeMapRenderer

FPS = 50.0  # Nominal ESP32-CAM 64x64 frame rate


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def smooth_path_xy(points, n_frames):
    """Interpolate a smooth closed/open trajectory through control waypoints via Catmull-Rom."""
    pts = np.asarray(points, dtype=np.float64)
    seg_lens = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
    s_ctrl = np.concatenate([[0.0], np.cumsum(seg_lens)])
    s_eval = np.linspace(0.0, s_ctrl[-1], n_frames)
    # Piecewise cubic Hermite interpolation (finite-difference tangents)
    m = len(pts)
    tang = np.zeros_like(pts)
    tang[0] = (pts[1] - pts[0]) / max(s_ctrl[1] - s_ctrl[0], 1e-6)
    tang[-1] = (pts[-1] - pts[-2]) / max(s_ctrl[-1] - s_ctrl[-2], 1e-6)
    for i in range(1, m - 1):
        tang[i] = (pts[i + 1] - pts[i - 1]) / max(s_ctrl[i + 1] - s_ctrl[i - 1], 1e-6)

    out = np.zeros((n_frames, 2), dtype=np.float64)
    for k, sv in enumerate(s_eval):
        i = min(m - 2, int(np.searchsorted(s_ctrl, sv, side="right")) - 1)
        i = max(0, i)
        h = max(s_ctrl[i + 1] - s_ctrl[i], 1e-6)
        u = (sv - s_ctrl[i]) / h
        u2, u3 = u * u, u * u * u
        out[k] = (
            (2 * u3 - 3 * u2 + 1) * pts[i]
            + (u3 - 2 * u2 + u) * h * tang[i]
            + (-2 * u3 + 3 * u2) * pts[i + 1]
            + (u3 - u2) * h * tang[i + 1]
        )
    return out


def scenario_frames(name: str):
    """Yield per-frame ground-truth + camera-degradation dicts for each benchmark scenario."""
    if name == "01_nominal_warehouse":
        # Smooth warehouse loop with straights, S-curves, gentle scale & mild real-world noise
        pts = [(1200, 1200), (1320, 1200), (1380, 1260), (1380, 1380),
               (1290, 1420), (1240, 1340), (1180, 1390), (1140, 1280), (1200, 1200)]
        xy = smooth_path_xy(pts, 400)
        for k in range(400):
            t = k / FPS
            vx, vy = (xy[min(k + 1, 399)] - xy[max(k - 1, 0)]) * (0.5 if 0 < k < 399 else 1.0)
            yield dict(
                x=xy[k, 0], y=xy[k, 1], theta=math.atan2(vy, vx),
                px_per_cell=3.15 + 0.30 * math.sin(0.9 * t),
                pitch_deg=3.0 * math.sin(1.4 * t), roll_deg=2.5 * math.cos(1.1 * t),
                vx=vx, vy=vy, blur_cells=math.hypot(vx, vy) * 0.15, blur_angle=math.atan2(vy, vx),
                rs_cells=0.2, defocus=0.25, vignette=0.6, grad=0.15, grad_ang=0.4 * t,
                lens_k1=-0.06, contrast=1.0, offset=0.0, noise=6.0, occ_r=0.0, blackout=False, event="",
            )

    elif name == "02_perspective_rough_floor":
        # Heavy suspension pitch/roll oscillation (+/-22 deg pitch, +/-14 deg roll) + lens distortion
        n = 400
        for k in range(n):
            t = k * 0.035
            x = 2200.0 + 55.0 * math.sin(t)
            y = 2600.0 + 40.0 * math.sin(2.0 * t)
            vx, vy = 55.0 * 0.035 * math.cos(t), 40.0 * 0.035 * 2.0 * math.cos(2.0 * t)
            th = math.atan2(vy, vx)
            yield dict(
                x=x, y=y, theta=th,
                px_per_cell=3.10 + 0.50 * math.sin(1.3 * t),
                pitch_deg=22.0 * math.sin(1.7 * t), roll_deg=14.0 * math.cos(2.1 * t),
                vx=vx, vy=vy, blur_cells=math.hypot(vx, vy) * 0.15, blur_angle=th,
                rs_cells=0.25, defocus=0.35, vignette=0.8, grad=0.2, grad_ang=t,
                lens_k1=-0.10, contrast=1.0, offset=0.0, noise=8.0, occ_r=0.0, blackout=False, event="",
            )

    elif name == "03_high_speed_strobe_vs_blur":
        # Accelerating corridor run: pulsed strobe segments interspersed with unstrobed blur + RS bursts
        n = 400
        x, y = 3200.0, 1800.0
        for k in range(n):
            t = k / FPS
            speed = 0.6 + 2.2 * (0.5 - 0.5 * math.cos(2.0 * math.pi * k / 200.0))
            th = 0.35 * math.sin(0.8 * t)
            vx, vy = speed * math.cos(th), speed * math.sin(th)
            x += vx; y += vy
            # Frames 120..180 and 290..350 simulate unstrobed rolling-shutter + directional motion blur
            unstrobed = (120 <= k < 180) or (290 <= k < 350)
            blur = speed * (0.48 if unstrobed else 0.12)
            rs = speed * (0.65 if unstrobed else 0.05)
            yield dict(
                x=x, y=y, theta=th, px_per_cell=3.1,
                pitch_deg=4.0 * math.sin(2.0 * t), roll_deg=3.0 * math.cos(1.7 * t),
                vx=vx, vy=vy, blur_cells=blur, blur_angle=th, rs_cells=rs,
                defocus=0.2, vignette=0.7, grad=0.15, grad_ang=0.0,
                lens_k1=-0.05, contrast=1.0, offset=0.0, noise=7.0, occ_r=0.0, blackout=False,
                event="unstrobed_blur" if unstrobed else "strobe",
            )

    elif name == "04_harsh_lighting_defocus":
        # Severe vignetting, rotating gradient, focus drift, OV2640 AEC flicker, high noise
        n = 400
        for k in range(n):
            t = k * 0.03
            x, y = 4200.0 + 45.0 * math.cos(t), 3400.0 + 45.0 * math.sin(t)
            vx, vy = -45.0 * 0.03 * math.sin(t), 45.0 * 0.03 * math.cos(t)
            th = math.atan2(vy, vx)
            yield dict(
                x=x, y=y, theta=th, px_per_cell=3.1 + 0.25 * math.sin(t),
                pitch_deg=8.0 * math.sin(1.2 * t), roll_deg=6.0 * math.cos(0.9 * t),
                vx=vx, vy=vy, blur_cells=0.2, blur_angle=th, rs_cells=0.2,
                defocus=0.50 + 0.50 * math.sin(1.5 * t),
                vignette=1.25 + 0.55 * math.sin(0.8 * t),
                grad=0.45, grad_ang=1.8 * t, lens_k1=-0.08,
                contrast=0.80 + 0.25 * math.sin(3.5 * t), offset=12.0 * math.cos(2.7 * t),
                noise=18.0 + 12.0 * math.sin(1.1 * t), occ_r=0.0, blackout=False, event="",
            )

    elif name == "05_occlusions_and_dropouts":
        # Debris occlusions + two 15-frame total blackouts (floor cable/tape crossing)
        pts = [(1500, 4800), (1620, 4820), (1680, 4920), (1610, 5020), (1500, 4980), (1500, 4800)]
        xy = smooth_path_xy(pts, 400)
        for k in range(400):
            t = k / FPS
            vx, vy = (xy[min(k + 1, 399)] - xy[max(k - 1, 0)]) * (0.5 if 0 < k < 399 else 1.0)
            th = math.atan2(vy, vx)
            blackout = (110 <= k < 125) or (260 <= k < 275)
            occ = 14.0 if ((50 <= k < 85) or (180 <= k < 220) or (310 <= k < 350)) else 0.0
            yield dict(
                x=xy[k, 0], y=xy[k, 1], theta=th, px_per_cell=3.15,
                pitch_deg=6.0 * math.sin(1.5 * t), roll_deg=5.0 * math.cos(1.2 * t),
                vx=vx, vy=vy, blur_cells=0.2, blur_angle=th, rs_cells=0.15,
                defocus=0.3, vignette=0.8, grad=0.2, grad_ang=0.5 * t,
                lens_k1=-0.05, contrast=1.0, offset=0.0, noise=8.0, occ_r=occ, blackout=blackout,
                event="blackout" if blackout else ("occlusion" if occ > 0 else ""),
            )

    elif name == "06_kidnapping_and_spins":
        # Physically continuous path with rapid in-place 360-deg spins (12 deg/frame), zoom jumps, and 3 kidnappings
        n = 350
        zones = [(900.0, 900.0), (5400.0, 2100.0), (2300.0, 6100.0), (6100.0, 5800.0)]
        for k in range(n):
            z_idx = 0 if k < 90 else (1 if k < 180 else (2 if k < 265 else 3))
            kl = k - [0, 90, 180, 265][z_idx]
            bx, by = zones[z_idx]
            # Pause orbital phase cleanly during frames 35..64 for a continuous 360-deg in-place spin
            if 35 <= kl < 65:
                t_orb = 35 * 0.05
                x, y = bx + 20.0 * math.cos(t_orb), by + 20.0 * math.sin(t_orb)
                vx, vy = 0.0, 0.0
                th0 = math.atan2(math.cos(t_orb), -math.sin(t_orb))
                th = wrap_angle(th0 + (2.0 * math.pi) * (kl - 34) / 30.0)
                ev = "fast_spin"
            else:
                eff_k = kl if kl < 35 else (kl - 30)
                t_orb = eff_k * 0.05
                x, y = bx + 20.0 * math.cos(t_orb), by + 20.0 * math.sin(t_orb)
                vx, vy = -20.0 * 0.05 * math.sin(t_orb), 20.0 * 0.05 * math.cos(t_orb)
                th = math.atan2(vy, vx)
                ev = "kidnap" if kl == 0 and z_idx > 0 else ""
            ppc = 2.4 if z_idx == 1 else (3.7 if z_idx == 2 else 3.1)
            yield dict(
                x=x, y=y, theta=th, px_per_cell=ppc,
                pitch_deg=7.0 * math.sin(t_orb), roll_deg=5.0 * math.cos(t_orb),
                vx=vx, vy=vy, blur_cells=0.2, blur_angle=th, rs_cells=0.1,
                defocus=0.25, vignette=0.7, grad=0.15, grad_ang=t_orb,
                lens_k1=-0.06, contrast=1.0, offset=0.0, noise=8.0, occ_r=0.0, blackout=False, event=ev,
            )

    elif name == "07_combined_gauntlet":
        # Full real-world gauntlet: figure-8 + tilt + altitude + blur + vignette + noise + occlusion + kidnap
        n = 500
        for k in range(n):
            kidnapped = k >= 340
            t = (k if not kidnapped else (k - 340)) * 0.032
            if not kidnapped:
                x, y = 2600.0 + 55.0 * math.sin(t), 3900.0 + 38.0 * math.sin(2.0 * t)
                vx, vy = 55.0 * 0.032 * math.cos(t), 38.0 * 0.032 * 2.0 * math.cos(2.0 * t)
            else:
                x, y = 5500.0 + 35.0 * math.cos(t), 1600.0 + 35.0 * math.sin(t)
                vx, vy = -35.0 * 0.032 * math.sin(t), 35.0 * 0.032 * math.cos(t)
            th = math.atan2(vy, vx)
            blackout = (160 <= k < 170)
            occ = 13.0 if (230 <= k < 260) else 0.0
            ev = "kidnap" if k == 340 else ("blackout" if blackout else ("occlusion" if occ > 0 else ""))
            yield dict(
                x=x, y=y, theta=th, px_per_cell=3.1 + 0.40 * math.sin(0.9 * t),
                pitch_deg=15.0 * math.sin(1.4 * t), roll_deg=11.0 * math.cos(1.1 * t),
                vx=vx, vy=vy, blur_cells=math.hypot(vx, vy) * 0.22, blur_angle=th,
                rs_cells=0.35, defocus=0.45 + 0.25 * math.sin(1.3 * t),
                vignette=1.1 + 0.35 * math.cos(0.7 * t), grad=0.30, grad_ang=1.2 * t,
                lens_k1=-0.08, contrast=0.92 + 0.12 * math.sin(2.5 * t), offset=5.0 * math.sin(1.9 * t),
                noise=12.0, occ_r=occ, blackout=blackout, event=ev,
            )
    else:
        raise ValueError(f"Unknown scenario: {name}")


ALL_SCENARIOS = [
    "01_nominal_warehouse",
    "02_perspective_rough_floor",
    "03_high_speed_strobe_vs_blur",
    "04_harsh_lighting_defocus",
    "05_occlusions_and_dropouts",
    "06_kidnapping_and_spins",
    "07_combined_gauntlet",
]


def write_scenario(out_dir: Path, name: str, renderer: CodeMapRenderer, seed: int):
    rng = np.random.default_rng(seed)
    mkv_path = out_dir / f"{name}.mkv"
    csv_path = out_dir / f"{name}_gt.csv"

    # Pipe raw 64x64 uint8 frames into ffmpeg FFV1 lossless grayscale container
    ff = subprocess.Popen(
        [
            "ffmpeg", "-y", "-loglevel", "error",
            "-f", "rawvideo", "-pix_fmt", "gray", "-s", "64x64", "-r", str(int(FPS)), "-i", "-",
            "-c:v", "ffv1", "-level", "3", "-pix_fmt", "gray", str(mkv_path),
        ],
        stdin=subprocess.PIPE,
    )
    fields = [
        "frame", "timestamp_s", "x", "y", "theta_rad", "px_per_cell", "pitch_deg", "roll_deg",
        "vx", "vy", "blur_cells", "rs_cells", "defocus", "vignette", "noise_std", "lens_k1",
        "occlusion_r", "blackout", "event",
    ]
    n_frames = 0
    with open(csv_path, "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=fields)
        wr.writeheader()
        for k, p in enumerate(scenario_frames(name)):
            img = renderer.render(
                p["x"], p["y"], theta=p["theta"], px_per_cell=p["px_per_cell"],
                pitch_deg=p["pitch_deg"], roll_deg=p["roll_deg"],
                motion_blur_cells=p["blur_cells"], motion_angle_rad=p["blur_angle"],
                rolling_shutter_cells=p["rs_cells"], defocus_sigma=p["defocus"],
                vignette=p["vignette"], lighting_grad=p["grad"], lighting_grad_angle=p["grad_ang"],
                lens_k1=p["lens_k1"], contrast_scale=p["contrast"], brightness_offset=p["offset"],
                noise_std=p["noise"], occlusion_radius=p["occ_r"], blackout=p["blackout"], rng=rng,
            )
            ff.stdin.write(img.tobytes())
            wr.writerow({
                "frame": k, "timestamp_s": f"{k / FPS:.4f}",
                "x": f"{p['x']:.5f}", "y": f"{p['y']:.5f}", "theta_rad": f"{p['theta']:.6f}",
                "px_per_cell": f"{p['px_per_cell']:.4f}",
                "pitch_deg": f"{p['pitch_deg']:.3f}", "roll_deg": f"{p['roll_deg']:.3f}",
                "vx": f"{p['vx']:.4f}", "vy": f"{p['vy']:.4f}",
                "blur_cells": f"{p['blur_cells']:.3f}", "rs_cells": f"{p['rs_cells']:.3f}",
                "defocus": f"{p['defocus']:.3f}", "vignette": f"{p['vignette']:.3f}",
                "noise_std": f"{p['noise']:.2f}", "lens_k1": f"{p['lens_k1']:.3f}",
                "occlusion_r": f"{p['occ_r']:.1f}", "blackout": int(p["blackout"]),
                "event": p["event"],
            })
            n_frames += 1

    ff.stdin.close()
    if ff.wait() != 0:
        raise RuntimeError(f"ffmpeg failed while writing {mkv_path}")
    print(f"  [GEN] {name:30s} : {n_frames:4d} frames -> {mkv_path.name} ({mkv_path.stat().st_size / 1024:.1f} KB)")
    return {"name": name, "frames": n_frames, "fps": FPS, "video": mkv_path.name, "gt_csv": csv_path.name}


def main():
    ap = argparse.ArgumentParser(description="Generate synthetic trajectory video benchmark dataset")
    ap.add_argument("--out", type=str, default="datasets", help="Output directory")
    ap.add_argument("--scenarios", nargs="*", default=ALL_SCENARIOS, help="Scenarios to generate")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    cm = CodeMapV2()
    renderer = CodeMapRenderer(*cm.get_axis_sequences())

    print(f"Generating {len(args.scenarios)} lossless 64x64 trajectory videos in {out_dir}/...")
    manifest = {"fps": FPS, "frame_size": 64, "scenarios": []}
    for i, name in enumerate(args.scenarios):
        manifest["scenarios"].append(write_scenario(out_dir, name, renderer, seed=20260 + i))

    with open(out_dir / "manifest.json", "w") as f:
        json.dump(manifest, f, indent=2)
    print(f"Done! Manifest written to {out_dir / 'manifest.json'}")


if __name__ == "__main__":
    main()
