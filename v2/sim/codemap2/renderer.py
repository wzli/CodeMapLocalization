"""Vectorized 3D projective camera & degradation simulator for CodeMapLocalization v2."""

import cv2
import numpy as np


class CodeMapRenderer:
    """
    Renders 64x64 grayscale frames of the carrier-modulated outer-XOR floor with:
      - 3D perspective (pitch, roll, yaw, altitude/scale) & radial lens distortion (k1)
      - Directional motion blur & rolling-shutter row skew
      - Optical defocus, LED tunnel vignetting, rotating illumination gradient
      - Auto-exposure contrast/brightness flicker, sensor noise, occlusions & blackouts
    """

    def __init__(self, sx: np.ndarray, sy: np.ndarray, frame_size: int = 64,
                 duty: float = 0.625, focal_px: float = 64.0):
        self.sx = np.asarray(sx, dtype=np.uint8)
        self.sy = np.asarray(sy, dtype=np.uint8)
        self.frame_size = int(frame_size)
        self.half_duty = 0.5 * float(duty)
        self.focal_px = float(focal_px)

        n, half_c = self.frame_size, 0.5 * (self.frame_size - 1)
        coords = (np.arange(n * 2, dtype=np.float32) + 0.5) / 2.0 - 0.5 - half_c
        gx, gy = np.meshgrid(coords, coords)
        self._rx, self._ry = gx / self.focal_px, gy / self.focal_px
        self._ray_r2 = self._rx ** 2 + self._ry ** 2
        self._row_frac = (np.arange(n * 2, dtype=np.float32) / (n * 2) - 0.5)[:, None]
        px_norm = (np.arange(n, dtype=np.float32) - half_c) / half_c
        self._nx, self._ny = np.meshgrid(px_norm, px_norm)
        self._r2 = self._nx ** 2 + self._ny ** 2

    def _render_instant(self, cam_x: float, cam_y: float, theta: float, px_per_cell: float,
                        pitch_deg: float, roll_deg: float, rs_vx: float, rs_vy: float,
                        lens_k1: float) -> np.ndarray:
        z_cam = self.focal_px / float(px_per_cell)
        cz, sz = np.cos(theta), np.sin(theta)
        cp, sp = np.cos(np.radians(pitch_deg)), np.sin(np.radians(pitch_deg))
        cr, sr = np.cos(np.radians(roll_deg)), np.sin(np.radians(roll_deg))
        R = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], np.float32) @ np.array(
            [[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]], np.float32
        )
        c_t = z_cam / float(R[2, 2])
        ox, oy = cam_x - c_t * float(R[0, 2]), cam_y - c_t * float(R[1, 2])

        # Radial barrel (k1 < 0) or pincushion (k1 > 0) lens distortion on normalized rays
        if lens_k1 != 0.0:
            dist = 1.0 + float(lens_k1) * self._ray_r2
            rx, ry = self._rx * dist, self._ry * dist
        else:
            rx, ry = self._rx, self._ry

        t = z_cam / (R[2, 0] * rx + R[2, 1] * ry + R[2, 2])
        gx = ox + t * (R[0, 0] * rx + R[0, 1] * ry + R[0, 2])
        gy = oy + t * (R[1, 0] * rx + R[1, 1] * ry + R[1, 2])
        if rs_vx != 0.0 or rs_vy != 0.0:
            gx, gy = gx + self._row_frac * rs_vx, gy + self._row_frac * rs_vy

        ix, iy = np.rint(gx).astype(np.int32), np.rint(gy).astype(np.int32)
        in_dot = (
            (ix >= 0) & (ix < len(self.sx)) & (iy >= 0) & (iy < len(self.sy))
            & (np.abs(gx - ix) <= self.half_duty) & (np.abs(gy - iy) <= self.half_duty)
        )
        bits = self.sx[np.clip(ix, 0, len(self.sx) - 1)] ^ self.sy[np.clip(iy, 0, len(self.sy) - 1)]
        hi = np.where(in_dot & (bits != 0), 255.0, 0.0).astype(np.float32)
        return hi.reshape(self.frame_size, 2, self.frame_size, 2).mean(axis=(1, 3))

    def render(self, cam_x: float, cam_y: float, theta: float = 0.0, px_per_cell: float = 3.2,
               pitch_deg: float = 0.0, roll_deg: float = 0.0, motion_blur_cells: float = 0.0,
               motion_angle_rad: float = 0.0, rolling_shutter_cells: float = 0.0,
               defocus_sigma: float = 0.0, vignette: float = 0.0, lighting_grad: float = 0.0,
               lighting_grad_angle: float = 0.0, lens_k1: float = 0.0,
               contrast_scale: float = 1.0, brightness_offset: float = 0.0,
               noise_std: float = 0.0, occlusion_radius: float = 0.0,
               blackout: bool = False, rng: np.random.Generator = None) -> np.ndarray:
        if blackout:
            img = np.full((self.frame_size, self.frame_size), 35.0 + brightness_offset, np.float32)
            if noise_std > 0.0:
                img += (rng if rng is not None else np.random.default_rng(0)).normal(0.0, max(noise_std, 4.0), img.shape).astype(np.float32)
            return np.clip(np.rint(img), 0, 255).astype(np.uint8)

        rs_vx = rolling_shutter_cells * float(np.cos(motion_angle_rad))
        rs_vy = rolling_shutter_cells * float(np.sin(motion_angle_rad))

        if motion_blur_cells > 0.05:
            n_taps = min(25, max(5, int(np.ceil(motion_blur_cells * 6))))
            vx, vy = motion_blur_cells * float(np.cos(motion_angle_rad)), motion_blur_cells * float(np.sin(motion_angle_rad))
            img = sum(
                self._render_instant(cam_x + a * vx, cam_y + a * vy, theta, px_per_cell,
                                     pitch_deg, roll_deg, rs_vx, rs_vy, lens_k1)
                for a in np.linspace(-0.5, 0.5, n_taps, dtype=np.float32)
            ) / float(n_taps)
        else:
            img = self._render_instant(cam_x, cam_y, theta, px_per_cell, pitch_deg, roll_deg,
                                       rs_vx, rs_vy, lens_k1)

        if defocus_sigma > 0.05:
            k = max(3, int(2 * np.ceil(2.5 * defocus_sigma) + 1))
            img = cv2.GaussianBlur(img, (k, k), defocus_sigma)
        if vignette > 0.0:
            img *= np.exp(-vignette * self._r2)
        if lighting_grad != 0.0:
            g_proj = np.cos(lighting_grad_angle) * self._nx + np.sin(lighting_grad_angle) * self._ny
            img *= np.clip(1.0 + lighting_grad * g_proj, 0.15, 2.0)
        if contrast_scale != 1.0 or brightness_offset != 0.0:
            img = img * float(contrast_scale) + float(brightness_offset)
        if occlusion_radius > 0.0:
            ocx, ocy = (0.25, -0.25) if rng is None else (float(rng.uniform(-0.6, 0.6)), float(rng.uniform(-0.6, 0.6)))
            mask = ((self._nx - ocx) ** 2 + (self._ny - ocy) ** 2) <= (occlusion_radius / (0.5 * self.frame_size)) ** 2
            img = np.where(mask, 110.0, img)
        if noise_std > 0.0:
            img = img + (rng if rng is not None else np.random.default_rng(0)).normal(0.0, noise_std, img.shape).astype(np.float32)
        return np.clip(np.rint(img), 0, 255).astype(np.uint8)
