#!/usr/bin/env python3
"""Interactive OpenCV simulator for CodeMapLocalization v2."""

import argparse
import math
import cv2
import numpy as np

from codemap2 import CM2_FIX_FULL, CM2_FIX_SINGLE_AXIS, CodeMapV2
from codemap2.renderer import CodeMapRenderer


class CodeMapV2Gui:
    def __init__(self, headless: bool = False):
        self.cm = CodeMapV2()
        self.renderer = CodeMapRenderer(*self.cm.get_axis_sequences())
        self.rng = np.random.default_rng(123)
        self.x, self.y, self.theta_deg, self.px_per_cell = 1200.0, 2400.0, 0.0, 3.2
        self.pitch_deg = self.roll_deg = self.motion_blur = self.defocus = self.vignette = self.noise = 0.0

        if not headless:
            win = "Pipeline v2"
            cv2.namedWindow(win, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL)
            cv2.resizeWindow(win, 3 * 256, 2 * 256 + 180)
            sliders = [
                ("Yaw (deg)", 0, 360, lambda v: setattr(self, "theta_deg", float(v))),
                ("Pitch (deg+30)", 30, 60, lambda v: setattr(self, "pitch_deg", float(v - 30))),
                ("Roll (deg+30)", 30, 60, lambda v: setattr(self, "roll_deg", float(v - 30))),
                ("Px/Cell x10", 32, 42, lambda v: setattr(self, "px_per_cell", max(2.2, v / 10.0))),
                ("MotionBlur x10", 0, 20, lambda v: setattr(self, "motion_blur", v / 10.0)),
                ("Defocus x10", 0, 20, lambda v: setattr(self, "defocus", v / 10.0)),
                ("Tunnel x10", 0, 20, lambda v: setattr(self, "vignette", v / 10.0)),
                ("Noise std", 0, 40, lambda v: setattr(self, "noise", float(v))),
            ]
            for label, init, hi, cb in sliders:
                cv2.createTrackbar(label, win, init, hi, cb)

    def step_frame(self):
        theta = math.radians(self.theta_deg)
        if theta >= math.pi:
            theta -= 2.0 * math.pi
        frame = self.renderer.render(
            self.x, self.y, theta=theta, px_per_cell=self.px_per_cell,
            pitch_deg=self.pitch_deg, roll_deg=self.roll_deg,
            motion_blur_cells=self.motion_blur, motion_angle_rad=theta,
            defocus_sigma=self.defocus, vignette=self.vignette, noise_std=self.noise, rng=self.rng,
        )
        status = self.cm.process(frame)
        vis = cv2.resize(cv2.cvtColor(self.cm.montage(), cv2.COLOR_GRAY2BGR),
                         (3 * 256, 2 * 256), interpolation=cv2.INTER_NEAREST)
        tag, color = {
            CM2_FIX_FULL: ("FULL", (0, 230, 0)),
            CM2_FIX_SINGLE_AXIS: ("1D-AXIS", (0, 200, 255)),
        }.get(status, ("NONE", (0, 80, 255)))
        p = self.cm.ctx.pose
        txt1 = f"GT: ({self.x:.2f}, {self.y:.2f}, {math.degrees(theta):.1f}deg)  EST: ({p.x:.2f}, {p.y:.2f}, {math.degrees(p.theta):.1f}deg)"
        txt2 = (f"Fix:{tag}  Err:({p.x - self.x:+.2f},{p.y - self.y:+.2f})cell  "
                f"R2:{self.cm.ctx.grid.rank1_r2:.2f}  SNR:{self.cm.ctx.lattice.snr1:.0f}/{self.cm.ctx.lattice.snr2:.0f}  "
                f"Res:{self.cm.ctx.lattice.phase_residual:.3f}")
        cv2.putText(vis, txt1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(vis, txt2, (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        return vis

    def run(self):
        print("Controls: WASD move, Q/E yaw, Space reset filter, ESC quit")
        while True:
            cv2.imshow("Pipeline v2", self.step_frame())
            key = cv2.waitKey(30) & 0xFF
            if key == 27: break
            elif key == ord("w"): self.y -= 0.5
            elif key == ord("s"): self.y += 0.5
            elif key == ord("a"): self.x -= 0.5
            elif key == ord("d"): self.x += 0.5
            elif key in (ord("q"), ord("e")):
                self.theta_deg = (self.theta_deg + (-3.0 if key == ord("q") else 3.0)) % 360.0
                cv2.setTrackbarPos("Yaw (deg)", "Pipeline v2", int(self.theta_deg))
            elif key == ord(" "):
                self.cm.reset()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="CodeMapLocalization v2 Interactive Simulator")
    p.add_argument("--snapshot", type=str, default=None, help="Save a headless diagnostic frame")
    args = p.parse_args()
    if args.snapshot:
        gui = CodeMapV2Gui(headless=True)
        gui.pitch_deg, gui.roll_deg, gui.vignette = 15.0, -10.0, 0.8
        vis = gui.step_frame()
        cv2.imwrite(args.snapshot, vis)
        print(f"Saved diagnostic snapshot to {args.snapshot} ({vis.shape[1]}x{vis.shape[0]})")
    else:
        CodeMapV2Gui().run()
