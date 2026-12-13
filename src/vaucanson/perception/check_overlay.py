"""How small an error can the arm overlay show? Sim against sim, so the right answer is known.

A camera looks at the arm from the side. The "photo" is the arm at its true joint angles. The overlay is drawn
from joint angles or a camera pose that are wrong by a known amount, and the overlap (IoU) is reported. Writes
the pictures to runs/overlay/.

    MUJOCO_GL=egl PYTHONPATH=src python -m vaucanson.perception.check_overlay

Pass: a perfect overlay scores IoU 1, and IoU falls steadily as each error grows.
"""

from __future__ import annotations

import json
import os

os.environ.setdefault("MUJOCO_GL", "egl")  # headless rendering; must be set before mujoco is imported

from pathlib import Path  # noqa: E402

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from vaucanson.perception.geometry import Pinhole  # noqa: E402
from vaucanson.perception.overlay import ArmView, draw, iou  # noqa: E402
from vaucanson.sim.model import ARM_JOINTS, REPO  # noqa: E402

OUT = REPO / "runs" / "overlay"
Q_TRUE = np.array([0.3, 0.2, 0.6, 0.0, 0.5, 0.0])  # rad: arm reaching forward over the board
JOINT_ERRORS_DEG = (0.5, 1.0, 2.0, 5.0)
CAMERA_ERRORS_MM = (5.0, 10.0, 20.0, 50.0)


def look_at(pos, target):
    back = np.asarray(pos, float) - np.asarray(target, float)
    back /= np.linalg.norm(back)
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    return np.asarray(pos, float), np.column_stack([right, np.cross(back, right), back])


def save(path: Path, rgb: np.ndarray) -> None:
    cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    cam = Pinhole(1280, 720, float(np.radians(51.5)))
    pos, R = look_at([0.75, -0.75, 0.55], [0.12, 0.0, 0.25])
    view = ArmView(cam)
    try:
        photo = view.image(Q_TRUE, pos, R)
        true_mask = view.mask(Q_TRUE, pos, R)
        coverage = float(true_mask.mean())
        report = {"image": [cam.width, cam.height], "arm_fraction_of_image": coverage, "joint": {}, "camera": {}}
        save(OUT / "aligned.png", draw(photo, true_mask))
        print(f"arm covers {coverage:.1%} of the image; perfect overlay IoU {iou(true_mask, true_mask):.3f}")

        ok = coverage > 0.02
        for j, name in enumerate(ARM_JOINTS[:3]):
            row = []
            for deg in JOINT_ERRORS_DEG:
                q = Q_TRUE.copy()
                q[j] += np.radians(deg)
                m = view.mask(q, pos, R)
                row.append(iou(true_mask, m))
                if deg == 2.0:
                    save(OUT / f"{name}_off_2deg.png", draw(photo, m, colour=(255, 80, 60)))
            report["joint"][name] = dict(zip(map(str, JOINT_ERRORS_DEG), row))
            ok &= all(a > b for a, b in zip([1.0] + row, row))
            print(f"  {name:15s} off by " + "  ".join(f"{d:g} deg: {v:.3f}" for d, v in zip(JOINT_ERRORS_DEG, row)))

        row = []
        for mm in CAMERA_ERRORS_MM:
            m = view.mask(Q_TRUE, pos + R[:, 0] * mm / 1000.0, R)  # camera slid sideways
            row.append(iou(true_mask, m))
            if mm == 20.0:
                save(OUT / "camera_off_20mm.png", draw(photo, m, colour=(255, 80, 60)))
        report["camera"]["sideways_mm"] = dict(zip(map(str, CAMERA_ERRORS_MM), row))
        ok &= all(a > b for a, b in zip([1.0] + row, row))
        print("  camera sideways  off by " + "  ".join(f"{d:g} mm: {v:.3f}" for d, v in zip(CAMERA_ERRORS_MM, row)))
    finally:
        view.close()

    report["pass"] = bool(ok)
    (OUT / "report.json").write_text(json.dumps(report, indent=2))
    print(f"\nWrote {OUT}/report.json and pictures\nOVERLAY {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
