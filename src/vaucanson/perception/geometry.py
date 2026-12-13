"""Pinhole camera geometry: pixels to rays, rays to a plane, world points to pixels.

Ported from Eddie's Reality Check policy (cre-a-team-policy/policy/perception.py: `ray`, `to_plane`, `project`),
rewritten for any image size and with the OpenCV conversions added. The rest of that file is specific to that
event's parts and fixture and is not ported.

Conventions
- A camera pose is (pos, R) in the world frame as MuJoCo and `Kinematics.camera` give it: the columns of R are
  the camera's axes, x right, y up, and it looks along -z.
- OpenCV uses x right, y down, z forward. `world_to_cv` and `cv_to_world` convert between the two; nothing
  else in this file uses the OpenCV frame.
- Pixel coordinates (u, v) are OpenCV's: u right, v down, and integer values are pixel centres. The image
  spans u in [-0.5, width - 0.5], so the principal point is ((width - 1) / 2, (height - 1) / 2).
- No lens distortion. Metres and radians.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

_FLIP = np.diag([1.0, -1.0, -1.0])  # MuJoCo camera axes <-> OpenCV camera axes


@dataclass(frozen=True)
class Pinhole:
    """An ideal camera: image size in pixels and vertical field of view in radians."""

    width: int
    height: int
    fovy: float

    @classmethod
    def from_mujoco(cls, model, cam_id: int, width: int, height: int) -> "Pinhole":
        """MuJoCo stores fovy in degrees; this is the one place it is converted."""
        return cls(width, height, float(np.radians(model.cam_fovy[cam_id])))

    @property
    def f(self) -> float:
        """Focal length in pixels (square pixels, so the same in u and v)."""
        return (self.height / 2.0) / np.tan(self.fovy / 2.0)

    @property
    def centre(self) -> tuple[float, float]:
        return (self.width - 1) / 2.0, (self.height - 1) / 2.0

    @property
    def K(self) -> np.ndarray:
        """3x3 intrinsic matrix in the form OpenCV expects."""
        cu, cv = self.centre
        return np.array([[self.f, 0.0, cu], [0.0, self.f, cv], [0.0, 0.0, 1.0]])


def rays(cam: Pinhole, R: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """Unit direction in the world frame of the ray through each pixel. uv is (N, 2); returns (N, 3)."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    cu, cv = cam.centre
    d_cam = np.stack([(uv[:, 0] - cu) / cam.f, -(uv[:, 1] - cv) / cam.f, -np.ones(len(uv))], axis=1)
    d = d_cam @ np.asarray(R).T
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def to_plane(cam: Pinhole, pos: np.ndarray, R: np.ndarray, uv: np.ndarray, z: float) -> np.ndarray:
    """World points where the rays through pixels uv meet the horizontal plane at height z. (N, 3).

    Rows are NaN for rays that are parallel to the plane or meet it behind the camera.
    """
    d = rays(cam, R, uv)
    pos = np.asarray(pos, dtype=np.float64)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (z - pos[2]) / d[:, 2]
    t = np.where(np.isfinite(t) & (t > 0), t, np.nan)
    return pos + d * t[:, None]


def project(cam: Pinhole, pos: np.ndarray, R: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Pixel coordinates of world points. (N, 2); rows are NaN for points behind the camera."""
    pc = (np.asarray(pts, dtype=np.float64).reshape(-1, 3) - np.asarray(pos)) @ np.asarray(R)
    depth = -pc[:, 2]
    depth = np.where(depth > 1e-9, depth, np.nan)
    cu, cv = cam.centre
    return np.stack([cu + cam.f * pc[:, 0] / depth, cv - cam.f * pc[:, 1] / depth], axis=1)


def in_image(cam: Pinhole, uv: np.ndarray) -> np.ndarray:
    """True for pixels that fall inside the image."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    return (uv[:, 0] >= -0.5) & (uv[:, 0] <= cam.width - 0.5) & (uv[:, 1] >= -0.5) & (uv[:, 1] <= cam.height - 0.5)


def world_to_cv(pos: np.ndarray, R: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Camera pose as OpenCV extrinsics (R_cv, t_cv): a world point p is at R_cv @ p + t_cv in the camera."""
    R_cv = _FLIP @ np.asarray(R).T
    return R_cv, -R_cv @ np.asarray(pos, dtype=np.float64)


def cv_to_world(R_cv: np.ndarray, t_cv: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Inverse of `world_to_cv`: OpenCV extrinsics (as solvePnP returns, after Rodrigues) to (pos, R)."""
    R_cv = np.asarray(R_cv, dtype=np.float64)
    return -R_cv.T @ np.asarray(t_cv, dtype=np.float64).reshape(3), R_cv.T @ _FLIP


def look_at(pos: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """A camera pose (pos, R) at pos looking at target, with image up as close to world z as it can be.

    Not defined for a camera looking straight down or up.
    """
    pos = np.asarray(pos, dtype=np.float64)
    back = pos - np.asarray(target, dtype=np.float64)
    back /= np.linalg.norm(back)
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    return pos, np.column_stack([right, np.cross(back, right), back])
