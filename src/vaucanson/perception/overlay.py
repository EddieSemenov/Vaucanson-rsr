"""Draw the simulated arm over a camera image, and score how well the two line up.

Given a camera pose and the joint angles the arm reports, render where the model says the arm is and lay its
outline over the picture. If the outline sits on the real arm, the camera pose, base pose and joint zeros agree
with the model; where it does not, the picture shows which link is out. The same overlap, as a number (IoU),
is what a camera or joint-offset fit would maximise.

The idea of checking and fitting a camera against the rendered robot outline is from the DAVE team's Reality
Check write-up (termvato/DAVE, no licence: idea only, nothing copied).

Rendering needs a GL backend (MUJOCO_GL=egl when headless). The mask helpers at the bottom do not.
"""

from __future__ import annotations

import cv2
import mujoco
import numpy as np

from vaucanson.perception.geometry import Pinhole
from vaucanson.sim.model import ARM_JOINTS, load_spec

VIEW_CAMERA = "overlay_view"
_FLIP_Y = np.diag([1.0, -1.0, -1.0])


class ArmView:
    """The robot model seen from any camera pose. Robot only: no board, pieces or scene."""

    def __init__(self, cam: Pinhole):
        self.cam = cam
        spec = load_spec()
        spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, cam.width)
        spec.visual.global_.offheight = max(spec.visual.global_.offheight, cam.height)
        body = spec.worldbody.add_body(name=VIEW_CAMERA, mocap=True)
        body.add_camera(name=VIEW_CAMERA, fovy=float(np.degrees(cam.fovy)))  # MuJoCo wants degrees here
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.qadr = np.array([self.model.jnt_qposadr[self.model.joint(j).id] for j in ARM_JOINTS])
        self._mocap = self.model.body_mocapid[self.model.body(VIEW_CAMERA).id]
        self._renderer = mujoco.Renderer(self.model, height=cam.height, width=cam.width)
        # A geom belongs to the arm if its body hangs off the robot's root body, not the world.
        self._arm_geom = self.model.geom_bodyid != 0

    def close(self) -> None:
        self._renderer.close()

    def _place(self, q: np.ndarray, pos: np.ndarray, R: np.ndarray) -> None:
        self.data.qpos[:] = 0.0
        self.data.qpos[self.qadr] = q
        self.data.mocap_pos[self._mocap] = pos
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.asarray(R, dtype=np.float64).reshape(9))
        self.data.mocap_quat[self._mocap] = quat
        mujoco.mj_forward(self.model, self.data)

    def image(self, q: np.ndarray, pos: np.ndarray, R: np.ndarray) -> np.ndarray:
        """HxWx3 uint8 RGB render of the arm at joint angles q from the camera at (pos, R)."""
        self._place(q, pos, R)
        self._renderer.disable_segmentation_rendering()
        self._renderer.update_scene(self.data, camera=VIEW_CAMERA)
        return self._renderer.render().copy()

    def mask(self, q: np.ndarray, pos: np.ndarray, R: np.ndarray) -> np.ndarray:
        """HxW bool: pixels covered by the arm (base included) at joint angles q."""
        self._place(q, pos, R)
        self._renderer.enable_segmentation_rendering()
        self._renderer.update_scene(self.data, camera=VIEW_CAMERA)
        seg = self._renderer.render()
        self._renderer.disable_segmentation_rendering()
        ids, types = seg[..., 0], seg[..., 1]
        is_geom = types == int(mujoco.mjtObj.mjOBJ_GEOM)
        out = np.zeros(ids.shape, dtype=bool)
        out[is_geom] = self._arm_geom[ids[is_geom]]
        return out


def outline(mask: np.ndarray, thickness: int = 2) -> np.ndarray:
    """HxW bool: the edge of a mask, `thickness` pixels wide."""
    k = np.ones((2 * thickness + 1, 2 * thickness + 1), np.uint8)
    return cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_GRADIENT, k).astype(bool)


def draw(image: np.ndarray, mask: np.ndarray, colour=(0, 255, 120), fill: float = 0.25, thickness: int = 2) -> np.ndarray:
    """A copy of the RGB image with the mask tinted and its outline drawn solid."""
    out = image.astype(np.float32)
    c = np.asarray(colour, dtype=np.float32)
    out[mask] = (1.0 - fill) * out[mask] + fill * c
    out[outline(mask, thickness)] = c
    return out.round().astype(np.uint8)


def iou(a: np.ndarray, b: np.ndarray) -> float:
    """Overlap of two masks, 0 to 1. 1.0 if both are empty."""
    union = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum() / union) if union else 1.0
