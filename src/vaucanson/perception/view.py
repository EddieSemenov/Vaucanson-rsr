"""The chess scene seen from a camera that is not on the arm.

The env only renders the gripper camera. `SceneView` builds the same scene (arm, board, pawns, optional desk)
with one extra camera that can be put anywhere, and copies an env's state into it, so an external camera's
picture of any episode can be rendered without touching the env.

Rendering needs a GL backend (MUJOCO_GL=egl when headless).
"""

from __future__ import annotations

import mujoco
import numpy as np

from vaucanson.perception.geometry import Pinhole
from vaucanson.sim.chess import ChessEnv, build_spec

VIEW_CAMERA = "external_view"


class SceneView:
    def __init__(self, cam: Pinhole, *, scene=None, base_pose=None, piece: str = "pawn"):
        """scene, base_pose and piece as for ChessEnv; they must match the envs this view will draw."""
        self.cam = cam
        spec = build_spec(scene, base_pose, piece)
        spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, cam.width)
        spec.visual.global_.offheight = max(spec.visual.global_.offheight, cam.height)
        body = spec.worldbody.add_body(name=VIEW_CAMERA, mocap=True)
        body.add_camera(name=VIEW_CAMERA, fovy=float(np.degrees(cam.fovy)))  # MuJoCo wants degrees here
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self._cam_mocap = int(self.model.body_mocapid[self.model.body(VIEW_CAMERA).id])
        self._board_mocap = int(self.model.body_mocapid[self.model.body("board").id])
        self._renderer = mujoco.Renderer(self.model, height=cam.height, width=cam.width)
        self._vopt = mujoco.MjvOption()
        self._vopt.sitegroup[:] = 0  # hide the TCP marker, as the env does

    def close(self) -> None:
        self._renderer.close()

    def image(self, env: ChessEnv, pos: np.ndarray, R: np.ndarray) -> np.ndarray:
        """HxWx3 uint8 RGB picture of the env's current state from the camera at (pos, R), world frame."""
        d = self.data
        if self.model.nq != env.model.nq:
            raise ValueError("the view's model does not match the env's")
        d.qpos[:] = env.data.qpos
        d.mocap_pos[self._board_mocap] = env.data.mocap_pos[env.board_mocap]
        d.mocap_quat[self._board_mocap] = env.data.mocap_quat[env.board_mocap]
        d.mocap_pos[self._cam_mocap] = pos
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.asarray(R, dtype=np.float64).reshape(9))
        d.mocap_quat[self._cam_mocap] = quat
        mujoco.mj_forward(self.model, d)
        self._renderer.update_scene(d, camera=VIEW_CAMERA, scene_option=self._vopt)
        return self._renderer.render().copy()
