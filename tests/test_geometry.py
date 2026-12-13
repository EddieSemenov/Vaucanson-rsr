"""Camera geometry: round trips, agreement with OpenCV, and a camera pose recovered from board corners."""

import cv2
import numpy as np
import pytest

from vaucanson.control.kinematics import Kinematics
from vaucanson.perception.geometry import Pinhole, cv_to_world, in_image, project, rays, to_plane, world_to_cv
from vaucanson.sim.chess import BOARD_CENTRE, BOARD_THICKNESS, N_SQUARES, SQUARE

CAM = Pinhole(1280, 720, float(np.radians(51.5)))


def look_at(pos, target):
    """A camera pose (MuJoCo convention) at pos looking at target, image up as close to world z as possible."""
    back = np.asarray(pos, float) - np.asarray(target, float)
    back /= np.linalg.norm(back)
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    return np.asarray(pos, float), np.column_stack([right, np.cross(back, right), back])


def board_corners():
    """Inner corners of the board squares, on the board's top face, world frame at nominal board pose."""
    k = (np.arange(1, N_SQUARES) - N_SQUARES / 2) * SQUARE
    gx, gy = np.meshgrid(k, k, indexing="ij")
    return np.column_stack([gx.ravel() + BOARD_CENTRE[0], gy.ravel() + BOARD_CENTRE[1],
                            np.full(gx.size, BOARD_THICKNESS)])


POS, R = look_at([0.45, -0.30, 0.40], [*BOARD_CENTRE, 0.0])


def test_focal_length_and_centre():
    assert CAM.f == pytest.approx(360.0 / np.tan(np.radians(51.5) / 2))
    assert CAM.centre == (639.5, 359.5)


def test_centre_pixel_looks_along_minus_z():
    assert rays(CAM, R, [CAM.centre])[0] == pytest.approx(-R[:, 2])


def test_axes_point_right_and_up():
    centre = POS - R[:, 2]
    u0, v0 = project(CAM, POS, R, [centre])[0]
    assert project(CAM, POS, R, [centre + 0.1 * R[:, 0]])[0][0] > u0   # camera x is image right
    assert project(CAM, POS, R, [centre + 0.1 * R[:, 1]])[0][1] < v0   # camera y is image up (v decreases)


def test_project_then_to_plane_round_trip():
    pts = board_corners()
    uv = project(CAM, POS, R, pts)
    assert in_image(CAM, uv).all()
    assert to_plane(CAM, POS, R, uv, BOARD_THICKNESS) == pytest.approx(pts, abs=1e-9)


def test_behind_camera_is_nan():
    assert np.isnan(project(CAM, POS, R, [POS + R[:, 2]])).all()
    up = look_at([0.0, 0.0, 0.5], [0.3, 0.0, 1.0])
    assert np.isnan(to_plane(CAM, *up, [CAM.centre], 0.0)).all()


def test_matches_opencv_projection():
    pts = board_corners()
    R_cv, t_cv = world_to_cv(POS, R)
    uv_cv, _ = cv2.projectPoints(pts, cv2.Rodrigues(R_cv)[0], t_cv, CAM.K, None)
    assert project(CAM, POS, R, pts) == pytest.approx(uv_cv.reshape(-1, 2), abs=1e-6)


def test_cv_round_trip():
    pos, rot = cv_to_world(*world_to_cv(POS, R))
    assert pos == pytest.approx(POS) and rot == pytest.approx(R)


def test_camera_pose_from_board_corners():
    """What an external camera will do: see the board, solve where it is. Exact pixels, so exact pose."""
    pts = board_corners()
    uv = project(CAM, POS, R, pts)
    ok, rvec, tvec = cv2.solvePnP(pts, uv, CAM.K, None)
    assert ok
    pos, rot = cv_to_world(cv2.Rodrigues(rvec)[0], tvec)
    assert pos == pytest.approx(POS, abs=1e-6) and rot == pytest.approx(R, abs=1e-6)


def test_half_pixel_noise_gives_millimetres():
    """Corner detection is good to a fraction of a pixel; check what that costs in camera position."""
    rng = np.random.default_rng(0)
    pts = board_corners()
    errs = []
    for _ in range(50):
        uv = project(CAM, POS, R, pts) + rng.normal(0.0, 0.25, (len(pts), 2))
        _, rvec, tvec = cv2.solvePnP(pts, uv, CAM.K, None)
        errs.append(np.linalg.norm(cv_to_world(cv2.Rodrigues(rvec)[0], tvec)[0] - POS))
    print(f"camera position error at 0.25 px noise: median {1e3 * np.median(errs):.2f} mm, "
          f"worst {1e3 * np.max(errs):.2f} mm")
    assert np.median(errs) < 0.005


def test_gripper_camera_from_kinematics():
    """The gripper camera pose from joint angles plugs straight in: a point on its axis lands on the centre."""
    kin = Kinematics()
    cam = Pinhole.from_mujoco(kin.model, kin.cam, 1280, 720)
    assert cam.fovy == pytest.approx(np.radians(51.5), abs=1e-6)
    pos, rot = kin.camera(np.zeros(6))
    assert project(cam, pos, rot, [pos - 0.2 * rot[:, 2]])[0] == pytest.approx(cam.centre)
