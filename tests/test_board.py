"""Board-corner detector and camera pose from it, on a board drawn with numpy. No rendering; the rendered
check is `python -m vaucanson.perception.check_board_pose`."""

import numpy as np
import pytest

from vaucanson.perception.board import (
    N_LINES, SQUARE_TOP, all_corners, board_to_world, camera_pose, corner_points, detect_corners, world_to_board,
)
from vaucanson.perception.geometry import Pinhole, look_at, project, rays
from vaucanson.sim.chess import N_SQUARES, SQUARE, square_centre

CAM = Pinhole(640, 360, float(np.radians(51.5)))
POSE = look_at([0.20, -0.24, 0.22], [0.0, 0.01, 0.0])  # in the board frame: to one side, looking down at it
RIM = 0.006
DARK, LIGHT, RIM_GREY, TABLE = 80.0, 230.0, 55.0, 120.0
MID = (N_LINES + 1) // 2  # a corner near the middle of the grid


def draw_board(pos, R, cam=CAM, oversample=4):
    """Grey image of the board on a plain table from the camera at (pos, R) in the board frame. Each pixel is
    the mean of oversample^2 rays, so edges are anti-aliased and corners sit where the geometry says."""
    k = (np.arange(oversample) + 0.5) / oversample - 0.5
    u, v, du, dv = np.meshgrid(np.arange(cam.width), np.arange(cam.height), k, k, indexing="xy")
    uv = np.stack([(u + du).ravel(), (v + dv).ravel()], axis=1)
    d = rays(cam, R, uv)
    xy = (np.asarray(pos) + d * ((SQUARE_TOP - pos[2]) / d[:, 2])[:, None])[:, :2]
    half = N_SQUARES * SQUARE / 2
    cell = np.floor((xy + half) / SQUARE).astype(int)
    on_squares = (np.abs(xy) < half).all(axis=1)
    on_rim = (np.abs(xy) < half + RIM).all(axis=1) & ~on_squares
    grey = np.full(len(xy), TABLE)
    grey[on_rim] = RIM_GREY
    grey[on_squares] = np.where(cell[on_squares].sum(axis=1) % 2 == 0, DARK, LIGHT)  # a1 is dark
    return grey.reshape(cam.height, cam.width, oversample * oversample).mean(axis=2)


@pytest.fixture(scope="module")
def picture():
    return draw_board(*POSE)


def as_image(grey):
    return np.clip(np.rint(grey), 0, 255).astype(np.uint8)


def true_uv(grid, pose=POSE):
    return project(CAM, *pose, corner_points(grid))


def labels_match(corners, pose=POSE, tol=0.3):
    """Detected positions agree with the true projections of their labels, one way round or the other."""
    return any(np.abs(c.uv - true_uv(c.grid, pose)).max() < tol for c in (corners, corners.half_turned()))


def test_corner_points_match_the_env():
    grid, pts = all_corners()
    assert len(grid) == N_LINES ** 2
    # Corner (1, 1) is shared by a1, a2, b1 and b2: the mean of their centres.
    centres = [square_centre(f, r, [0.0, 0.0], 0.0) for f in (0, 1) for r in (0, 1)]
    assert pts[0, :2] == pytest.approx(np.mean(centres, axis=0))
    far = N_LINES  # the last line: rank along x, file along y
    assert corner_points([[far, 1]])[0, :2] == pytest.approx([(far - N_SQUARES / 2) * SQUARE, (1 - N_SQUARES / 2) * SQUARE])


def test_finds_every_corner_and_the_pose(picture):
    corners = detect_corners(as_image(picture))
    assert corners is not None and len(corners) == N_LINES ** 2
    assert labels_match(corners)
    pos, R, rms = camera_pose(CAM, corners, near=POSE[0] + [0.08, -0.05, 0.06])
    assert rms < 0.2
    assert pos == pytest.approx(POSE[0], abs=0.001) and R == pytest.approx(POSE[1], abs=0.003)


def test_rgb_and_grey_give_the_same_corners(picture):
    grey = as_image(picture)
    a, b = detect_corners(grey), detect_corners(np.stack([grey] * 3, axis=2))
    assert a.uv == pytest.approx(b.uv, abs=0.05) and (a.grid == b.grid).all()


def test_rough_position_settles_the_half_turn(picture):
    corners = detect_corners(as_image(picture))
    here, _, _ = camera_pose(CAM, corners, near=POSE[0])
    there, R_there, _ = camera_pose(CAM, corners, near=POSE[0] * [-1, -1, 1])
    assert here == pytest.approx(POSE[0], abs=0.001)
    assert there == pytest.approx(POSE[0] * [-1, -1, 1], abs=0.001)
    # The turned pose explains the same picture with the labels turned.
    assert project(CAM, there, R_there, corner_points(corners.half_turned().grid)) == pytest.approx(
        project(CAM, here, POSE[1], corner_points(corners.grid)), abs=0.5)


def test_quarter_turned_view_is_labelled_by_square_colour():
    """From the next side of the board the grid looks the same but the colours are swapped."""
    pose = look_at([0.24, 0.20, 0.22], [0.01, 0.0, 0.0])
    corners = detect_corners(as_image(draw_board(*pose)))
    assert corners is not None and labels_match(corners, pose)


def test_hidden_corners_are_left_out(picture):
    """A pawn-sized blob over the middle: fewer corners, same pose."""
    grey = picture.copy()
    cu, cv = true_uv([[MID, MID]])[0]
    vv, uu = np.mgrid[:CAM.height, :CAM.width]
    grey[(uu - cu - 6) ** 2 + (vv - cv + 4) ** 2 < 24 ** 2] = 40.0
    corners = detect_corners(as_image(grey))
    assert corners is not None and 12 <= len(corners) < N_LINES ** 2
    assert labels_match(corners)
    pos, _, _ = camera_pose(CAM, corners, near=POSE[0])
    assert pos == pytest.approx(POSE[0], abs=0.002)


def test_hard_shadow_across_the_board(picture):
    """A shadow edge running through the grid moves the apparent corners next to it. They are dropped."""
    vv, uu = np.mgrid[:CAM.height, :CAM.width]
    cu, cv = true_uv([[MID, MID]])[0]
    grey = np.where((uu - cu) * 0.8 + (vv - cv) * 0.6 > 2.0, picture * 0.55, picture)
    corners = detect_corners(as_image(grey))
    assert corners is not None and labels_match(corners, tol=0.6)
    pos, _, _ = camera_pose(CAM, corners, near=POSE[0])
    assert pos == pytest.approx(POSE[0], abs=0.003)


def test_no_answer_when_an_outer_line_is_hidden(picture):
    """With one whole edge line of the grid covered, where the grid starts is a guess. Say nothing."""
    grey = picture.copy()
    line = true_uv([[1, f] for f in range(1, N_LINES + 1)])
    vv, uu = np.mgrid[:CAM.height, :CAM.width]
    for cu, cv in line:
        grey[(uu - cu) ** 2 + (vv - cv) ** 2 < 11 ** 2] = TABLE
    assert detect_corners(as_image(grey)) is None


def test_no_answer_without_a_board():
    rng = np.random.default_rng(0)
    assert detect_corners(np.full((CAM.height, CAM.width), 120, np.uint8)) is None
    assert detect_corners(rng.integers(0, 255, (CAM.height, CAM.width), dtype=np.uint8)) is None


def test_no_pose_from_scrambled_labels(picture):
    """Corners whose labels fit no camera get no pose, not a wrong one."""
    corners = detect_corners(as_image(picture))
    scrambled = type(corners)(corners.uv, corners.grid[np.random.default_rng(1).permutation(len(corners))])
    assert camera_pose(CAM, scrambled) is None


def test_board_frame_round_trip():
    pos, R = POSE
    xy, yaw = np.array([0.214, -0.003]), 0.07
    pw, Rw = board_to_world(pos, R, xy, yaw)
    back = world_to_board(pw, Rw, xy, yaw)
    assert back[0] == pytest.approx(pos) and back[1] == pytest.approx(R)
    # A camera straight above the board centre stays above it wherever the board is.
    assert board_to_world([0, 0, 0.3], np.eye(3), xy, yaw)[0] == pytest.approx([*xy, 0.3])


def test_look_at_points_the_camera():
    pos, R = look_at([0.3, -0.2, 0.4], [0.1, 0.0, 0.0])
    assert project(CAM, pos, R, [[0.1, 0.0, 0.0]])[0] == pytest.approx(CAM.centre)
    assert R.T @ R == pytest.approx(np.eye(3)) and np.linalg.det(R) == pytest.approx(1.0)
    assert R[2, 1] > 0  # image up has a component along world up


def test_a_tiled_floor_is_not_the_board():
    """A checker pattern that carries on past six squares is some other lattice. (Found by the redteam run:
    the sim floor's tiles were taken for the board in small, distant pictures.)"""
    pos, R = POSE
    k = (np.arange(4) + 0.5) / 4 - 0.5
    u, v, du, dv = np.meshgrid(np.arange(CAM.width), np.arange(CAM.height), k, k, indexing="xy")
    d = rays(CAM, R, np.stack([(u + du).ravel(), (v + dv).ravel()], axis=1))
    xy = (pos + d * (-pos[2] / d[:, 2])[:, None])[:, :2]
    tiles = np.where(np.floor(xy / SQUARE).astype(int).sum(axis=1) % 2 == 0, 70.0, 150.0)
    floor = tiles.reshape(CAM.height, CAM.width, 16).mean(axis=2)
    assert detect_corners(as_image(floor)) is None


def test_no_pose_when_the_half_turn_cannot_be_settled():
    """From almost straight above, the two half-turn poses are a few centimetres apart: closer than a rough
    position can tell. With no rough position the caller has taken the labels as they are, so a pose comes back."""
    pose = look_at([0.03, -0.02, 0.36], [0.0, 0.0, 0.0])
    corners = detect_corners(as_image(draw_board(*pose)))
    assert corners is not None
    assert camera_pose(CAM, corners, near=pose[0]) is None
    assert camera_pose(CAM, corners, near=pose[0], near_error=0.01) is not None
    assert camera_pose(CAM, corners) is not None
