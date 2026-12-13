"""Find the board's grid corners in a camera image, and the camera's pose from them.

The board is its own calibration target (PLAN.md, 2026-12-13): the 49 points where four squares meet are found
in the image, matched to their places on the board, and the camera pose follows from OpenCV's solvePnP. No
printed markers.

Board frame: origin at the board's centre on the table, x along the ranks (rank 1 to rank 8), y along the
files (a to h), z up. This is the frame of the board body in sim/chess.py. The inner corner (r, f), r and f in
1..7, is where ranks r and r+1 meet files f and f+1 (counting from 1), on the top face of the squares.

The detector does not need every corner: pawns and the arm hide some. It does need at least one visible corner
on each of the four outer lines of the 7x7 grid, or it cannot tell where the grid starts, and reports nothing.

The half-turn: a board turned 180 degrees looks the same, so the image alone gives two camera poses, one on
each side of the board. `camera_pose` takes a rough idea of where the camera is and returns the nearer one.

What it takes on trust, and gets wrong without warning if it is not so:
- a1 is a dark square (the quarter turn is read from the square colours);
- the image is not mirrored (some webcams mirror; the grid of a mirrored board is still a valid grid);
- the camera's field of view is the one given, with no lens distortion.

Pixel conventions are those of perception/geometry.py. Metres and radians.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from vaucanson.perception.geometry import Pinhole, cv_to_world, project
from vaucanson.sim.chess import BOARD_THICKNESS, N_SQUARES, SQUARE

N_LINES = N_SQUARES - 1                 # inner grid lines each way: 7
SQUARE_TOP = BOARD_THICKNESS + 0.0004   # top face of the square geoms above the board frame's origin

# Detector settings. Pixels unless noted.
BLUR_SIGMA = 2.0        # smoothing before the corner measure
PEAK_RADIUS = 6         # two corners are never closer than this
MAX_CANDIDATES = 150
REFINE_HALF_WINDOW = 5  # cornerSubPix search window half-size
CONE_COS = float(np.cos(np.radians(20.0)))  # a neighbour lies within this angle of a corner's edge direction
LATTICE_TOL = 0.15      # fraction of a square: how far from a grid point a candidate may be and still belong
MAX_SEEDS = 60
QUARTER_RADIUS = 5.0    # how far from a candidate its four quarters are sampled
CROSSING_OFFSET = 0.2   # fraction of a square: where the four squares around a corner are sampled
CROSSING_MARGIN = 15.0  # grey levels (0..255) by which the brighter pair must clear the darker pair
MIN_CORNERS = 8
OUTLIER_SIGMAS = 3.0    # a corner this many robust standard deviations off the common fit is dropped
MAX_REPROJECTION_RMS = 1.0  # px; a pose that fits the corners worse than this is not reported
OUTLIER_FLOOR = 0.4     # px; never drop a corner that is closer to the fit than this


def corner_points(grid: np.ndarray) -> np.ndarray:
    """Board-frame positions (N, 3) of inner corners given as (r, f) pairs, each 1..5."""
    g = np.asarray(grid, dtype=np.float64).reshape(-1, 2)
    return np.column_stack([(g - N_SQUARES / 2) * SQUARE, np.full(len(g), SQUARE_TOP)])


def all_corners() -> tuple[np.ndarray, np.ndarray]:
    """Every inner corner: grid labels (N, 2) and board-frame positions (N, 3), N = 49."""
    k = np.arange(1, N_SQUARES)
    grid = np.stack(np.meshgrid(k, k, indexing="ij"), axis=-1).reshape(-1, 2)
    return grid, corner_points(grid)


def board_to_world(pos: np.ndarray, R: np.ndarray, board_xy: np.ndarray, board_yaw: float) -> tuple[np.ndarray, np.ndarray]:
    """A pose given in the board frame, in the world frame, for a board at board_xy turned by board_yaw."""
    c, s = np.cos(board_yaw), np.sin(board_yaw)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ np.asarray(pos, dtype=np.float64) + np.array([board_xy[0], board_xy[1], 0.0]), Rz @ np.asarray(R)


def world_to_board(pos: np.ndarray, R: np.ndarray, board_xy: np.ndarray, board_yaw: float) -> tuple[np.ndarray, np.ndarray]:
    """Inverse of `board_to_world`."""
    c, s = np.cos(board_yaw), np.sin(board_yaw)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return Rz.T @ (np.asarray(pos, dtype=np.float64) - np.array([board_xy[0], board_xy[1], 0.0])), Rz.T @ np.asarray(R)


@dataclass(frozen=True)
class Corners:
    """Grid corners found in one image. `grid` is right up to the half-turn (see the module docstring)."""

    uv: np.ndarray    # (N, 2) pixel positions, sub-pixel
    grid: np.ndarray  # (N, 2) integer (r, f) labels, each 1..5

    def __len__(self) -> int:
        return len(self.uv)

    def half_turned(self) -> "Corners":
        """The same corners labelled as if the board were turned 180 degrees."""
        return Corners(self.uv, N_SQUARES - self.grid)


def _gray(image: np.ndarray) -> np.ndarray:
    image = np.asarray(image)
    return cv2.cvtColor(image, cv2.COLOR_RGB2GRAY) if image.ndim == 3 else image


def _candidates(gray: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Points where four squares might meet, strongest first, with the two edge directions through each.

    The measure is minus the determinant of the smoothed image's second derivatives: large where the image is
    a saddle (bright, dark, bright, dark around a point), near zero on edges and flat areas.
    Returns uv (N, 2) and unit directions (N, 2, 2).
    """
    g = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), BLUR_SIGMA)
    xx = cv2.Sobel(g, cv2.CV_32F, 2, 0, ksize=3)
    yy = cv2.Sobel(g, cv2.CV_32F, 0, 2, ksize=3)
    xy = cv2.Sobel(g, cv2.CV_32F, 1, 1, ksize=3)
    resp = xy * xy - xx * yy
    k = 2 * PEAK_RADIUS + 1
    peak = (resp == cv2.dilate(resp, np.ones((k, k), np.uint8))) & (resp > 0)
    b = REFINE_HALF_WINDOW + 1
    peak[:b], peak[-b:], peak[:, :b], peak[:, -b:] = False, False, False, False
    v, u = np.nonzero(peak)
    if len(u) == 0:
        return np.zeros((0, 2)), np.zeros((0, 2, 2))
    strength = resp[v, u]
    order = np.argsort(-strength)[:MAX_CANDIDATES]
    # Keep what is comparable to the strong ones; the tenth strongest is a grid corner in any usable view.
    ref = strength[order[min(9, len(order) - 1)]]
    order = order[strength[order] >= 0.1 * ref]
    u, v = u[order], v[order]

    # Edge directions: where the second derivative along the direction is zero.
    a, bb, c = (xx[v, u] - yy[v, u]) / 2, xy[v, u], (xx[v, u] + yy[v, u]) / 2
    phi, swing = np.arctan2(bb, a), np.arccos(np.clip(-c / np.hypot(a, bb), -1.0, 1.0))
    th = np.stack([(phi + swing) / 2, (phi - swing) / 2], axis=1)
    dirs = np.stack([np.cos(th), np.sin(th)], axis=-1)

    # Four squares meet here only if the two quarters on one diagonal are both brighter than the two on the
    # other. A shadow's edge crossing a square's edge is also a saddle, but fails this.
    soft = cv2.GaussianBlur(gray, (0, 0), 1.0).astype(np.float64)
    diag = np.stack([dirs[:, 0] + dirs[:, 1], -dirs[:, 0] - dirs[:, 1], dirs[:, 0] - dirs[:, 1], dirs[:, 1] - dirs[:, 0]], 1)
    diag *= QUARTER_RADIUS / np.maximum(np.linalg.norm(diag, axis=2, keepdims=True), 1e-9)
    px = np.rint(np.stack([u, v], axis=1)[:, None, :] + diag).astype(int)
    q = soft[np.clip(px[..., 1], 0, gray.shape[0] - 1), np.clip(px[..., 0], 0, gray.shape[1] - 1)]
    keep = _alternates(q)
    u, v, dirs = u[keep], v[keep], dirs[keep]
    if len(u) == 0:
        return np.zeros((0, 2)), np.zeros((0, 2, 2))

    uv = np.stack([u, v], axis=1).astype(np.float32).reshape(-1, 1, 2)
    w = (REFINE_HALF_WINDOW, REFINE_HALF_WINDOW)
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01)
    uv = cv2.cornerSubPix(np.ascontiguousarray(gray, dtype=np.uint8), uv, w, (-1, -1), crit).reshape(-1, 2)
    return uv.astype(np.float64), dirs


def _alternates(q: np.ndarray) -> np.ndarray:
    """q is (N, 4) grey levels around N points: two on one diagonal, then two on the other. True where one
    pair is brighter than the other by a clear margin."""
    one, other = q[:, :2], q[:, 2:]
    return (one.min(axis=1) - other.max(axis=1) > CROSSING_MARGIN) | (other.min(axis=1) - one.max(axis=1) > CROSSING_MARGIN)


def _neighbour(uv: np.ndarray, i: int, d: np.ndarray) -> int | None:
    """The nearest candidate from point i within a narrow cone around direction d."""
    rel = uv - uv[i]
    dist = np.linalg.norm(rel, axis=1)
    dist[i] = np.inf
    ok = (rel @ d) >= CONE_COS * dist
    if not ok.any():
        return None
    return int(np.argmin(np.where(ok, dist, np.inf)))


def _apply(H: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return cv2.perspectiveTransform(np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2), H).reshape(-1, 2)


def _grow(uv: np.ndarray, idx: list[int]) -> tuple[np.ndarray, np.ndarray] | None:
    """Starting from one grid cell (candidates idx at lattice (0,0), (1,0), (1,1), (0,1)), collect every
    candidate that sits on the same lattice. Returns candidate indices and their integer lattice coordinates."""
    members = np.array(idx)
    coords = np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
    for _ in range(2 * N_SQUARES):
        H, _ = cv2.findHomography(uv[members], coords.astype(np.float64), 0)
        if H is None:
            return None
        lat = _apply(H, uv)
        near = np.rint(lat)
        lo, hi = coords.min(axis=0) - 1, coords.max(axis=0) + 1  # reach one line beyond what is held so far
        ok = (np.abs(lat - near) < LATTICE_TOL).all(axis=1) & (near >= lo).all(axis=1) & (near <= hi).all(axis=1)
        # One candidate per lattice point: the closest.
        best: dict[tuple[int, int], tuple[float, int]] = {}
        for k in np.nonzero(ok)[0]:
            key, err = (int(near[k, 0]), int(near[k, 1])), float(np.abs(lat[k] - near[k]).max())
            if key not in best or err < best[key][0]:
                best[key] = (err, int(k))
        if len(best) < 4:
            return None
        new_members = np.array([k for _, k in best.values()])
        new_coords = np.array(list(best.keys()))
        same = len(new_members) == len(members) and set(new_members) == set(members)
        members, coords = new_members, new_coords
        if same:
            break
    return members, coords


def _lattice(uv: np.ndarray, dirs: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    """The largest set of candidates that form one square lattice, by trying grid cells at several seeds."""
    best = None
    for i in range(min(len(uv), MAX_SEEDS)):
        for s1 in (1.0, -1.0):
            for s2 in (1.0, -1.0):
                a = _neighbour(uv, i, s1 * dirs[i, 0])
                b = _neighbour(uv, i, s2 * dirs[i, 1])
                if a is None or b is None or a == b:
                    continue
                want = uv[a] + uv[b] - uv[i]
                dist = np.linalg.norm(uv - want, axis=1)
                c = int(np.argmin(dist))
                step = min(np.linalg.norm(uv[a] - uv[i]), np.linalg.norm(uv[b] - uv[i]))
                if c in (i, a, b) or dist[c] > 0.35 * step:
                    continue
                found = _grow(uv, [i, a, c, b])
                if found is not None and (best is None or len(found[0]) > len(best[0])):
                    best = found
        if best is not None and len(best[0]) >= N_LINES * N_LINES:
            break
    return best


def _consistent(coords: np.ndarray, uv: np.ndarray) -> np.ndarray:
    """True for the points that agree with a homography fitted to the others."""
    src = coords.astype(np.float64)
    H, _ = cv2.findHomography(src, uv, cv2.LMEDS)
    keep = np.ones(len(uv), dtype=bool)
    for _ in range(5):
        if H is None:
            break
        res = np.linalg.norm(_apply(H, src) - uv, axis=1)
        limit = max(OUTLIER_FLOOR, OUTLIER_SIGMAS * 1.4826 * float(np.median(res[keep])))
        new = res < limit
        if new.sum() < MIN_CORNERS or (new == keep).all():
            break
        keep = new
        H, _ = cv2.findHomography(src[keep], uv[keep], 0)
    return keep


def detect_corners(image: np.ndarray) -> Corners | None:
    """Grid corners in an RGB or grey uint8 image, or None if the board's grid cannot be placed."""
    gray = _gray(image)
    uv, dirs = _candidates(gray)
    if len(uv) < MIN_CORNERS:
        return None
    found = _lattice(uv, dirs)
    if found is None:
        return None
    members, coords = found
    uv = uv[members]

    # Keep only points where four squares really meet: the two squares on one diagonal are both brighter than
    # the two on the other. This drops the weak corners that turn up along the board's outer edge, where two
    # of the four samples fall on the dark rim, and anything half hidden.
    H, _ = cv2.findHomography(coords.astype(np.float64), uv, 0)
    soft = cv2.GaussianBlur(gray, (0, 0), 1.0).astype(np.float64)
    quad = np.array([[-1, -1], [1, 1], [-1, 1], [1, -1]]) * CROSSING_OFFSET
    px = np.rint(_apply(H, (coords[:, None, :] + quad[None]).reshape(-1, 2))).astype(int)
    px[:, 0] = np.clip(px[:, 0], 0, gray.shape[1] - 1)
    px[:, 1] = np.clip(px[:, 1], 0, gray.shape[0] - 1)
    q = soft[px[:, 1], px[:, 0]].reshape(-1, 4)
    crossing = _alternates(q)
    uv, coords = uv[crossing], coords[crossing]
    if len(uv) < MIN_CORNERS:
        return None

    # The board's grid (7x7 lines) within the lattice: the window that holds the most points (a weak corner on the board's
    # outer edge sometimes survives, one line out). If a whole outer line of the grid is hidden, the window
    # cannot be placed and nothing is reported.
    for axis in (0, 1):
        vals = coords[:, axis]
        starts = range(vals.min(), max(vals.max() - N_LINES + 1, vals.min()) + 1)
        start = max(starts, key=lambda s: int(((vals >= s) & (vals < s + N_LINES)).sum()))
        keep = (vals >= start) & (vals < start + N_LINES)
        uv, coords = uv[keep], coords[keep]
        coords[:, axis] -= start
    if len(uv) < MIN_CORNERS or (coords.max(axis=0) - coords.min(axis=0) != N_LINES - 1).any():
        return None
    coords = coords - coords.min(axis=0)  # 0..4 each way

    # The grid is flat and rigid, so one homography carries all of it into the image. A corner that a shadow
    # edge or a pawn has pulled off its place disagrees with the rest and is dropped.
    keep = _consistent(coords, uv)
    uv, coords = uv[keep], coords[keep]
    if len(uv) < MIN_CORNERS or (coords.max(axis=0) - coords.min(axis=0) != N_LINES - 1).any():
        return None

    # Seen from above, x to y is a left turn; in an image with v down that is a negative cross product.
    H, _ = cv2.findHomography(coords.astype(np.float64), uv, 0)
    mid = np.full(2, (N_LINES - 1) / 2)
    o, ex, ey = _apply(H, [mid, mid + [0.5, 0], mid + [0, 0.5]])
    (ax, ay), (bx, by) = ex - o, ey - o
    if ax * by - ay * bx > 0:
        coords = coords[:, ::-1].copy()
        H, _ = cv2.findHomography(coords.astype(np.float64), uv, 0)

    # Square colours settle the quarter turn: the square between lines i, i+1 and j, j+1 is dark when i + j
    # is even (a1 is dark). Medians, so a few squares hidden by pawns or the arm do not matter.
    cells = np.stack(np.meshgrid(np.arange(-1, N_LINES), np.arange(-1, N_LINES), indexing="ij"), -1).reshape(-1, 2)
    px = np.rint(_apply(H, cells + 0.5)).astype(int)
    inside = (px[:, 0] >= 0) & (px[:, 0] < gray.shape[1]) & (px[:, 1] >= 0) & (px[:, 1] < gray.shape[0])
    level = cv2.GaussianBlur(gray, (0, 0), BLUR_SIGMA)[px[inside, 1], px[inside, 0]].astype(np.float64)
    even = cells[inside].sum(axis=1) % 2 == 0
    if even.all() or not even.any():
        return None
    gap = float(np.median(level[even]) - np.median(level[~even]))
    if abs(gap) < CROSSING_MARGIN:
        return None  # the two colours cannot be told apart, so neither can the quarter turn

    # The board is six squares each way and then stops. If the squares one further out carry on the same
    # pattern, this is a larger lattice (a tiled floor, a tablecloth), not the board.
    ring = np.array([(i, j) for i in range(-2, N_LINES + 1) for j in range(-2, N_LINES + 1)
                     if i in (-2, N_LINES) or j in (-2, N_LINES)])
    rpx = np.rint(_apply(H, ring + 0.5)).astype(int)
    rin = (rpx[:, 0] >= 0) & (rpx[:, 0] < gray.shape[1]) & (rpx[:, 1] >= 0) & (rpx[:, 1] < gray.shape[0])
    rlevel = cv2.GaussianBlur(gray, (0, 0), BLUR_SIGMA)[rpx[rin, 1], rpx[rin, 0]].astype(np.float64)
    reven = ring[rin].sum(axis=1) % 2 == 0
    if reven.sum() >= 4 and (~reven).sum() >= 4:
        beyond = float(np.median(rlevel[reven]) - np.median(rlevel[~reven]))
        if beyond * gap > 0 and abs(beyond) > 0.5 * abs(gap):
            return None
    if gap > 0:
        coords = np.stack([coords[:, 1], N_LINES - 1 - coords[:, 0]], axis=1)  # quarter turn

    order = np.lexsort((coords[:, 1], coords[:, 0]))
    return Corners(uv[order], coords[order] + 1)


def _pnp(cam: Pinhole, corners: Corners) -> tuple[np.ndarray, np.ndarray, float] | None:
    """Best camera pose for the corners as labelled: (pos, R) in the board frame and reprojection rms [px].

    A flat target has two poses that fit almost equally well when seen from far away, and a solver started
    near the wrong one stays there. Several starts are refined and the best fit above the board is kept.
    """
    obj = corner_points(corners.grid)
    img = np.ascontiguousarray(corners.uv, dtype=np.float64)
    starts = []
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, cam.K, None, flags=cv2.SOLVEPNP_IPPE)
    starts += list(zip(rvecs, tvecs)) if n else []
    ok, rvec, tvec = cv2.solvePnP(obj, img, cam.K, None, flags=cv2.SOLVEPNP_ITERATIVE)
    starts += [(rvec, tvec)] if ok else []
    best = None
    for rvec, tvec in starts:
        rvec, tvec = cv2.solvePnPRefineLM(obj, img, cam.K, None, rvec.copy(), tvec.copy())
        pos, R = cv_to_world(cv2.Rodrigues(rvec)[0], tvec)
        rms = float(np.sqrt(np.mean(np.sum((project(cam, pos, R, obj) - img) ** 2, axis=1))))
        if pos[2] > 0 and np.isfinite(rms) and (best is None or rms < best[2]):
            best = (pos, R, rms)
    return best


def camera_pose(cam: Pinhole, corners: Corners, near: np.ndarray | None = None,
                near_error: float = 0.15) -> tuple[np.ndarray, np.ndarray, float] | None:
    """Camera pose (pos, R) in the board frame from detected corners, and the reprojection rms in pixels.

    near: rough camera position in the board frame, good to within near_error metres horizontally. Of the two
    poses the half-turn allows, the one closer to it is returned. Without it, the labels are taken as is.

    None when no answer can be trusted:
    - no pose fits the corners to within MAX_REPROJECTION_RMS, so the corners or their labels are wrong;
    - the two half-turn poses are closer together than near can tell apart, as they are for a camera almost
      straight above the board.
    """
    fit = _pnp(cam, corners)
    if fit is None or fit[2] > MAX_REPROJECTION_RMS:
        return None
    pos, R, rms = fit
    if near is not None:
        if np.hypot(pos[0], pos[1]) <= near_error:  # the poses are 2 * this apart
            return None
        turn = np.diag([-1.0, -1.0, 1.0])  # 180 degrees about the board's z
        near = np.asarray(near, dtype=np.float64)
        if np.linalg.norm(turn @ pos - near) < np.linalg.norm(pos - near):
            pos, R = turn @ pos, turn @ R
    return pos, R, rms
