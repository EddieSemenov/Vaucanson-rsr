"""Can an external camera find out where it is from the board alone? Sim, so the right answer is known.

For every task and seed of a bank, the episode is reset (arm in its ready pose above the board, pawns out) and
looked at from two external cameras, one on each side, placed at random within the ranges below. In each
picture the board's grid corners are detected and the camera pose solved from them; the result is compared
with the true camera pose relative to the true board. Writes a report and annotated pictures to
runs/board_pose/.

    MUJOCO_GL=egl PYTHONPATH=src python -m vaucanson.perception.check_board_pose [--bank dev]

Reported per picture
- position and rotation error of the camera pose in the board frame;
- error on the board: a pixel on each of the 64 square centres, carried to the board through the estimated
  pose instead of the true one, lands this far from the centre. This is what a pose error costs when the
  camera is used to locate a piece, and it is much smaller than the camera position error, because position
  and rotation errors largely cancel on the board;
- corner error: detected corner against the true corner's projection, which also shows any constant offset
  between MuJoCo's pixels and the convention in perception/geometry.py.

The half-turn is settled by a rough camera position: the true one moved by up to ROUGH_POSITION_ERROR on each
axis, expressed against the board's nominal pose. That stands for "the camera is on the left, about there".

Pass: see PASS below.
"""

from __future__ import annotations

import argparse
import json
import os

os.environ.setdefault("MUJOCO_GL", "egl")  # headless rendering; must be set before mujoco is imported

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from vaucanson.eval.run import SEED_BANKS  # noqa: E402
from vaucanson.perception.board import all_corners, board_to_world, camera_pose, corner_points, detect_corners, world_to_board  # noqa: E402
from vaucanson.perception.geometry import Pinhole, look_at, project, to_plane  # noqa: E402
from vaucanson.perception.view import SceneView  # noqa: E402
from vaucanson.sim.chess import BOARD_CENTRE, N_SQUARES, SQUARE, ChessEnv, load_tasks, stream  # noqa: E402
from vaucanson.sim.model import REPO  # noqa: E402

OUT = REPO / "runs" / "board_pose"
WIDTH, HEIGHT, FOVY = 1280, 720, float(np.radians(51.5))  # the gripper camera's numbers, assumed for these too

# Where an external camera may be, relative to the board's nominal centre.
DISTANCE = (0.40, 0.65)                                   # m
ELEVATION = (np.radians(30.0), np.radians(65.0))          # above the table
AZIMUTH = (np.radians(20.0), np.radians(110.0))           # from straight ahead of the arm; mirrored for camera 2
AIM_JITTER = 0.03                                         # m, how far off the board centre the camera points
ROUGH_POSITION_ERROR = 0.10                               # m per axis
NEAR_ERROR = float(np.hypot(ROUGH_POSITION_ERROR, ROUGH_POSITION_ERROR)) + 0.01  # horizontal, plus the board's own jitter

WRONG_MM = 5.0  # error on the board beyond which a returned pose counts as wrong (a shifted grid is one square, 21 mm)

# Pass criterion, approved by Eddie 2026-12-13. Statistics are over every picture in which a pose was returned.
PASS = {
    "found_fraction_min": 0.95,     # pictures in which a pose was returned
    "wrong_poses_max": 0,           # poses returned that are more than WRONG_MM out on the board
    "on_board_median_mm_max": 0.5,  # median over pictures of the worst square-centre error
    "on_board_worst_mm_max": 1.5,   # worst square-centre error in any picture
    "position_median_mm_max": 3.0,
    "position_worst_mm_max": 10.0,
    "rotation_worst_deg_max": 1.0,
}


def camera_for(seed: int, task: str, k: int) -> tuple[np.ndarray, np.ndarray]:
    """World pose of external camera k (0 on the arm's left, 1 on its right) for one episode."""
    r = stream(seed, task, f"external_camera_{k}")
    dist, elev, az = r.uniform(*DISTANCE), r.uniform(*ELEVATION), r.uniform(*AZIMUTH) * (1 if k == 0 else -1)
    centre = np.array([*BOARD_CENTRE, 0.0])
    pos = centre + dist * np.array([np.cos(elev) * np.cos(az), np.cos(elev) * np.sin(az), np.sin(elev)])
    aim = centre + np.array([*r.uniform(-AIM_JITTER, AIM_JITTER, 2), 0.0])
    return look_at(pos, aim)


def square_centres() -> np.ndarray:
    k = (np.arange(N_SQUARES) - (N_SQUARES - 1) / 2) * SQUARE
    gx, gy = np.meshgrid(k, k, indexing="ij")
    z = corner_points([[1, 1]])[0, 2]
    return np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)])


def score(cam: Pinhole, true: tuple, est: tuple) -> dict:
    """Errors of an estimated camera pose against the true one, both in the board frame."""
    (pos_t, R_t), (pos_e, R_e) = true, est
    cos = np.clip((np.trace(R_t.T @ R_e) - 1) / 2, -1.0, 1.0)
    centres = square_centres()
    landed = to_plane(cam, pos_e, R_e, project(cam, pos_t, R_t, centres), centres[0, 2])
    return {
        "position_mm": 1e3 * float(np.linalg.norm(pos_e - pos_t)),
        "rotation_deg": float(np.degrees(np.arccos(cos))),
        "on_board_mm": 1e3 * float(np.linalg.norm(landed - centres, axis=1).max()),
    }


def annotate(image: np.ndarray, corners, cam: Pinhole, est: tuple | None) -> np.ndarray:
    out = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if est is not None:
        for u, v in project(cam, *est, all_corners()[1]):
            cv2.circle(out, (int(round(u)), int(round(v))), 7, (0, 200, 255), 1, cv2.LINE_AA)  # where the pose puts them
    if corners is not None:
        for (u, v), (r, f) in zip(corners.uv, corners.grid):
            cv2.circle(out, (int(round(u)), int(round(v))), 2, (0, 0, 255), -1, cv2.LINE_AA)   # detected
            cv2.putText(out, f"{r}{f}", (int(u) + 5, int(v) - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 0), 1, cv2.LINE_AA)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bank", default="dev", help="name in configs/seed_banks.json")
    args = ap.parse_args()
    seeds = json.loads(SEED_BANKS.read_text())[args.bank]
    out = OUT / args.bank
    out.mkdir(parents=True, exist_ok=True)

    cam = Pinhole(WIDTH, HEIGHT, FOVY)
    env, view = ChessEnv(), SceneView(cam)
    grid_all, pts_all = all_corners()
    rows = []
    try:
        for task in load_tasks():
            for seed in seeds:
                env.reset(task, seed)
                for k in (0, 1):
                    pos_w, R_w = camera_for(seed, task.name, k)
                    image = view.image(env, pos_w, R_w)
                    true = world_to_board(pos_w, R_w, env.board_xy, env.board_yaw)
                    rough = pos_w + stream(seed, task.name, f"rough_camera_{k}").uniform(
                        -ROUGH_POSITION_ERROR, ROUGH_POSITION_ERROR, 3)
                    near = world_to_board(rough, np.eye(3), BOARD_CENTRE, 0.0)[0]  # against the nominal board

                    row = {"task": task.name, "seed": int(seed), "camera": k, "found": False, "corners": 0}
                    corners, est = detect_corners(image), None
                    fit = camera_pose(cam, corners, near=near, near_error=NEAR_ERROR) if corners is not None else None
                    if fit is not None:
                        est = fit[:2]
                        row.update(found=True, corners=len(corners), reprojection_rms_px=fit[2], **score(cam, true, est))
                        row["wrong"] = bool(row["on_board_mm"] > WRONG_MM)
                        # Corner error against the true projections, with the labels turned whichever way fits.
                        errs = [corners.uv - project(cam, *true, corner_points(c.grid)) for c in (corners, corners.half_turned())]
                        d = min(errs, key=lambda e: float(np.abs(e).sum()))
                        row["corner_error_px"] = {"mean_u": float(d[:, 0].mean()), "mean_v": float(d[:, 1].mean()),
                                                  "rms": float(np.sqrt((d ** 2).sum(axis=1).mean())),
                                                  "worst": float(np.linalg.norm(d, axis=1).max())}
                    rows.append(row)
                    cv2.imwrite(str(out / f"{task.name}_seed{seed}_cam{k}.png"), annotate(image, corners, cam, est))
                    if row["found"]:
                        print(f"  {task.name:18s} seed {seed:5d} cam {k}: {row['corners']:2d} corners  "
                              f"pos {row['position_mm']:6.2f} mm  rot {row['rotation_deg']:5.3f} deg  "
                              f"on board {row['on_board_mm']:5.2f} mm  corner rms {row['corner_error_px']['rms']:.3f} px"
                              f"{'  WRONG' if row['wrong'] else ''}")
                    else:
                        print(f"  {task.name:18s} seed {seed:5d} cam {k}: no pose" + (" (grid not found)" if corners is None else " (poor fit)"))
    finally:
        view.close()
        env.close()

    found = [r for r in rows if r["found"]]
    good = found  # every returned pose counts; pictures with no pose have no error and show in the found fraction
    wrong = sum(r["wrong"] for r in found)

    def stat(key, fn):
        return float(fn([r[key] for r in good])) if good else float("nan")

    summary = {
        "pictures": len(rows),
        "found_fraction": len(found) / len(rows),
        "wrong_poses": int(wrong),
        "corners_median": stat("corners", np.median),
        "on_board_median_mm": stat("on_board_mm", np.median), "on_board_worst_mm": stat("on_board_mm", np.max),
        "position_median_mm": stat("position_mm", np.median), "position_worst_mm": stat("position_mm", np.max),
        "rotation_median_deg": stat("rotation_deg", np.median), "rotation_worst_deg": stat("rotation_deg", np.max),
        "corner_mean_offset_px": [float(np.mean([r["corner_error_px"][a] for r in good])) if good else float("nan")
                                  for a in ("mean_u", "mean_v")],
        "corner_rms_px": float(np.sqrt(np.mean([r["corner_error_px"]["rms"] ** 2 for r in good]))) if good else float("nan"),
    }
    checks = {
        "found_fraction_min": summary["found_fraction"] >= PASS["found_fraction_min"],
        "wrong_poses_max": summary["wrong_poses"] <= PASS["wrong_poses_max"],
        **{f"{k}_max": summary[k] <= PASS[f"{k}_max"] for k in (
            "on_board_median_mm", "on_board_worst_mm", "position_median_mm", "position_worst_mm", "rotation_worst_deg")},
    }
    ok = all(checks.values())

    print(f"\nResults ({args.bank} bank, {len(rows)} pictures, {WIDTH}x{HEIGHT})")
    print(f"  pose returned       {len(found)}/{len(rows)}   wrong poses: {summary['wrong_poses']}"
          f"   corners used, median: {summary['corners_median']:.0f} of {len(grid_all)}")
    print(f"  error on the board  median {summary['on_board_median_mm']:.2f} mm   worst {summary['on_board_worst_mm']:.2f} mm")
    print(f"  camera position     median {summary['position_median_mm']:.2f} mm   worst {summary['position_worst_mm']:.2f} mm")
    print(f"  camera rotation     median {summary['rotation_median_deg']:.3f} deg  worst {summary['rotation_worst_deg']:.3f} deg")
    print(f"  corner error        rms {summary['corner_rms_px']:.3f} px   mean offset (u, v) "
          f"({summary['corner_mean_offset_px'][0]:+.3f}, {summary['corner_mean_offset_px'][1]:+.3f}) px")
    for name, passed in checks.items():
        print(f"  {'ok  ' if passed else 'FAIL'}  {name} = {PASS[name]}")

    (out / "report.json").write_text(json.dumps(
        {"bank": args.bank, "image": [WIDTH, HEIGHT], "criterion": PASS, "summary": summary, "checks": checks,
         "pass": bool(ok), "pictures": rows}, indent=2))
    print(f"\nWrote {out}/report.json and pictures\nBOARD POSE {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
