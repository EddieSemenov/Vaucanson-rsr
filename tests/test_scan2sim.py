"""Scan-to-scene on a synthetic room with known planes. No scan file, no rendering."""

import copy
import json
import math

import numpy as np
import pytest

trimesh = pytest.importorskip("trimesh")
pytest.importorskip("coacd")

from vaucanson.scene import scan2sim  # noqa: E402
from vaucanson.sim import scene  # noqa: E402
from vaucanson.sim.model import load_spec  # noqa: E402

ROOM = {
    "desk": {"width": 1.0, "depth": 0.5, "height": 0.75, "top_thickness": 0.015},
    "wall": {"gap_behind_desk": 0.0},
    "base_pose": {"x": 0.15, "y": 0.25, "z": 0.0, "yaw": 0.0},
}
NEAR_BOX = np.array([0.05, 0.10, 0.04])  # 8 cm cube on the desk, behind the arm, 0.18 m from its base
FAR_BOX = np.array([0.90, 0.25, 0.04])  # 0.75 m away: outside the clutter radius


def patch(origin, u, v, step=0.05):
    """A flat rectangle from `origin` spanned by u and v, as a grid of triangles with normal u x v."""
    origin, u, v = (np.asarray(a, dtype=np.float64) for a in (origin, u, v))
    nu, nv = max(1, round(np.linalg.norm(u) / step)), max(1, round(np.linalg.norm(v) / step))
    s, t = np.meshgrid(np.linspace(0, 1, nu + 1), np.linspace(0, 1, nv + 1), indexing="ij")
    verts = origin + s.reshape(-1, 1) * u + t.reshape(-1, 1) * v
    i, j = np.meshgrid(np.arange(nu), np.arange(nv), indexing="ij")
    a = (i * (nv + 1) + j).ravel()
    b, c, d = a + (nv + 1), a + (nv + 1) + 1, a + 1
    return verts, np.vstack([np.column_stack([a, b, c]), np.column_stack([a, c, d])])


def synthetic_room(seed=0, y_up=True, scale=1.0):
    """Floor, desk top, wall behind, a cabinet top at desk height 11 cm to the left, two boxes on the desk.
    Built in the room frame, then noised, turned 37 degrees, moved, tilted and (optionally) made y-up."""
    parts = [
        patch([-1.0, -1.5, -0.75], [3, 0, 0], [0, 2, 0], 0.1),  # floor
        patch([0, 0, 0], [1.0, 0, 0], [0, 0.5, 0]),  # desk top
        patch([-1.0, 0.5, -0.75], [3, 0, 0], [0, 0, 2.0], 0.1),  # wall, facing -y
        patch([-0.41, -0.5, 0], [0.3, 0, 0], [0, 1.0, 0]),  # cabinet top at desk height
    ]
    for centre in (NEAR_BOX, FAR_BOX):
        box = trimesh.creation.box(extents=[0.08, 0.08, 0.08]).subdivide().subdivide()
        parts.append((np.asarray(box.vertices) + centre, np.asarray(box.faces)))
    verts, faces, offset = [], [], 0
    for pv, pf in parts:
        verts.append(pv)
        faces.append(pf + offset)
        offset += len(pv)
    v, f = np.vstack(verts), np.vstack(faces)
    v = v + np.random.default_rng(seed).normal(0, 0.001, v.shape)
    return place_like_the_room(v, y_up) * scale, f


def place_like_the_room(v, y_up=True):
    """Room-frame points turned 37 degrees, moved, tilted and (optionally) made y-up, as synthetic_room does."""
    yaw, tilt = math.radians(37), math.radians(0.4)
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
    v = v @ Rz.T @ Rx.T + [2.0, 1.0, 0.3]
    if y_up:
        v = np.column_stack([v[:, 0], v[:, 2], -v[:, 1]])
    return v


@pytest.fixture(scope="module")
def converted(tmp_path_factory):
    d = tmp_path_factory.mktemp("scan")
    v, f = synthetic_room()
    trimesh.Trimesh(v, f, process=False).export(str(d / "room.ply"))
    fit = scan2sim.convert(d / "room.ply", d / "scene", room=ROOM, log=lambda *_: None)
    return d / "scene", fit


def test_recovers_the_known_planes(converted):
    _, fit = converted
    assert fit.up_axis == "y"
    assert abs(fit.desk_height - 0.75) < 0.005
    assert abs(fit.desk_width - 1.0) < 0.015 and abs(fit.desk_depth - 0.5) < 0.015
    assert abs(fit.wall_yaw_deg) < 1.0 and abs(fit.wall_gap) < 0.01
    assert scan2sim.compare_with_tape(fit, ROOM) == []


def test_scene_has_the_desk_the_wall_and_only_nearby_clutter(converted):
    out, fit = converted
    sc = scene.load_scene(out)
    assert sc.source == "scan" and abs(sc.floor_z + 0.75) < 0.005
    top = next(g for g in sc.geoms if g.name == "desk_top")
    assert np.allclose(top.pos[:2], [0.5, 0.25], atol=0.01) and abs(top.pos[2] + top.size[2]) < 1e-9
    wall = next(g for g in sc.geoms if g.name.startswith("wall_"))
    assert abs(wall.pos[1] - 0.51) < 0.01 and abs(math.sin(wall.yaw)) < 0.02
    hulls = [g for g in sc.geoms if g.name.startswith("hull_")]
    assert 1 <= len(hulls) and fit.collision_geoms < scan2sim.MAX_COLLISION_GEOMS
    verts = np.vstack([np.asarray(trimesh.load(str(out / g.file), process=False).vertices) for g in hulls])
    on_near = np.all(np.abs(verts - NEAR_BOX) < 0.04 + 0.03, axis=1)
    assert on_near.sum() >= 8  # the near box is there, where it should be in the room frame
    assert not np.any(np.all(np.abs(verts - FAR_BOX) < 0.08, axis=1))  # the far one was dropped
    visual = next(g for g in sc.geoms if g.name == "scan_visual")
    fill = next(g for g in sc.geoms if g.name == "desk_fill")
    assert not visual.collide and not fill.collide and fill.pos[2] + fill.size[2] < 0  # under the desk plane
    assert all(not g.visible for g in sc.geoms if g not in (visual, fill))


def test_scene_compiles_next_to_the_arm(converted):
    out, _ = converted
    spec = load_spec()
    info = scene.add_scene(spec, out, scene.BasePose(0.15, 0.25))
    m = spec.compile()
    assert m.geom("env_scan_visual").contype[0] == 0
    assert m.geom("env_desk_top").group[0] == scene.HIDDEN_GROUP
    assert all(m.geom(n).id >= 0 for n in info["geoms"])


def test_z_up_scan_gives_the_same_desk(tmp_path):
    v, f = synthetic_room(y_up=False)
    trimesh.Trimesh(v, f, process=False).export(str(tmp_path / "room.ply"))
    fit = scan2sim.convert(tmp_path / "room.ply", tmp_path / "scene", room=ROOM, log=lambda *_: None)
    assert fit.up_axis == "z" and abs(fit.desk_height - 0.75) < 0.005 and abs(fit.wall_yaw_deg) < 1.0


def test_rejects_a_scan_that_is_not_in_metres(tmp_path):
    v, f = synthetic_room(scale=1000.0)  # millimetres
    trimesh.Trimesh(v, f, process=False).export(str(tmp_path / "room.ply"))
    with pytest.raises(scan2sim.ScanError, match="metres"):
        scan2sim.convert(tmp_path / "room.ply", tmp_path / "scene", room=ROOM)


def test_tape_comparison_flags_a_wrong_height():
    fit = scan2sim.Fit(1.0, 0.5, 0.765, 0.3, 0.0, "y", 1, 2, 4, 1000)
    assert any("desk height" in p for p in scan2sim.compare_with_tape(fit, ROOM))
    crooked = copy.copy(fit)
    crooked.desk_height, crooked.wall_yaw_deg = 0.752, 3.0
    assert any("desk edge" in p for p in scan2sim.compare_with_tape(crooked, ROOM))


def test_exclude_radius_takes_the_scanned_arm_out_of_collision_and_out_of_the_picture(tmp_path):
    v, f = synthetic_room()
    trimesh.Trimesh(v, f, process=False).export(str(tmp_path / "room.ply"))
    out = tmp_path / "scene"
    fit = scan2sim.convert(tmp_path / "room.ply", out, room=ROOM, exclude_radius=0.25, log=lambda *_: None)
    sc = scene.load_scene(out)  # the near box stands in for the arm: 0.18 m from the base
    hulls = [np.asarray(trimesh.load(g.file, process=False).vertices) for g in sc.geoms if g.name.startswith("hull_")]
    assert fit.hulls == len(hulls)
    assert not any(np.any(np.all(np.abs(h - NEAR_BOX) < 0.07, axis=1)) for h in hulls)
    seen = np.asarray(trimesh.load(str(out / "visual.stl"), process=False).vertices)
    above = seen[seen[:, 2] > 0.03]  # faces touching the desk surface stay, with the desk
    assert not np.any(np.all(np.abs(above - NEAR_BOX) < 0.06, axis=1))
    assert np.any(np.all(np.abs(above - FAR_BOX) < 0.06, axis=1))  # the rest of the desk is still shown
    assert np.any(np.linalg.norm(seen[:, :2] - [0.15, 0.25], axis=1) < 0.1)  # and the desk top under the arm


def glb_with_image(image: bytes) -> bytes:
    """The smallest GLB that says 'part one is coloured by that image, part two by nothing'. No geometry."""
    doc = json.dumps({
        "asset": {"version": "2.0"},
        "meshes": [{"primitives": [{"material": 0, "attributes": {"POSITION": 0}}]},
                   {"primitives": [{"material": 1, "attributes": {"POSITION": 1}}]}],
        "accessors": [{"count": 30}, {"count": 12}],
        "materials": [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}, {}],
        "textures": [{"source": 0}], "images": [{"bufferView": 0, "mimeType": "image/png"}],
        "bufferViews": [{"buffer": 0, "byteOffset": 4, "byteLength": len(image)}], "buffers": [{}],
    }).encode()
    doc += b" " * (-len(doc) % 4)
    blob = b"\0\0\0\0" + image
    return (b"glTF" + (2).to_bytes(4, "little") + (28 + len(doc) + len(blob)).to_bytes(4, "little")
            + len(doc).to_bytes(4, "little") + b"JSON" + doc + len(blob).to_bytes(4, "little") + b"BIN\0" + blob)


def test_colour_images_are_read_from_a_glb_part_by_part(tmp_path):
    image = b"\x89PNG not really, only bytes to find again"
    (tmp_path / "scan.glb").write_bytes(glb_with_image(image))
    assert scan2sim.glb_colour_images(tmp_path / "scan.glb") == [(30, image), (12, None)]
    (tmp_path / "room.ply").write_bytes(b"ply")
    assert scan2sim.glb_colour_images(tmp_path / "room.ply") is None


def test_textured_mesh_geom_gets_a_material(tmp_path):
    cv2 = pytest.importorskip("cv2")
    v = np.array([[0, 0, 0], [0.2, 0, 0], [0.2, 0.2, 0.01], [0, 0.2, 0]], dtype=np.float64)
    scan2sim.write_obj(tmp_path / "visual.obj", v, v[:, :2] * 5, np.array([[0, 1, 2], [0, 2, 3]]))
    cv2.imwrite(str(tmp_path / "visual.png"), np.full((8, 8, 3), 200, dtype=np.uint8))
    geom = {"name": "scan_visual", "type": "mesh", "file": "visual.obj", "texture": "visual.png", "collide": False}
    (tmp_path / "scene.json").write_text(json.dumps({"geoms": [geom]}))
    spec = load_spec()
    scene.add_scene(spec, tmp_path, scene.BasePose(0.15, 0.25))
    m = spec.compile()
    assert m.geom("env_scan_visual").matid[0] == m.material("env_scan_visual").id
    (tmp_path / "scene.json").write_text(json.dumps({"geoms": [{**geom, "texture": "missing.png"}]}))
    with pytest.raises(scene.SceneError, match="texture"):
        scene.load_scene(tmp_path)


def test_a_scene_name_falls_back_to_the_git_ignored_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(scene, "SCENES", tmp_path / "tracked")
    monkeypatch.setattr(scene, "LOCAL_SCENES", tmp_path / "local")
    (tmp_path / "local" / "desk_scan").mkdir(parents=True)
    (tmp_path / "tracked" / "desk_v0").mkdir(parents=True)
    assert scene.scene_dir("desk_scan") == tmp_path / "local" / "desk_scan"
    assert scene.scene_dir("desk_v0") == tmp_path / "tracked" / "desk_v0"
    assert scene.scene_dir("nothing") == tmp_path / "tracked" / "nothing"


def test_clear_desk_leaves_a_clean_worktop_and_what_stands_beside_it(tmp_path):
    v, f = synthetic_room()
    lamp = trimesh.creation.box(extents=[0.1, 0.1, 0.3]).subdivide().subdivide()  # on the cabinet, beside the desk
    beside = np.array([-0.2, 0.2, 0.15])
    v = np.vstack([v, place_like_the_room(np.asarray(lamp.vertices) + beside)])
    f = np.vstack([f, np.asarray(lamp.faces) + len(v) - len(lamp.vertices)])
    trimesh.Trimesh(v, f, process=False).export(str(tmp_path / "room.ply"))
    out = tmp_path / "scene"
    fit = scan2sim.convert(tmp_path / "room.ply", out, room=ROOM, clear_desk=True, log=lambda *_: None)
    assert scan2sim.compare_with_tape(fit, ROOM) == []
    sc = scene.load_scene(out)
    hulls = np.vstack([np.asarray(trimesh.load(g.file, process=False).vertices)
                       for g in sc.geoms if g.name.startswith("hull_")])
    seen = np.asarray(trimesh.load(str(out / "visual.stl"), process=False).vertices)
    for points in (hulls, seen[seen[:, 2] > 0.03]):
        assert not np.any(np.all(np.abs(points - NEAR_BOX) < 0.07, axis=1))  # both boxes on the desk are gone
        assert not np.any(np.all(np.abs(points - FAR_BOX) < 0.07, axis=1))
        assert np.any(np.all(np.abs(points - beside) < [0.08, 0.08, 0.18], axis=1))  # the lamp beside it stays
    assert np.any(seen[:, 2] > 0.5) and np.any(np.abs(seen[:, 1] - 0.5) < 0.02)  # so does the wall behind
    assert json.loads((out / "scene.json").read_text())["options"]["clear_desk"] is True
