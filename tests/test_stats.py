"""Comparison statistics and the configuration gate. Pure arithmetic."""

import json

import pytest

from vaucanson.eval.stats import drift, fingerprint, mcnemar_exact, paired, unpaired


def eps(successes, task="t", first_seed=0):
    return [{"task": task, "seed": first_seed + i, "success": bool(s)} for i, s in enumerate(successes)]


def test_identical_runs_show_no_difference():
    a = eps([1, 1, 0, 1] * 5)
    p = paired(a, a)
    assert p["difference"] == 0.0 and p["ci95"] == [0.0, 0.0] and p["mcnemar_p"] == 1.0


def test_clear_improvement_is_detected():
    p = paired(eps([0] * 12 + [1] * 8), eps([1] * 20))
    assert p["difference"] == pytest.approx(0.6) and p["ci95"][0] > 0.3
    assert (p["only_a_succeeded"], p["only_b_succeeded"]) == (0, 12) and p["mcnemar_p"] < 0.001


def test_small_difference_is_not_called():
    p = paired(eps([1] * 18 + [0, 0]), eps([1] * 17 + [0, 1, 1]))      # 18/20 against 19/20
    assert p["ci95"][0] < 0 < p["ci95"][1] and p["mcnemar_p"] > 0.5


def test_pairing_is_by_task_and_seed():
    a = eps([1, 0], task="x") + eps([1], task="y")
    b = list(reversed(eps([0, 0], task="x"))) + eps([1], task="z")
    p = paired(a, b)
    assert p["episodes"] == 2 and p["unmatched"] == 2 and p["difference"] == -0.5
    with pytest.raises(ValueError):
        paired(eps([1], first_seed=0), eps([1], first_seed=100))


def test_pairing_sees_more_than_unpaired():
    a, b = eps(([0] + [1] * 3) * 10), eps([1] * 40)                     # B fixes exactly A's failures
    wp = paired(a, b)["ci95"]
    wu = unpaired(a, b)["ci95"]
    assert unpaired(a, b)["difference"] == pytest.approx(0.25)
    assert (wp[1] - wp[0]) <= (wu[1] - wu[0]) + 1e-9


def test_mcnemar_known_values():
    assert mcnemar_exact(0, 0) == 1.0
    assert mcnemar_exact(0, 5) == pytest.approx(2 / 32)
    assert mcnemar_exact(3, 3) == 1.0


def test_fingerprint_and_drift(tmp_path):
    (tmp_path / "a.json").write_text(json.dumps({"x": 1}))
    f1 = fingerprint(tmp_path)
    assert "configs/a.json" in f1 and "package/mujoco" in f1 and drift(f1, dict(f1)) == []
    (tmp_path / "a.json").write_text(json.dumps({"x": 2}))
    assert drift(f1, fingerprint(tmp_path)) == ["configs/a.json"]
    (tmp_path / "b.json").write_text("{}")
    assert "configs/b.json" in drift(f1, fingerprint(tmp_path))
    assert drift(None, f1) == ["no fingerprint recorded"]
