"""Comparing two sets of episodes: intervals on a difference, and a check that the runs are comparable.

Two ideas, both standard, taken up after reading Kaedim's yam-sim-harness-oss (Apache-2.0; no code copied):
bootstrap intervals on the difference between two evaluations, and a gate that refuses to compare runs whose
configuration differs. Nothing here knows about a simulator, a robot or a task.

An episode is a dict with at least "task", "seed" and "success", as `runner.summarise` writes them.
"""

from __future__ import annotations

import hashlib
import math
from importlib import metadata
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
CONFIGS = REPO / "configs"
VERSIONED_PACKAGES = ("mujoco", "numpy")
N_BOOT = 10000


def fingerprint(configs_dir: Path = CONFIGS) -> dict[str, str]:
    """What a result depends on besides the code: every config file's hash and the simulator's version."""
    out = {f"configs/{p.name}": hashlib.sha256(p.read_bytes()).hexdigest()[:16] for p in sorted(configs_dir.glob("*.json"))}
    for name in VERSIONED_PACKAGES:
        out[f"package/{name}"] = metadata.version(name)
    return out


def drift(a: dict[str, str] | None, b: dict[str, str] | None) -> list[str]:
    """Names of the entries on which two fingerprints differ. A missing fingerprint counts as drift."""
    if not a or not b:
        return ["no fingerprint recorded"]
    return sorted(k for k in set(a) | set(b) if a.get(k) != b.get(k))


def _key(e: dict) -> tuple[str, int]:
    return (e["task"], int(e["seed"]))


def paired(a: list[dict], b: list[dict], *, n_boot: int = N_BOOT, seed: int = 0) -> dict:
    """b minus a on the episodes both ran (same task and seed). Success rate difference with a 95% bootstrap
    interval over episodes, the discordant counts, and the exact McNemar p-value.

    Pairing removes the seed-to-seed variation both runs share, so it sees smaller differences than comparing
    two separate success rates does.
    """
    da, db = {_key(e): bool(e["success"]) for e in a}, {_key(e): bool(e["success"]) for e in b}
    keys = sorted(set(da) & set(db))
    if not keys:
        raise ValueError("no episode in common (same task and seed)")
    xa, xb = np.array([da[k] for k in keys], float), np.array([db[k] for k in keys], float)
    d = xb - xa
    rng = np.random.default_rng(seed)
    boots = d[rng.integers(0, len(d), size=(n_boot, len(d)))].mean(axis=1)
    only_a, only_b = int((d < 0).sum()), int((d > 0).sum())
    return {
        "episodes": len(keys), "unmatched": len(set(da) ^ set(db)),
        "rate_a": float(xa.mean()), "rate_b": float(xb.mean()), "difference": float(d.mean()),
        "ci95": [float(np.percentile(boots, 2.5)), float(np.percentile(boots, 97.5))],
        "only_a_succeeded": only_a, "only_b_succeeded": only_b, "mcnemar_p": mcnemar_exact(only_a, only_b),
    }


def unpaired(a: list[dict], b: list[dict], *, n_boot: int = N_BOOT, seed: int = 0) -> dict:
    """b minus a when the episodes cannot be matched, as with sim trials against real ones. Each side is
    resampled on its own, so the interval is wider than a paired one on the same counts."""
    xa, xb = np.array([bool(e["success"]) for e in a], float), np.array([bool(e["success"]) for e in b], float)
    if not len(xa) or not len(xb):
        raise ValueError("both sides need at least one episode")
    rng = np.random.default_rng(seed)
    boots = (xb[rng.integers(0, len(xb), size=(n_boot, len(xb)))].mean(axis=1)
             - xa[rng.integers(0, len(xa), size=(n_boot, len(xa)))].mean(axis=1))
    return {
        "episodes_a": len(xa), "episodes_b": len(xb),
        "rate_a": float(xa.mean()), "rate_b": float(xb.mean()), "difference": float(xb.mean() - xa.mean()),
        "ci95": [float(np.percentile(boots, 2.5)), float(np.percentile(boots, 97.5))],
    }


def mcnemar_exact(only_a: int, only_b: int) -> float:
    """Two-sided exact p-value that the two runs are equally good, from the episodes where they disagree."""
    n = only_a + only_b
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, k) for k in range(min(only_a, only_b) + 1)) / 2.0**n
    return min(1.0, 2.0 * tail)
