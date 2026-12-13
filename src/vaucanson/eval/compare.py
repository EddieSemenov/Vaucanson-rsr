"""Compare two result files written by `eval.run`: is B better than A, and can they be compared at all?

    PYTHONPATH=src python -m vaucanson.eval.compare runs/a.json runs/b.json [--allow-drift]

Episodes are matched on task and seed. Refuses (exit 2) if the two runs were made with different config files
or simulator versions, unless --allow-drift is given.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from vaucanson.eval.stats import drift, paired, unpaired


def describe(r: dict) -> str:
    return f"policy={r.get('policy')} bank={r.get('bank')} noise={r.get('noise_mm')} mm actuators={r.get('actuators')}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--allow-drift", action="store_true", help="compare even if the configurations differ")
    args = ap.parse_args()
    a, b = json.loads(Path(args.a).read_text()), json.loads(Path(args.b).read_text())
    print(f"A: {describe(a)}\nB: {describe(b)}")

    changed = drift(a.get("configuration"), b.get("configuration"))
    if changed:
        print("Configuration differs: " + ", ".join(changed))
        if not args.allow_drift:
            print("Not compared. Re-run one side, or pass --allow-drift if the difference is the point.")
            return 2

    try:
        p = paired(a["episodes"], b["episodes"])
    except ValueError:
        u = unpaired(a["episodes"], b["episodes"])
        print(f"No episodes in common, so unpaired: A {u['rate_a']:.1%} of {u['episodes_a']}, "
              f"B {u['rate_b']:.1%} of {u['episodes_b']}")
        print(f"B - A = {u['difference']:+.1%}  95% CI [{u['ci95'][0]:+.1%}, {u['ci95'][1]:+.1%}]")
        return 0
    print(f"{p['episodes']} episodes in common ({p['unmatched']} unmatched): A {p['rate_a']:.1%}, B {p['rate_b']:.1%}")
    print(f"B - A = {p['difference']:+.1%}  95% CI [{p['ci95'][0]:+.1%}, {p['ci95'][1]:+.1%}]")
    print(f"only A succeeded on {p['only_a_succeeded']}, only B on {p['only_b_succeeded']}; "
          f"exact McNemar p = {p['mcnemar_p']:.3f}")
    lo, hi = p["ci95"]
    print("Verdict: " + ("B is better" if lo > 0 else "A is better" if hi < 0 else "no difference shown at this sample size"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
