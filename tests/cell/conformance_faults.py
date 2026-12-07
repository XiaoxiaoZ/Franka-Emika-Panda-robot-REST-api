#!/usr/bin/env python3
"""Experiment E3: does the conformance suite catch arms that break the
contract? The honest sim arm and four faulty proxies in front of it."""
import json
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
sys.path.insert(0, os.path.dirname(__file__))
from cell import conformance                                      # noqa: E402
from faulty_arm import MODES, FaultyArm                           # noqa: E402

UP = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:5100"
EXPECT = {"honest": None, "shrunk": "L1", "lying_constants": "L7", "sloppy": "L2", "ignores_start": "L4",
          "lease_bypass": "L5", "keepalive": "L6"}
rows = {}
rep = conformance.run(UP, seed=1)
rows["honest"] = {r["law"]: r["status"] for r in rep["results"]}
for i, mode in enumerate(MODES):
    with FaultyArm(UP, 5190 + i, mode) as f:
        rep = conformance.run(f.url, seed=1)
    rows[mode] = {r["law"]: r["status"] for r in rep["results"]}
    for r in rep["results"]:
        if r["status"] == "fail":
            print(f"  {mode}: {r['law']} {json.dumps({k: v for k, v in r.items() if k not in ('law', 'status')})[:200]}")
laws = ["L1", "L2", "L4", "L7", "L5", "L6"]
print(f"{'arm':16s} " + " ".join(f"{l:>15s}" for l in laws) + "   expected failure caught?")
for arm, res in rows.items():
    exp = EXPECT[arm]
    fails = [l for l in laws if res.get(l) == "fail"]
    verdict = ("no false alarm" if not fails else f"FALSE ALARM {fails}") if exp is None else \
              ("yes" if fails == [exp] else f"got {fails}")
    print(f"{arm:16s} " + " ".join(f"{res.get(l, '-'):>15s}" for l in laws) + f"   {verdict}")
