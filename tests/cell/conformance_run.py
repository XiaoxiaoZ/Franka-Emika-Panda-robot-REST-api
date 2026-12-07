#!/usr/bin/env python3
"""Run the arm-contract conformance suite against an arm API.

    python3 tests/cell/conformance_run.py [URL] [--fidelity capsule|mesh] [--no-move]
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from cell import conformance  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("url", nargs="?", default="http://127.0.0.1:5100")
ap.add_argument("--fidelity", default="capsule")
ap.add_argument("--no-move", action="store_true")
ap.add_argument("--seed", type=int, default=0)
a = ap.parse_args()
rep = conformance.run(a.url, a.fidelity, a.seed, move=not a.no_move)
for r in rep["results"]:
    ev = {k: v for k, v in r.items() if k not in ("law", "status")}
    print(f"{r['law']:3s} {r['status']:16s} {json.dumps(ev)[:300]}")
