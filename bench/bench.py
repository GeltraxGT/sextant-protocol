#!/usr/bin/env python3
"""Run the Sextant Protocol benchmark and write bench/results.json.

Simulation only. Imports sextant.sim.run_benchmark from the core
(Slice A). If the core is absent, exits 2 and writes nothing --
results are never fabricated.

Usage: python3 bench/bench.py [--seeds N] [--out PATH]
Exit codes: 0 ok, 2 usage error or missing core, 1 runtime error.
"""
import argparse
import inspect
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

DEFAULT_OUT = os.path.join(ROOT, "bench", "results.json")


def call_benchmark(run_benchmark, n_seeds):
    """Call run_benchmark(seeds=...) tolerating int or iterable seeds."""
    try:
        param = inspect.signature(run_benchmark).parameters.get("seeds")
    except (TypeError, ValueError):
        param = None
    if param is not None and isinstance(param.default, int):
        return run_benchmark(seeds=n_seeds)
    return run_benchmark(seeds=list(range(n_seeds)))


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Run the sextant benchmark (simulation) and write results JSON."
    )
    parser.add_argument("--seeds", type=int, default=10,
                        help="number of seeds to run (default 10)")
    parser.add_argument("--out", default=DEFAULT_OUT,
                        help="output path (default bench/results.json)")
    args = parser.parse_args(argv)
    if args.seeds < 1:
        parser.error("--seeds must be >= 1")  # exits 2

    try:
        from sextant.sim import run_benchmark
    except Exception as exc:  # core absent or broken: refuse, write nothing
        print(f"error: sextant core unavailable ({exc}); "
              "refusing to fabricate benchmark results", file=sys.stderr)
        return 2

    try:
        results = call_benchmark(run_benchmark, args.seeds)
    except Exception as exc:
        print(f"error: benchmark failed: {exc}", file=sys.stderr)
        return 1

    try:
        out_dir = os.path.dirname(os.path.abspath(args.out))
        os.makedirs(out_dir, exist_ok=True)
        tmp = args.out + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(results, fh, indent=2, sort_keys=True)
            fh.write("\n")
        os.replace(tmp, args.out)
    except (OSError, TypeError, ValueError) as exc:
        print(f"error: could not write results: {exc}", file=sys.stderr)
        return 1

    print(f"wrote {args.out} (simulation, {args.seeds} seeds)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
