"""Time the insert-range bounds of #336 on a lathe bore, in shipping Release.

    python bench/insert_range.py --output /path/to/results.json --repeat 5

The bore of the `lathe-bore` workload, roughed at 0.25 mm per pass so that most
moves cut inside the hole. Its planned moves are bounded three ways through
the same native call: with no range (the ordinary replay, today's cost), with
the bar's insert as a range of one insert, and with a radius of ±0.05 mm and
sides of ±0.5 degrees. Times are per move of the whole program, JSON included,
measured sequentially; they are reported, never asserted.
"""

import argparse
import json
from pathlib import Path
import statistics
import time

from run import _environment
from workloads import _lathe_bore


def _range(radius, turn):
    return dict(
        nose_radius_mm=[0.4 - radius, 0.4 + radius],
        sides=dict(major_deg=[-turn, turn], minor_deg=[-turn, turn]),
        datum="touch_off",
        measured_by="synthetic benchmark range",
    )


def measure(repeat):
    from camlib import Simulation
    from camlib._buffers import native
    from camlib.simulation import Update

    config = _lathe_bore()
    config["turning"]["operations"][1]["depth_of_cut_mm"] = 0.25
    with Simulation(**config) as sim:
        motions = [u.motion for u in sim.run_operations() if isinstance(u, Update)]
    radius, _, z = config["initial_position_mm"]
    fixed = (
        "insert-range",
        json.dumps(config["turning"]),
        json.dumps(config["stock"]),
        [radius, z],
        json.dumps(motions),
    )
    rows = []
    for name, ranges in (
        ("no-range", {}),
        ("one-insert", dict(bar=_range(0.0, 0.0))),
        ("range", dict(bar=_range(0.05, 0.5))),
    ):
        argument = json.dumps(ranges)
        seconds = []
        for _ in range(repeat):
            start = time.perf_counter()
            result = native.turning_insert_range(*fixed, argument)
            seconds.append(time.perf_counter() - start)
        moves = json.loads(result)["moves"]
        cuts = [m for m in moves if m["tool"] == "bar" and m["kind"] != "rapid"]
        rows.append(
            dict(
                name=name,
                moves=len(moves),
                bar_cuts=len(cuts),
                seconds=seconds,
                median_ms_per_move=1000 * statistics.median(seconds) / len(moves),
                most_gouge_mm=max((m["gouge_mm"][1] for m in cuts if m["gouge_mm"]), default=None),
                most_rub_mm=max((m["rub_mm"] for m in cuts if m["rub_mm"] is not None), default=None),
            )
        )
    for row in rows:
        row["cost_multiple_of_replay"] = row["median_ms_per_move"] / rows[0]["median_ms_per_move"]
    return dict(environment=_environment(), json_included=True, repeats=repeat, rows=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=5)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    result = measure(args.repeat)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
