# Toolpath benchmarks

Read the [latest validated main report](https://github.com/stevecad/camlib/blob/benchmark-report/README.md)
for measured toolpaths, modeled cycle times, material bounds, planning times and memory.
Each publication identifies the measured commit, platform, toolchain and UTC measurement time.
[Report history](https://github.com/stevecad/camlib/commits/benchmark-report/) retains previous
published main reports. Each [CI run](https://github.com/stevecad/camlib/actions/workflows/ci.yml)
shows its comparison in the benchmark job summary and retains the measured JSON, report
and comparison as a downloadable artifact for seven days.

Run the release engine with CadQuery installed. The runner uses frozen geometry and measures
workloads sequentially. To reproduce the full comparison and render a local report:

```sh
python bench/run.py --label local
python bench/compare.py bench/expectations bench/results/local.json
python bench/report.py bench/results/local.json
```

The Markdown report is written beside the measured JSON. Compare wall-clock performance
only between sequential release runs on the same machine, using
`python bench/compare.py OLD.json NEW.json`. Modeled cycle times and material bounds are
reviewed toolpath expectations. Sampled engagement differences are informational.
The engagement bands include their lower endpoint. For example, a radial cut
width of half the cutter radius gives a 60° limit, so a 50° sample counts
toward the length within 10° of the limit.

A pocket's wall pass takes the skin the clearing leaves, light by design. So for adaptive
pockets the record also measures the clearing passes alone: `clearing_mm`, the share of it
at 80% of the contact-angle limit or more (`clearing_held_share`), and `empty_cuts`, the
cutting moves that touch nothing from end to end. The wall pass's moves are told from the
region (they keep the cutter's radius and the allowance from its boundary). The L pocket
(`adaptive-pocket`) and the rectangle of #211 (`adaptive-pocket-rect-3p0`) must hold 90%
and no empty cut: `bench/test_engagement.py`.

The stepped and tapered blanks use frozen stock meshes because CAD kernels can
triangulate an identical planar face differently. The 48-sided boss uses stored
vertices so platform trigonometry cannot change its input mesh.

Two measurements can change even when the number of moves and total cut length agree.
A feed move counts toward `air_cut_mm` when it changes zero stock cells. A single
cell-bound update changes that count. Tangent cycle time includes the stops selected
by the motion scheduler. To investigate a difference, compare the changed-cell count
and entry/exit speeds by motion ID on the same input.

For the lathe workloads the result also records how long planning takes without the stream
and how much of that the rub checks are: `planning_seconds`, `rub_check_seconds` and
`rub_check_share` under `engine`. A rub check holds the insert's body, the holder and the bar
to the stock at each instant of a cutting move; its time includes finding that stock and
recording what the move clears inside a stock bin. The report lists them under "Lathe rub
checks", and comparing two results on one machine gives their ratios. To measure only these:

```sh
python bench/run.py --label rub --only lathe-shaft lathe-shaft-near-net lathe-shaft-face-finish \
  lathe-groove lathe-part-chamfer lathe-thread lathe-thread-two-start lathe-thread-alternating \
  lathe-thread-taper lathe-bore lathe-bore-variable-pecks lathe-wide-groove-plunge \
  lathe-wide-groove-turn lathe-face-groove lathe-second-chucking lathe-bar-over-size
python bench/report.py bench/results/rub.json
```

For an intentional change, measure and update just the affected workloads:

```sh
python bench/run.py --label facing-change --only indexable-facing
python bench/expectations.py bench/results/facing-change.json indexable-facing
```

Review the changed files under `bench/expectations/` with the implementation. New workloads
use the same command. When retiring a workload, remove its expectation in the same PR.
CI compares the full suite on PRs and in the merge queue. After merge, automation publishes
the successful queue report for that main commit on the dedicated report branch.

## The stock sweep at any tool axis

The tri-dexel sweep of a tool along an oblique axis, or one that turns during
the move, has its own benchmark: short finishing moves on one block with a ball
and a flat cutter, upright (the yardstick), leaning throughout, and turning.

```sh
cargo run --release --example pose-sweep -- 4000 0.25
```

The arguments are the moves of each workload and the cell size in mm. Every
line is one workload: its seconds, the milliseconds a move, the rays looked at
and changed, and the bounds on the volume removed. Compare two commits on the
same machine, one after the other; the rays and the bounds are the result and
change only when the sweep itself does.
