# camlib

camlib is a CAM engine you embed in your own application. You describe a part's
stock, tools, operations and machine in Python (or Rust). camlib plans the
toolpaths, removes the material in simulation, checks every move, and writes
G-code for your controller.

It covers milling on three to five axes, turning, mill-turn, and plasma and laser
cutting.

> [!CAUTION]
> ## ⚠️ EXPERIMENTAL SOFTWARE: NOT PRODUCTION READY ⚠️
>
> **camlib is under active development. No post has been proven on a real
> machine.** camlib checks a program against the model you give it: stock, tools,
> fixtures, machine limits. It cannot know your real work offsets, tool lengths,
> clamps or tool-change position, and its crash check covers the nominal path and
> the geometry you declare, not the actual setup or what the controller does
> ([coverage and limits](docs/machine.md)).
>
> **Review and test ALL G-code THOROUGHLY before running it on any machine:**
>
> - simulate the posted file in independent verification software;
> - check every work offset, tool length and tool number against your setup;
> - dry-run above the part, then single-block the first run with the rapid and
>   feed overrides turned down and a hand on feed hold / E-stop.
>
> A wrong program can destroy the machine, the tool, the fixture and the part,
> and can injure or kill. You use camlib entirely at your own risk. It is
> provided under the MIT license **with no warranty of any kind**.

## Example

A pocket in a small block, posted for LinuxCNC:

```python
import math
import camlib

mill = camlib.ToolAssembly(
    "mill6",
    camlib.EndMill("em6", diameter=6, flute_length=20, overall_length=60, shank_diameter=6, center_cutting=True),
    stickout_mm=30, gauge_length_mm=70,
    holders=(camlib.HolderSection(30, 70, 10, 10),),
)
area = camlib.PlanarRegion("pocket", (camlib.Component(
    camlib.Boundary.polygon(((5, 5), (35, 5), (35, 25), (5, 25)))),))
pocket = camlib.Pocket(
    "pocket", mill, area, top_z_mm=10, floor_z_mm=6, stepdown_mm=1.5, stepover_mm=2.5, clearance_z_mm=15,
    feed_mm_min=600, plunge_mm_min=150, spindle_rpm=10000, coolant="flood", tool_number=1, length_register=1,
)
setup = camlib.Setup(
    "top",
    stock=camlib.StockSpec((0, 0, 0), (40, 30, 10), cell_size_mm=0.25),
    tools=(mill,), operations=(pocket,), initial_position_mm=(0, 0, 15),
    verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
)
machine = camlib.Machine(
    "My mill",
    (camlib.ToolSetting.for_tool(mill, number=1, length_register=1, position_after_mm=(0, 0, 15)),),
    dialect=camlib.GCodeDialect.linuxcnc(), output_units="mm", decimals=3,
    max_feed_mm_min=10000, max_spindle_rpm=24000, rapid_mm_min=10000,
    planes=("xy", "xz", "yz"), arcs=True, helices=True, max_sweep_rad=math.tau,
    max_tool_number=99, max_length_register=99, tool_changes=True, flood=True, mist=False,
    tool_change_position_mode="table",
)

job = camlib.Job("plate", "1", (setup,))
program = job.post_nc("top", machine=machine, path="plate.nc", accept={"unchecked_machine"})
print(program.lines, "lines,", program.motions, "moves")
```

`accept={"unchecked_machine"}` says on purpose that the machine's own bodies were
not checked. Without it, and without a
[declared machine](docs/machine.md), nothing is written.
[Getting started](docs/getting-started.md) goes through a job step by step.

## How it works

```text
stock, tools,      ┌──────────── Rust engine ────────────┐
operations,   ──►  │ plan a move ─► cut the stock ─► check │ ──► post ──► read the G-code ──► export
machine            └────────────── every move ───────────┘             back and replay it
```

- **Every move comes with the stock it removes.** You can play a run back, seek in it,
  cancel it, save it and reopen it.
- **Checks are per move.** Moves are checked against the stock, holders, fixtures and
  machine limits you declare, and the stock against the finished part. What you did
  not configure is listed as unchecked, never reported as clear.
- **The program is read back.** An independent decoder turns the G-code into moves
  again, compares them with the plan and runs them on the stock.
- **Export is refused** while a finding is open, unless you accept that kind on purpose.
- **Nothing is assumed.** No default machine, tool, feed or speed.

camlib has no user interface, never talks to a machine, and does not parse STEP.
Geometry comes from you, or from CadQuery solids through an optional adapter.

## What it can do

Every operation, one line each: [Operations](docs/operations.md).

**Milling**

- Facing, pockets, rest pockets, adaptive pockets with bounded engagement
- 3D roughing and rest roughing over a mesh: raster, offset, adaptive, step-up layers
- Contours with leads, holding tabs, ramp entry and wear compensation (G41/G42)
- Trochoidal slots, undercuts, chamfers, deburring, V-carving, engraving
- Drilling, boring, fine boring, reaming, tapping, thread milling
- Surface finishing: parallel, waterline, steep and shallow, spiral, radial, scallop,
  geodesic, pencil, morph, flow, flat areas
- Work-offset probing and tool setting

**Three to five axes** ([guide](docs/multi-axis-guide.md))

- 3+1 and 3+2: [several setups on one stock](docs/operations/setups.md), turned by hand
  or by up to two rotary axes, the turn between them proven clear
- Four axes: [flat drawings wrapped on a cylinder, and rotary roughing and
  finishing](docs/operations/rotary.md)
- Five axes: [`MultiaxisFinish`, `MultiaxisContour` and `Swarf`](docs/operations/five-axis.md),
  with the axis leaning, tilting away from collisions and smoothed for the machine
- Ball, bull-nose, flat, barrel, tapered ball and lollipop cutters

**Turning and mill-turn**

- [Turning](docs/operations/turning.md): facing, roughing, finishing, boring, grooving, face
  grooving, parting off, threading, drilling
- [Two chuckings](docs/operations/second-chucking.md) of one part, the second starting from
  the stock the first left
- [Mill-turn](docs/mill-turn.md): live radial and axial tools with a C axis, and
  optionally Y, on one stock with the turning

**Plasma and laser**

- [Cutting](docs/operations/sheet-cutting.md): kerf compensation, leads, small holes,
  micro-joints, common lines, chain and bridge cuts, laser power ramps, fly cutting
- [Bevels](docs/operations/bevel-cutting.md): V, A, Y, X and K on a tilting head
- [Marking](docs/operations/marking.md) before the cut, and
  [nesting](docs/nesting.md) of parts on a sheet or a remnant

Limits are part of the deal: read [capabilities and limits](docs/library-capabilities.md).

## Controllers

Each post follows its controller's manual or source. **None has been proven on a
real machine**: the nearest is the [SYIL X7](docs/lnc-x7-post.md), where drilling, rigid
tapping and one contour have been cut in metal. Posts are ordinary Python files in [`examples/`](examples): read
them, change them, or [write your own](docs/posts.md#writing-your-own-post).

| Controller | Milling | Rotary axes | Turning | Plasma and laser |
| --- | --- | --- | --- | --- |
| LinuxCNC | [yes](docs/posts.md#controller-examples) | [yes](docs/linuxcnc-rotary-post.md) | [yes](docs/operations/turning.md#posting), [mill-turn](docs/mill-turn.md#posting) | [QtPlasmaC](docs/qtplasmac-post.md), [bevel plasma and laser](docs/posts.md#bevel-heads) |
| Haas NGC | [yes](docs/haas-ngc-post.md) | [yes](docs/haas-rotary-post.md) | [yes](docs/haas-lathe-post.md), [mill-turn](docs/mill-turn.md#posting) | |
| FANUC | [0i-MB](docs/fanuc-0imb-post.md) | [30i/31i/32i-B, 0i-F](docs/fanuc-rotary-post.md) | [system A lathes](docs/fanuc-lathe-post.md) | |
| SINUMERIK 828D, 840D sl, ONE | [yes](docs/siemens828d-post.md) | [yes](docs/siemens-rotary-post.md) | | [840D sl bevel laser](docs/posts.md#bevel-heads) |
| SINUMERIK 808D | [native](docs/siemens808d-post.md), [ISO](docs/siemens808d-iso-post.md) | | | |
| Centroid CNC12 | [yes](docs/centroid-post.md) | [yes](docs/centroid-rotary-post.md) | [yes](docs/centroid-lathe-post.md) | [plasma](docs/centroid-plasma-post.md) |
| LNC | [LNC-M8000](docs/lnc-mill-post.md), [M5800 (SYIL X7)](docs/lnc-x7-post.md) | | | |
| Makera Carvera | [yes](docs/carvera-post.md) | | | |
| GRBL 1.1h | [lines, one tool](docs/posts.md#controller-examples) | | | [laser](docs/posts.md#beam-power-on-the-move) |
| Hypertherm EDGE Connect | | | | [bevel plasma](docs/posts.md#bevel-heads) |
| WinCNC | | | | [plasma](docs/wincnc-plasma-post.md) |

CI also runs posted LinuxCNC programs through
[LinuxCNC's own interpreter](docs/posts.md#checked-in-linuxcncs-own-interpreter).

## Install

camlib needs Python 3.12 or newer. It is not on PyPI yet, so install it from a
checkout. That compiles the engine and needs a Rust toolchain (1.88 or newer):

```sh
git clone https://github.com/stevecad/camlib
cd camlib
python -m pip install .
python examples/standalone_job.py out --accept-unchecked-machine  # writes an inspection file
```

- **Windows:** build tools and PowerShell commands are in [Windows setup](docs/windows.md).
- **CadQuery** (optional, for geometry from CAD solids): the adapter supports OCP 7.9.3.1
  (CadQuery 2.8) and OCP 8.0.1.1 (CadQuery 2.9 development).
- **A portable Linux wheel** (glibc 2.28 or newer) is built in Docker from the committed tree
  with `packaging/build-manylinux-wheel.sh`.
- **Rust only:** `cargo run --release --example pocket`. Start from
  `operation::OperationPlan`, `motion::Curve`, `tool::ToolAssembly` and `stock::Stock`.

The release will be named `cam-engine` on PyPI and imported as `camlib`
([releasing](docs/release.md)).

## Where to go next

| You want to | Read |
| --- | --- |
| Write a first job | [Getting started](docs/getting-started.md) |
| Look up an operation | [Operations](docs/operations.md) |
| Post to your controller | [Postprocessors](docs/posts.md) |
| Use rotary axes | [Multi-axis guide](docs/multi-axis-guide.md) |
| Find anything else | [All documentation](docs/README.md) |

## Contributing

Every change starts from a GitHub issue, and one person works an issue at a time:

1. Pick an open issue without the `claimed` label, or open one that says what is wrong and
   what "done" means. [ROADMAP.md](ROADMAP.md) has the order.
2. Add the `claimed` label and comment that you are working on it.
3. Open a pull request that says `Closes #N`. `main` is protected: every change needs
   passing CI.
4. Stopping early? Remove the label and comment on what is left.

[AGENTS.md](AGENTS.md) has the full rules, for people and AI agents alike, and the build
and test commands. Measured toolpath quality and planning times are in the
[benchmark guide](docs/benchmarks.md).

## License

[MIT](LICENSE). Material from other projects is listed with its licence in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
