# Getting started

One complete job in Python: a block of stock, one end mill, a facing pass and a
pocket, checked and posted as LinuxCNC G-code. You need camlib
[installed](../README.md#install) and nothing else.

A longer runnable version, with a second tool and a rest cut, is
[`examples/standalone_job.py`](../examples/standalone_job.py).

1. [Conventions](#conventions)
2. [A complete job](#a-complete-job)
3. [What it prints, and why nothing was written](#what-it-prints-and-why-nothing-was-written)
4. [Reading the results](#reading-the-results)
5. [Checking against the finished part](#checking-against-the-finished-part)
6. [More than one tool](#more-than-one-tool)
7. [Where the program ends](#where-the-program-ends)
8. [Stock from a mesh, and back](#stock-from-a-mesh-and-back)
9. [Arcs and output precision](#arcs-and-output-precision)

No post has been proven on a real machine. Before you run any program, simulate the
posted file in your own tools, dry-run it above the part and single-block the first
run.

## Conventions

- **Millimetres everywhere** inside camlib. Inch output is a postprocessor setting.
- **Absolute Z in the work coordinate system.** If stock is `Z 0..6`, its top is `Z 6`.
- **Tool positions are the tool tip** (the lowest point of the cutter).
- **Heights an operation uses:**
  - `top_z_mm`: where material starts (the stock top for the first operation),
  - `floor_z_mm`: the bottom of the cut,
  - `clearance_z_mm`: a height above everything (clamps included) for travel
    between operations. Optional `retract_z_mm` and `feed_z_mm` lower the travel
    and approach heights ([common parameters](operations/common.md#common-parameters)).
- **Nothing about your shop has a default.** Tool sizes, feeds, speeds and the machine
  are yours to state. What is missing is refused by name.

## A complete job

```python
import math

from camlib.export import ExportRefused
from camlib.jobs import Job, Setup
from camlib.operations import Facing, Pocket
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.post import GCodeDialect, LoweringOptions, Machine, ToolSetting
from camlib.simulation import StockSpec
from camlib.tools import EndMill, HolderSection, ToolAssembly
from camlib.verification import StockContactOptions, StreamChecks

# 1. Tool: a 6 mm flat end mill, 30 mm out of the holder.
mill = ToolAssembly(
    "mill6",
    EndMill("em6", diameter=6, flute_length=20, overall_length=60, shank_diameter=6, center_cutting=True),
    stickout_mm=30, gauge_length_mm=70,
    holders=(HolderSection(z_min_mm=30, z_max_mm=70, radius_min_mm=10, radius_max_mm=10),),
)

# 2. Geometry: a 30 x 20 mm pocket with a round island (r = 4) left standing.
area = PlanarRegion("pocket", (Component(
    Boundary.polygon(((5, 5), (35, 5), (35, 25), (5, 25))),
    holes=(Boundary.circle((20, 15), 4),),
),))

# 3. Operations, in order.
#    Cutting data has no defaults: set it for your tool, material and machine.
cutting = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=10000, coolant="flood",
               tool_number=1, length_register=1)
face = Facing("face", mill, floor_z_mm=9, stepdown_mm=1, stepover_mm=3,
              clearance_z_mm=15, **cutting)
pocket = Pocket("pocket", mill, area, top_z_mm=9, floor_z_mm=5, stepdown_mm=1.5,
                stepover_mm=2.5, clearance_z_mm=15, **cutting)

# 4. Setup: stock block 40 x 30 x 10, the tool, operations, start position,
#    and checking of every move against the evolving stock.
setup = Setup("top",
              stock=StockSpec(min_mm=(0, 0, 0), max_mm=(40, 30, 10), cell_size_mm=0.25),
              tools=(mill,), operations=(face, pocket),
              initial_position_mm=(0, 0, 15),
              verification=StreamChecks(stock_contact=StockContactOptions()))
job = Job("getting-started", "1", (setup,))

# 5. Machine: camlib assumes nothing about it. State the controller, units,
#    limits and capabilities of your machine; these describe a LinuxCNC mill.
header = job.compile().setup("top").program_header()
machine = Machine("My mill", (ToolSetting.for_tool(
    header.tools[0], number=1, length_register=1,
    position_after_mm=header.initial_position_mm),),
    dialect=GCodeDialect.linuxcnc(), output_units="mm", decimals=3,
    max_feed_mm_min=10000, max_spindle_rpm=24000, rapid_mm_min=10000,
    planes=("xy", "xz", "yz"), arcs=True, helices=True, max_sweep_rad=math.tau,
    max_tool_number=99, max_length_register=99, tool_changes=True,
    flood=True, mist=False, tool_change_position_mode="table")

# 6. Plan, simulate, check and post in one stream. native_arcs=True writes
#    arcs as G2/G3 when exact at 3 decimals, else as checked lines (see below).
arcs = LoweringOptions(native_arcs=True)
with job.post("top", machine=machine, lowering=arcs) as run:
    run.wait()
    lines, start = [], 1
    while page := run.nc_lines(start, limit=256):
        lines.extend(line["text"] for line in page)
        start = page[-1]["number"] + 1

    print(f"{len(lines)} lines of G-code")
    try:
        exported = run.export("top.nc")
    except ExportRefused as error:
        print(f"{error}\nNo NC file was written or replaced.")
    else:
        print(f"Saved {exported['path']}")
```

`job.post(...)` does four things at once:

1. plans each operation in the Rust engine;
2. sweeps the tool through the stock and runs the checks you configured;
3. writes G-code with the postprocessor;
4. *decodes the written text again* and confirms that it describes the planned motion.

A planning, posting or decoding failure stops the run with an error, so you never
get a silently wrong file. Check *findings* are reported per move while the run
continues.

Read and export inside the `with` block: closing the run removes its temporary
journals. To keep a completed run, [save and reopen it](persistence.md).

## What it prints, and why nothing was written

The example prints the number of lines, and then a refusal: `unchecked_machine`.
It declares a controller and tool poses, but not the machine's own bodies, so nobody
has checked that the spindle head misses the vise.

You have two ways on:

- **Declare the machine.** Give its measured bodies, calibration and tool-change routes as
  `Machine.crash_model` ([Machine checking](machine.md)). Do this before you release NC.
- **Accept it on purpose**, for a file you only want to look at:
  `run.export("top.nc", accept={"unchecked_machine"})`. The acceptance is recorded in the
  result and claims nothing about clearance.

`"uncertain"` and `"violation"` findings are separate, and need their own acceptance
after you have looked at them. The result also names the checks you did not configure:
nothing was checked there. A refusal never writes or replaces `top.nc`.

When you do not need playback, `job.post_nc` does the same run, checks and gate in one
call and gives the program back:

```python
program = job.post_nc("top", machine=machine, lowering=arcs, path="top.nc", accept={"unchecked_machine"})
print(program.lines, program.motions, program.unchecked)
```

## Reading the results

Replay the run to the end to see the final stock and check summary:

```python
from camlib.playback import Cursor, Player

with job.post("top", machine=machine, lowering=arcs) as run:
    run.wait()
    player = Player(run)
    player.seek(Cursor(run.status()["available"]))
    print(player.state.volume())     # removed / remaining stock bounds, mm³
    print(player.verification)       # check summary, see below
```

The check summary always has `status: "partial"`. camlib never claims a blanket
"all clear": it reports exactly what was checked. Look at:

- `progress.violation`: moves that definitely hit something they must not
  (stock during a rapid, a fixture, a protected part). Must be 0.
- `progress.uncertain`: moves the check could not decide within its budgets.
  Treat as a failure until understood.
- `coverage`: what was checked. For example `machine_tip_and_feed_configured:
  false` means travel and feed limits were not supplied, so they were not checked.

A stock-contact finding names the tool part (`part`, `holder_section`) and,
for that part over the whole move, `obstruction_top_mm` (the highest stock
within its radius standing above its bottom), `lowest_tip_z_mm` and
`max_clear_radius_mm` (the largest radius that part could have and clear all
stock above its bottom). So a holder of at most `2 * max_clear_radius_mm`
diameter, or a part whose bottom stands at least `obstruction_top_mm -
lowest_tip_z_mm` above the tip, clears that move's obstruction.

Plans that are valid but probably wrong raise a `camlib.simulation.CamWarning`
(for example an operation that produced no cutting motion because its region
is already cleared, or removed no stock because it lies outside the stock;
"removed no stock" is said only when no cut changed the stock's bounds, so a
cut into material the stock model holds only as possible, such as a carried
stock over a cavity, never gets it). A
pocket whose cutter fits nowhere in its region is refused, not warned about.
`warnings.simplefilter("error", CamWarning)` turns them into errors.

## Checking against the finished part

**The finished part is only protected if you declare it.** Stock-contact
checking protects stock from rapids; to catch a cut into the part, add the part
(or a conservative prism of it) as a protected body:

```python
from camlib.verification import Prism, Scene, StockContactOptions, StreamChecks

island = PlanarRegion("island", (Component(Boundary.circle((20, 15), 4)),))
checks = StreamChecks(
    Scene("checks", "1", (Prism("island", island, z_min_mm=0, z_max_mm=9,
                                role="protected_target"),)),
    stock_contact=StockContactOptions())
```

Fixtures and clamps use `role="fixture"`.

**Material checks** (`StreamChecks(material=...)`) compare the stock with a mesh or a
region of the part. They run on the posted stock, through `job.post` and
`job.post_nc` alike. Every posted move is also proven not to cut deeper into the part than
the comparison tolerance, which decides cells along walls the tool ran tangent to.

- A flat end run tangent to a wall is proven only above a gouge tolerance of
  `e + sqrt(2)(e + d)`, for the target's surface error `e` and the program's rounding `d`
  (up to 0.0007 mm at 3 decimals): about 0.0031 mm for a default CadQuery mesh. The
  default 0.001 mm leaves those cells uncertain, and the refusal names the value for your
  target. Set it no deeper than the part may be cut, for example
  `MaterialCheck(target, options=camlib.material.Options(gouge_tolerance_mm=0.005))`.
- A definite gouge (a cut deeper than the tolerance) is refused with where, how deep and
  which moves. It is fixed in the job, never by a tolerance or an acceptance.
- The one exception is named in the refusal itself. On a control whose words are coarser
  than the gouge tolerance (0.0001 in is 0.00254 mm, so a posted point is up to 0.0022 mm
  from its planned one), a floor on the part's surface can be posted lower than the
  tolerance by rounding alone. The refusal then gives the control's resolution and the
  `gouge_tolerance_mm` that decides it.
- A lathe setup's material check runs with every operation, so `job.post_nc` reports it
  too (`program.material`).

## More than one tool

The job above uses one tool, so the tip simply starts where the machine is.
With several tools the planner must start each new tool where the machine's
tool change really leaves it, and the machine and the setup must say the same
thing. Choose the pair that matches your controller:

| Machine (`tool_change_position_mode`) | Setup (`Setup(tool_change=...)`) |
|---|---|
| `"table"`: each `ToolSetting.position_after_mm` is the tip after its change | `ToolChangeTable.from_machine(machine)` |
| `"z_home"`: M6 sends the gauge line to `tool_change_home_z_mm`, XY stays | `ToolChangePosition(gauge_z_mm=<home Z minus work offset Z>)` |
| `"preserve_tip"`: the tip stays where it was | `None` (the default) |
| `"preserve_spindle"`: no axis moves, so the spindle gauge line stays where it was | `ToolChangeInPlace()` |

```python
from camlib import Drill, Drilling, ToolChangeTable

drill = ToolAssembly("drill5", Drill("drill5", diameter=5, point_angle=118,
                     flute_length=20, overall_length=60, shank_diameter=5), 40, 80,
                     (HolderSection(40, 80, 10, 10),))
holes = Drilling("holes", drill, ((10, 10), (30, 20)), 4.0, 15,
                 feed_mm_min=150, retract_feed_mm_min=600, spindle_rpm=6000,
                 coolant="flood", tool_number=2, length_register=2)

# Where the machine's tool change leaves each tool, measured on your machine
# (here: the gauge line 100 mm above the work origin, over X0 Y0).
machine = Machine("My mill", (
    ToolSetting.for_tool(mill, number=1, length_register=1,
                         position_after_mm=(0, 0, 100 - mill.gauge_length_mm)),
    ToolSetting.for_tool(drill, number=2, length_register=2,
                         position_after_mm=(0, 0, 100 - drill.gauge_length_mm)),
    ), **machine_settings, tool_change_position_mode="table")

setup = Setup("top", stock=stock, tools=(mill, drill),
              operations=(face, pocket, holes), initial_position_mm=(0, 0, 15),
              tool_change=ToolChangeTable.from_machine(machine))
```

`machine_settings` stands for the dialect, units, limits and capabilities of
step 5, and `stock` for the `StockSpec` of step 4. `job.post` and `job.post_nc` refuse a
setup that disagrees with the machine before planning, naming the tool, both poses and
the setup to declare. Each posted tool change is also decoded and checked against the plan.

**When no axis moves at a tool change** (`"preserve_spindle"`), the new tool's tip is the
old tip moved along Z by the old gauge length minus the new one: after a 75 mm tool, a
115 mm tool reaches 40 mm further down. The planner starts the new tool there, and the
stock, fixture and machine-travel checks and the posted-program check all use
that pose. An operation whose longer tool would arrive below its clearance
height (in or close above the part) is refused, naming the change: state a
retract before the change, retract higher by hand, or put the longer tool
first. `ToolChangeInPlace(retract_gauge_z_mm=150)` states the retract once
for the setup: before every tool change the old tool goes straight up at
rapid until the spindle gauge line is at work Z 150, as an ordinary checked
and posted move, and the new tool starts with its tip at 150 less its gauge
length. No retract height is assumed when you give none. The first
tool starts at the setup's `initial_position_mm`. This is what a LinuxCNC
machine does when its `M6` is not configured to move (see
[Posts](posts.md#linuxcnc-tool-changes)); declare it only if yours behaves so.

## Where the program ends

A program ends where its last operation retracted to: above the part, over
the last cut. To end with the spindle clear of the work and the table where
you want it, say where:

```python
from camlib import EndPosition

setup = Setup("top", stock=stock, tools=(mill, drill),
              operations=(face, pocket, holes), initial_position_mm=(0, 0, 15),
              # Gauge line 150 mm above the work origin, then over X-20 Y120.
              end_position=EndPosition(gauge_z_mm=150, xy_mm=(-20, 120)))
```

After the last operation the tool goes straight up at rapid until the spindle
gauge line is at `gauge_z_mm`, then at rapid to `xy_mm` (leave it out to keep
X and Y). Both moves are planned, checked against stock, fixtures and machine
travel, posted before the spindle and coolant stop, and decoded like every
other move. camlib assumes no end position.

The next part begins from there. A program that ends low beside a taller blank or a
clamp goes through it as it is run again, which its release
[finds](posts.md#run-again-for-the-next-part). Lathe setups end at their turret index
position (`initial_position_mm`) and take no end position.

## Stock from a mesh, and back

A job can start from any stock solid instead of a box: a casting, a
pre-machined or sawn blank, or the stock an earlier setup finished with. Give
it as a closed triangle mesh in the job's frame:

```python
from camlib.simulation import StockMesh, StockSpec

blank = StockMesh(vertices, triangles)           # or StockMesh.from_triangles(...)
stock = StockSpec.from_mesh(blank, cell_size_mm=0.25)   # grid over the mesh's bounds
```

The mesh must be closed and consistently oriented (every triangle
counter-clockwise seen from outside); an open or inside-out mesh is refused
with the reason. `camlib.cadquery.export_stock_mesh(solid)` gives one for a
CadQuery solid with planar faces (curved faces are refused: their facets can
cut inside the real stock).

The milling stock of this page, `StockSpec`, is a height field (see
[ARCHITECTURE.md](ARCHITECTURE.md)), so
the mesh is converted conservatively: each cell may hold material up to the
highest point of the mesh above it, and is certain only where its whole column
is solid from the box's bottom up. Undercuts and voids count as possible
material, never as air, so checks never miss stock. Rest machining (for example
`RestPocket`) reads that stock and skips strokes in the air above a lower step.
Facing and profiles still plan from the box top and may cut air there; that is
safe but slower.

The stock a run finishes with comes back as a mesh, for the next setup:

```python
finished = player.state.stock_mesh()   # or run.states["top"].stock_mesh() of job.regenerate()
print(finished.approximation)          # how it differs from the real stock
# Turn it over into the second setup's frame (a rigid turn; mirrors are refused).
turned = finished.transformed(((1, 0, 0), (0, -1, 0), (0, 0, -1)), (0, 30, 10))
second_stock = StockSpec.from_mesh(turned, cell_size_mm=0.25)
```

That mesh is **approximate**: each cell is a solid column up to the highest
material that may remain over it. It contains all the material that may
remain, plus anything below it in each column and up to one cell of removed
material beside walls. Beside it, `finished.certain` is the solid of what
certainly remains, and it turns and moves with the mesh. A stock made from the
two never holds less than may be there, which is what collision and contact
checks read, and never claims as certain what the earlier setup may have cut,
which is what comparing with the part reads. It is conservative stock for a
later setup, not a measured part. Read back on the same grid (rough, heat
treat, finish), it gives the same stock again.

Turn the part with the same rotation and offset. A setup whose part (its
`MaterialCheck` target) does not lie within its stock is refused before any
move is planned (#546): the message says where the part leaves the stock and
by how much (`the part is 5 mm past its +Y side`, or the stock's hole or
cavity where the part is solid), so a part frame that does not match the
stock's turn, or a work zero on the wrong corner, is caught before it machines
material that is not there.

To cut one part from several sides without handing stock over yourself, give the
stock to the job: [several setups on one stock](operations/setups.md).

## Arcs and output precision

`Machine(decimals=...)` is the number of decimals your controller reads: 3 in mm and 4
in inches on FANUC and Haas class controls. Some arcs cannot be written *exactly*
(equal start and end radius) on that grid; the pocket above has some. Without a policy
camlib stops with an error naming the arc instead of emitting a slightly wrong circle.
Choose one:

- `lowering=LoweringOptions(native_arcs=True)` (used above, recommended): keep
  every exactly representable arc as G2/G3 and write only the others as checked
  line segments, like the "linearize" fallback of commercial post processors.
  `run.status()["posting"]["arc_output"]` reports how many arcs took each form
  and why.
- `Machine(..., decimals=4)` if your controller accepts that precision.
- `lowering=LoweringOptions()`: all curves as checked line segments.

## Next

- [Operations](operations.md): every operation, its parameters and limits.
- [Postprocessors](posts.md): machines, controllers and writing your own post.
- [Machine checking](machine.md): declare the machine, so that a program can be released.
- [Turning](operations/turning.md): a lathe setup is an ordinary `Setup` with
  `turning=camlib.TurningSetup(...)`, and records, plays back, posts and exports through
  these same calls.
- [Multi-axis guide](multi-axis-guide.md): tilted setups, work round a rotary
  axis, swarf and five-axis finishing, and declaring the machine for them.
- [Capabilities and limits](library-capabilities.md).
