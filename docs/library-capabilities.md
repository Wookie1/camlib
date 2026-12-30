# Capabilities and limits

What camlib does, what it checks, and where its responsibility ends. The
operations themselves are listed, a line each, in [Operations](operations.md).

No post has been proven on a real machine.

## What goes in, what comes out

You supply a job: stock, a work frame, tool assemblies, and an ordered list of
operations. Geometry is planar regions, hole centres, triangle meshes with a stated
error, or turned profiles, written directly or taken
[from CadQuery solids](cad-input.md). A solid alone does not choose operations,
tools or workholding. You do.

camlib gives back:

- typed motion (lines, arcs, helices) with its operation and tool;
- the stock each move removes, streamed with it, and the finished stock as a closed
  mesh (approximate, containing all remaining material);
- check results for each move;
- G-code through a Python postprocessor.

It never connects to a machine.

## What it does not do

**Machines**

- More than two rotary joints, or a tool changer or tailstock as a joint.
- Tell whether the declaration is right. Axis centres, directions, offsets, tool lengths
  and fixtures are taken as declared ([premises](machine.md#limits-and-external-premises)).
- Servo lag, controller blending, tool deflection and breakage.

**Milling**

- A tool that leans or turns on height-field stock. It needs `DexelStockSpec`.
- Undercuts on height-field stock.
- Avoid areas and containment of a setup for `Swarf`, `MultiaxisFinish`,
  `MultiaxisContour`, `Wrap`, `RotaryRoughing` and `RotaryFinishing`: they are regions
  of the XY plane and are refused. Limits drawn in a wrapped operation's own plane
  belong to that operation. Put clamps into `part=` or the machine's bodies.
- Supplied toolpaths whose tool turns, or for turning, plasma and laser: the tool of a
  [`SuppliedToolpath`](operations/supplied-toolpath.md) stands along the setup's Z.
- Adaptive clearing and contour tabs with
  [indexable mills](indexable-geometry.md).

**Jobs on shared stock and machines with rotary joints**

- Lathe setups, declared blanks (`InitialStock`) and the regeneration cache on a stock that
  setups share. Tri-dexel runs take no regeneration cache.
- Feed scheduling (`schedule_post_feeds`), and with it
  [recipe comparison](planning.md).
- Probing with a rotary axis away from 0.

**Turning and mill-turn**

- Holding in a bore, a collet on a taper, soft jaws on a contour, a tailstock, a steady
  rest, or a sub-spindle transfer, in a [second chucking](operations/second-chucking.md).
- A lathe that cuts at negative X.
- Wear compensation for live tools, a sub-spindle and a second turret, in
  [mill-turn](mill-turn.md#not-covered).

**Plasma and laser**

- Parts that tip up after they are cut free: plan travel heights for them.
- With [bevels](operations/bevel-cutting.md): common lines, bridges, micro-joints, chains,
  nesting room for the bevel, and leads kept off chosen edges.
- The densest [nest](nesting.md#limits): it is a heuristic.

**Posting without Python**

- [Rust posting](posts.md#posting-without-python-rust-webassembly) of lathe setups, of a head
  that swivels, of a tool that turns while it cuts, and of any rotary mode but `joints`. Of the controller posts, Haas NGC 2020,
  Makera Carvera, FANUC 0i-MB and LNC M5800 / SYIL X7 (`lnc_x7`) run in Rust; the others are Python.

Unsupported tool and operation combinations and impossible dimensions are refused
before any motion.

## Linking and heights

- Every operation starts and ends at `clearance_z_mm`, travels at
  `retract_z_mm` and changes from rapid to feed at `feed_z_mm` (stock top <
  feed ≤ retract ≤ clearance), so rapids at these heights cannot touch stock.
- Straight-up retracts are rapids by default. Each is proven clear from where
  the cut left the tool and by the stock's whole-cell bounds, so a lift beside
  a wall it just cut feeds through the stock beside it, to the highest
  whole-cell bound within reach of the tool, and rapids from there
  (`Setup(rapid_retracts=False)` keeps them all fed). A tool that leans or
  goes round the part leaves along its own axis the same way, by the stock's
  rays.
- Pocket links stay at depth only through stock proven cleared, when faster
  than leaving, or up to `max_stay_down_mm`.
- `Setup(tool_change=ToolChangePosition(...))`, `ToolChangeTable(...)` or
  `ToolChangeInPlace()` declares where a new tool arrives (M6 to Z home, each
  tool's table pose, or the spindle staying where it was);
  its first move is checked like any rapid, and posting refuses a setup that
  disagrees with the machine.
- `Setup(end_position=EndPosition(gauge_z_mm=..., xy_mm=...))` ends a milling
  program at a stated position: a Z rapid to the gauge height, then an XY
  rapid, checked, posted and decoded like any move; none is assumed.
- `ToolChangeInPlace(retract_gauge_z_mm=...)` plans a Z retract to a stated
  spindle gauge height before every tool change in place, as an ordinary
  checked, posted and decoded rapid; no retract is assumed without it.
- Avoid areas and containment regions apply to every operation and to every
  rapid and link.

## Geometry

- Planar regions keep exact arcs where possible. Offsets and booleans report
  their approximation error.
- Before an offset that shrinks the machinable area, boundaries are simplified
  conservatively (at most 0.002 mm, only ever shrinking the machinable area)
  so that dense, noisy outlines from tessellated CAD or mesh slices offset
  correctly. Arcs too shallow to matter that bulge out of the area (the
  micro-arcs a faceted shadow grown with round joins has at every corner) are
  taken as their chords first, so such outlines are simplified too. The
  amount used is reported and added to the error budget.
- Every pocket/roughing tool-centre path is checked against the **original**
  boundary before motion is produced; a construction error fails the operation.
- 3D surfaces are treated as a part seen from above (a height map with a
  protected base). Parallel and waterline finishing complement each other;
  neither guarantees every surface is reachable. Sharp valleys, steep walls and
  tool size leave material, which remaining-stock reports show.

## Stock simulation

Height-field stock (`StockSpec`) is a grid of columns with lower/upper height bounds. It models top-down
removal well and reports removed and remaining volume as bounds. It cannot
represent overhangs or enclosed voids. Cell size is independent of machining
tolerance. Display meshes are approximations, never evidence.

Stock given as a mesh (`StockSpec.from_mesh`) is converted conservatively:
each cell's upper bound is the highest point of the mesh over it, and material
is certain only where the column is solid from the box's bottom up, so an
undercut or void counts as possible material. A box given as a mesh is the
same stock as the box. `StockState.stock_mesh()` returns the stock as a closed
mesh of each cell's upper bound; it contains all the material that may remain
and says that it is approximate. Its `certain` solid is the mesh of each cell's
lower bound, and a stock made from the mesh takes its lower bounds from that.
A tri-dexel run's `DexelStockState.stock_mesh()` gives the same of its height
view, with undercuts filled.

Milling setups can use tri-dexel stock instead (`DexelStockSpec`): three grids
of rays along X, Y and Z, each holding its possible and certain material as
intervals. It represents undercuts (a T-slot under a slot, material below
empty space) and resolves walls along the rays across them. The engine sweeps
a tool along any axis through it, fixed or turning during the move
(`DexelStock::preview_sweep_pose`), within `SweepOptions.axis_error_mm`, and
gives an indexed setup the stock's heights along its own Z
(`DexelStock::setup_view`): a setup may cut it from any direction
([several setups on one stock](operations/setups.md)). Planners
and height-field checks read the run's height view (a valid height-field
bound of the same material), so three-axis jobs plan the same toolpaths on
either stock; the rays decide stock contact the height view leaves
uncertain. It starts as its box, as a round bar
(`DexelStockSpec.round_bar`) or as any closed mesh
(`DexelStockSpec.from_mesh`: a casting, a forging, a pre-machined blank), whose
undercuts, holes and voids it keeps; what is removed is counted from that blank. Tri-dexel runs take no regeneration cache. Memory and time
against the height field are in [Tri-dexel benchmarks](benchmarks-dexel.md).

## Checks

Configured checks examine every line/arc/helix continuously (not just its
endpoints) against:

- the evolving stock (rapids must not touch it),
- fixtures (`Prism(role="fixture")`) and protected parts
  (`Prism(role="protected_target")`),
- cutter, shank and holder geometry,
- declared machine travel (one tip box, or the gauge line's travel with each
  tool checked at its own gauge length) and feed limits. Planned moves and
  the decoded words of the posted program are compared with travel by
  [one rule](python.md#the-travel-rule): a position on a limit is inside, a
  declared end is exact.

Also available:

- **Material checks** (`MaterialCheck(target, after_operation=...)`): the
  actual stock after an operation (or at the end) against the part, reporting
  gouges and remaining material. Every motion of the run is also proven
  against the part (surface or prismatic target), so cells along walls the tool ran
  tangent to are decided when `Options(comparison_tolerance_mm=...)` exceeds
  the mesh's surface error and the program's resolution (for example 0.005 mm
  at 3 decimals); the material record's `sweep_proof` says which motions were
  proven and which cells they decide. A stream resumed from its producer's
  checkpoint keeps that proof. The check's work budgets grow with the stock
  grid unless set; an incomplete check names the budget that stopped it.
- **Machine dynamics** (`MachineLimits`, `Machine.max_normal_accel_mm_s2`,
  `max_axis_feed_mm_min`): curve feeds that need more acceleration or axis
  speed than declared are reported; with a `MotionPolicy` the program can be
  time-estimated and its feeds scheduled (`Machine.schedule`,
  `schedule_post_feeds`).
- **Operation reports**: each operation reports what it did and what it
  left (remaining-stock estimates, dropped lengths, construction errors,
  link lengths).

Results are reported per move as clear, violation or uncertain. Anything not
configured is listed as not checked: the overall status is always
`"partial"`, never a blanket certificate. Checks report findings per move
while the run continues; exporting the machine-ready program (`job.post_nc`,
`run.export`) refuses it while any violation or uncertain result remains,
unless that kind is accepted on purpose (`accept={"uncertain"}`), and lists
the checks that were not configured. Machine checking is required by default;
missing coverage needs explicit `accept={"unchecked_machine"}`. A
[declared machine model](machine.md) checks head/table kinematics, bodies that
turn with declared rotary joints, convex
mesh fixtures, lathe equipment, machine-axis travel, rapid envelopes and
complete declared indexing routes against actual decoded output. Lathe
part/stock checks always run:
each move against the part, bore, chuck and stock as it is planned or
replayed, and the stock against the part (material) after each operation.

The checks of the finished part (`SolidCheck`, `Job(part=...)`, a surface
`MaterialCheck`) allow a [swarf](operations/five-axis.md#swarf-milling-swarf) pass the
deviation it was certified with, on its own walls alone, and say so.

## Streaming, replay and reuse

Motion and stock stream together with bounded buffers. A run can be paused,
cancelled, sped up and sought. Dwells, cycles, spindle stops and compensation stream
with the motion. A job reuses unchanged operations (`RegenerationCache`, size-bounded)
and recomputes what a change affects, by the dependencies between operations
(`OperationNode(depends_on=...)`) and source identities (`CadSource`). A finished run can
be [saved and reopened](persistence.md), and a posted program replayed from its decoded
G-code.

## Tolerances

All dimensions are mm. Manufacturing budgets are separate from numerical guards:

| Setting | Default |
| --- | --- |
| Posted path deviation (`Machine.tolerance_mm`) | 0.01 mm |
| Curve-to-line chord (`LoweringOptions.chord_tolerance_mm`) | 0.0025 mm |
| CAD source approximation | 0.005 mm |
| Parallel finishing path error / safety margin | 0.005 / 0.005 mm |
| Waterline contour error / safety margin | 0.01 / 0.005 mm |
| Boundary and rest budgets | 0.01 mm |
| Boundary simplification before erosion | 0.002 mm (conservative side only) |
| Numerical geometry tolerance (`tolerance_mm`) | 0.00001 mm |

The numerical tolerance is not a machine accuracy. Source error, path error,
post rounding, stock resolution, scallop height and stock-to-leave are
different quantities; setting one does not replace another.

## Size, memory and time

There are no caps on job contents: setups, operations, tools, scene bodies,
material stages, motion and layer counts, triangles, faces, hole patterns and
stock cells are limited only by the data formats (32-bit frame lengths and
stock cell indices) and by the machine. Operation lists must be finite
collections (a list or tuple, not an endless iterator).

Transport limits bound single messages, not jobs:

| Limit | Value |
|---|---|
| Posting batch (planned source segments per check/commit) | 64 |
| Authored typed events per `consume` batch | 4096 |
| Encoded post chunk | 512 KiB |
| One operation's external inputs (JSON) | 64 KiB |
| Strings in stream frames | 65535 bytes (u16 length) |
| Stream frames | 32-bit length |

- **Memory.** Large allocations are checked against the memory actually
  available before they are made: the smaller of the operating system's free
  memory and the process's cgroup limit (containers, `systemd-run -p
  MemoryMax=`). Set `CAMLIB_MEMORY_BUDGET_BYTES` to give camlib an explicit
  budget instead. A job that would not fit fails with an error naming what was
  too large (for example a stock grid or raster stroke set) and how to shrink it.
- **Untrusted input.** Lengths read from streams and saved files are never
  allocated up front; reads grow with the bytes that actually arrive.
- **Time.** Long work is bounded by cancellation, not by work caps. Streamed
  runs of every machine type (milling, thermal cutting and lathe setups:
  `Simulation`, `RecordedRun`, posted runs) stop when closed or cancelled
  (a lathe run's planner polls it before every move); posting takes a
  `camlib.post.Cancellation`.

## Reference

FreeCAD CAM ([pinned source](https://github.com/FreeCAD/FreeCAD/tree/920d14763241267340e755f3d3b6ece8ef60fa43/src/Mod/CAM))
was used as the reference for workflow (job → tools → operations →
simulation → post). This does not claim feature parity.
