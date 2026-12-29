# Operations

Every operation camlib plans, one line each, linked to its page. An operation is
an immutable Python object: build it with keyword arguments, put it in a `Setup`,
and the engine plans it. All of them are exported from `camlib`. Units are mm,
mm/min, rpm and degrees; Z values are absolute.

New here? Start with [Getting started](getting-started.md). What several
operations have in common (heights, feeds, limits, ramps, deep walls) is on
[Settings every operation shares](operations/common.md).

## Milling with the tool along Z

| Operation | What it does |
| --- | --- |
| [`Facing`](operations/facing-and-pockets.md#facing-facing) | Faces the whole top of rectangular stock |
| [`Pocket`](operations/facing-and-pockets.md#pocket-pocket-restpocket) | Clears an area with walls and islands in rows, then along the walls |
| [`RestPocket`](operations/facing-and-pockets.md#pocket-pocket-restpocket) | Clears what earlier operations left in a pocket |
| [`AdaptivePocket`](operations/facing-and-pockets.md#adaptive-pocket-adaptivepocket) | Clears a pocket at a bounded radial engagement |
| [`Roughing`](operations/roughing.md#3d-roughing-roughing-restroughing) | Clears in layers above a mesh part: raster, offset or adaptive |
| [`RestRoughing`](operations/roughing.md#3d-roughing-roughing-restroughing) | The same, only where earlier operations left stock |
| [`Contour`](operations/contours-and-slots.md#contour-contour) | Cuts along a part's walls: leads, tabs, wear compensation, ramp entry |
| [`TrochoidalSlot`](operations/contours-and-slots.md#trochoidal-slot-trochoidalslot) | A straight or curved slot at bounded engagement |
| [`Undercut`](operations/contours-and-slots.md#undercut-undercut) | T-slots, keyseats, dovetails and lollipop grooves under material |
| [`Chamfer`](operations/edges.md#chamfer-chamfer) | Chamfers the top edges of a planar region |
| [`Deburr`](operations/edges.md#deburr-deburr) | Breaks the edges of a finished part mesh |
| [`VCarve`](operations/engraving.md#v-carve-vcarve) | Carves letters and logos with sharp corners |
| [`v_carve_flat_bottom`](operations/engraving.md#v-carve-vcarve) | Carves wide letters with a V bit and clears their floor with a flat mill |
| [`Trace`](operations/engraving.md#trace--engrave-trace) | Follows a line at depth, on it or beside it |
| [`mondrian_trace`](operations/engraving.md#perfect-mondrian-partition-panel-mondrian_trace-mondrian_mark) | Engraves a panel of 42 equal-area rectangles |
| [`SuppliedToolpath`](operations/supplied-toolpath.md) | Runs moves planned elsewhere through the same checks |

## Holes and threads

| Operation | What it does |
| --- | --- |
| [`Drilling`](operations/holes.md#drilling-drilling) | Drills, pecks and spots, with canned cycles where the machine has them |
| [`DrillingSequence`](drilling-preparation.md) | Orders a spot, a pilot and a drill as ordinary drilling operations |
| [`Bore`](operations/holes.md#bore-milling-bore) | Mills round holes on a helix |
| [`Reaming`](operations/holes.md#reaming-and-boring-reaming) | Reams, bores and fine-bores an open pilot hole |
| [`Tapping`](operations/holes.md#tapping-tapping) | Rigid tapping, right or left hand |
| [`ThreadMilling`](operations/holes.md#thread-milling-threadmilling) | Mills internal and external threads |

## Surface finishing, tool along Z

| Operation | What it does |
| --- | --- |
| [`Parallel`](operations/surface-finishing.md#parallel-finishing-parallel) | Straight rows over a mesh |
| [`Waterline`](operations/waterline.md) | Contours at constant height, or one continuous descent, on steep walls |
| [`steep_and_shallow`](operations/surface-finishing.md#slope-limits-and-steep-and-shallow) | Waterline on the steep part with rows or a spiral on the rest |
| [`Flat`](operations/surface-finishing.md#flat-area-finishing-flat) | Horizontal faces at their exact heights |
| [`Spiral`](operations/surface-finishing.md#spiral-radial-and-project-finishing-spiral-radial-project) | One spiral over the surface |
| [`Radial`](operations/surface-finishing.md#spiral-radial-and-project-finishing-spiral-radial-project) | Spokes from a centre |
| [`Project`](operations/surface-finishing.md#spiral-radial-and-project-finishing-spiral-radial-project) | Paths you give, dropped on the surface |
| [`Morph`](operations/surface-finishing.md#morph-and-flow-finishing-morph-flow_paths) | Passes between two guide curves |
| [`Scallop`](operations/surface-finishing.md#scallop-scallop) | Offsets of the boundary, evenly spaced along the part |
| [`Geodesic`](operations/surface-finishing.md#geodesic-geodesic) | Passes at exact constant distance along the surface |
| [`Pencil`](operations/surface-finishing.md#pencil-pencil) | Along inside corners and valleys |

## Three to five axes

| Operation | What it does |
| --- | --- |
| [`Wrap`](operations/rotary.md#wrapped-work-wrap) | A flat drawing cut on a cylinder |
| [`RotaryRoughing`](operations/rotary.md#rotary-roughing-rotaryroughing) | Clears a mesh round an axis |
| [`RotaryFinishing`](operations/rotary.md#rotary-finishing-rotaryfinishing) | Finishes a mesh round an axis |
| [`MultiaxisFinish`](operations/five-axis.md#five-axis-finishing-multiaxisfinish-multiaxiscontour) | Finishes curved faces while the tool axis turns |
| [`MultiaxisContour`](operations/five-axis.md#along-an-edge-multiaxiscontour) | Follows an edge or a curve on a face, or engraves it square to the face |
| [`Swarf`](operations/five-axis.md#swarf-milling-swarf) | Cuts ruled walls with the side of the cutter |

## Turning

| Operation | What it does |
| --- | --- |
| [`TurnFace`](operations/turning-operations.md#facing-turnface) | Faces the front |
| [`TurnRough`](operations/turning-operations.md#roughing-turnrough) | Roughs the outside in axial passes |
| [`TurnFinish`](operations/turning-operations.md#finishing-turnfinish) | Finishes the outside profile |
| [`TurnBoreRough`](operations/turning-operations.md#boring-turnborerough-turnborefinish) | Roughs an open bore |
| [`TurnBoreFinish`](operations/turning-operations.md#boring-turnborerough-turnborefinish) | Finishes a bore |
| [`TurnDrill`](operations/turning-operations.md#drilling-on-the-axis-turndrill) | Drills or spots on the axis |
| [`TurnGroove`](operations/turning-operations.md#grooving-and-parting-off-turngroove-turnpartoff) | Outside and inside grooves |
| [`TurnPartOff`](operations/turning-operations.md#grooving-and-parting-off-turngroove-turnpartoff) | Parts the work off |
| [`TurnFaceGroove`](operations/turning-operations.md#face-grooving-turnfacegroove) | A ring in the front face |
| [`TurnThread`](operations/turning-operations.md#threading-turnthread) | Single-point threads, outside and inside |

## Mill-turn

| Operation | What it does |
| --- | --- |
| [`Mill`](mill-turn.md#where-an-operation-runs) | Runs a milling operation with a live tool, on the face or the diameter |
| [`CentrelinePasses`](mill-turn.md#where-an-operation-runs) | Keyways and narrow flats without a Y axis |

## Plasma and laser

| Operation | What it does |
| --- | --- |
| [`ThermalCut`](operations/sheet-cutting.md#plasma-and-laser-cutting-thermalcut) | Cuts sheet parts: kerf, leads, order, micro-joints, common lines, laser power |
| [`BevelCut`](operations/bevel-cutting.md) | V, A, Y, X and K weld preparations on a tilting head |
| [`ThermalMark`](operations/marking.md) | Marks part numbers and lines before the cut |
| [`mondrian_mark`](operations/engraving.md#perfect-mondrian-partition-panel-mondrian_trace-mondrian_mark) | Marks the Mondrian panel on sheet |

## Probing and tool setting

| Operation | What it does |
| --- | --- |
| [`ProbeSurface`](operations/probing.md) | One face, square to an axis |
| [`ProbeOutsideCorner`](operations/probing.md) | An outside corner |
| [`ProbeInsideCorner`](operations/probing.md) | An inside corner |
| [`ProbeBore`](operations/probing.md) | The centre of a bore |
| [`ProbeBoss`](operations/probing.md) | The centre of a boss |
| [`ProbePocket`](operations/probing.md) | The middle between two walls |
| [`ProbeWeb`](operations/probing.md) | The middle of a web |
| [`ToolSetLength`](operations/probing.md) | A tool's length on a tool setter |
| [`ToolSetDiameter`](operations/probing.md) | A tool's diameter on a tool setter |

## Not supported

- More than two rotary joints.
- Supplied toolpaths for turning, for plasma or laser cutting, or with a tool that
  turns: [`SuppliedToolpath`](operations/supplied-toolpath.md) is three-axis
  milling, the tool along its setup's Z.
- Surfaces that cannot be reached from above, with the finishing operations that
  keep the tool along the setup's Z (`Parallel`, `Waterline`, `Scallop` and the
  rest). They see the part as a height map. Finish such a face from a tilted
  setup, or with `MultiaxisFinish`.
- Undercuts on height-field stock. They need tri-dexel stock (`DexelStockSpec`),
  with `Undercut` or a finishing pass whose tool leans.

[Capabilities and limits](library-capabilities.md) has the rest.

## Pages

| Page | What is on it |
| --- | --- |
| <a id="common-parameters"></a><a id="machining-limits-avoid-areas-and-containment"></a><a id="deeper-than-the-flutes"></a><a id="ramp-entry-rampentry"></a><a id="surface-mesh-inputs"></a>[Settings every operation shares](operations/common.md) | heights, feeds, registers, avoid areas and containment, depth beyond the flutes, `RampEntry`, surface meshes |
| <a id="tools"></a><a id="barrel-and-tapered-ball-cutters"></a><a id="speeds-and-feeds"></a>[Milling and beam tools](operations/tools.md) | cutters, tool assemblies, holders, speeds and feeds |
| <a id="facing-facing"></a><a id="facing-round-limits"></a><a id="pocket-pocket-restpocket"></a><a id="adaptive-pocket-adaptivepocket"></a>[Facing and pockets](operations/facing-and-pockets.md) | `Facing`, `Pocket`, `RestPocket`, `AdaptivePocket` |
| <a id="3d-roughing-roughing-restroughing"></a>[3D roughing](operations/roughing.md) | `Roughing`, `RestRoughing` and their clearing strategies |
| <a id="contour-contour"></a><a id="a-mesh-parts-outline-enginesilhouette_region"></a><a id="trochoidal-slot-trochoidalslot"></a><a id="finishing-the-walls"></a><a id="undercut-undercut"></a>[Contours, slots and undercuts](operations/contours-and-slots.md) | `Contour`, a mesh's outline, `TrochoidalSlot`, `Undercut` |
| <a id="drilling-drilling"></a><a id="optional-hole-ordering"></a><a id="r-plane-travel-and-decreasing-pecks"></a><a id="depths-and-cycles"></a><a id="the-r-plane"></a><a id="bore-milling-bore"></a><a id="reaming-and-boring-reaming"></a><a id="fine-boring"></a><a id="tapping-tapping"></a><a id="thread-milling-threadmilling"></a>[Holes and threads](operations/holes.md) | `Drilling`, `Bore`, `Reaming`, `Tapping`, `ThreadMilling` |
| <a id="v-carve-vcarve"></a><a id="trace--engrave-trace"></a><a id="ramp-down-around-closed-paths-entryrampentryangle_deg"></a><a id="cutter-on-one-side-of-an-open-path-side_offset"></a><a id="perfect-mondrian-partition-panel-mondrian_trace-mondrian_mark"></a>[Engraving](operations/engraving.md) | `VCarve`, `Trace`, the Mondrian panel |
| <a id="chamfer-chamfer"></a><a id="deburr-deburr"></a>[Chamfers and deburring](operations/edges.md) | `Chamfer`, `Deburr` |
| <a id="parallel-finishing-parallel"></a><a id="morph-and-flow-finishing-morph-flow_paths"></a><a id="flat-area-finishing-flat"></a><a id="spiral-radial-and-project-finishing-spiral-radial-project"></a><a id="scallop-scallop"></a><a id="geodesic-geodesic"></a><a id="pencil-pencil"></a><a id="rest-finishing"></a><a id="slope-limits-and-steep-and-shallow"></a>[Surface finishing](operations/surface-finishing.md) | rows, spirals, scallop, geodesic, pencil, flat areas, steep and shallow |
| <a id="waterline-finishing-waterline"></a>[Waterline finishing](operations/waterline.md) | `Waterline` |
| <a id="supplied-toolpath-suppliedtoolpath"></a>[Supplied toolpath](operations/supplied-toolpath.md) | `SuppliedToolpath` |
| <a id="several-setups-on-one-stock"></a><a id="by-hand-or-on-a-rotary-table-31"></a><a id="on-two-rotary-axes-32"></a><a id="what-is-refused-and-when"></a><a id="programs"></a>[Several setups on one stock](operations/setups.md) | 3+1 and 3+2, by hand or on rotary axes |
| <a id="round-a-rotary-axis-wrap-rotaryroughing-rotaryfinishing"></a><a id="wrapped-work-wrap"></a><a id="rotary-roughing-rotaryroughing"></a><a id="rotary-finishing-rotaryfinishing"></a>[Work round a rotary axis](operations/rotary.md) | `Wrap`, `RotaryRoughing`, `RotaryFinishing` |
| <a id="swarf-milling-swarf"></a><a id="five-axis-finishing-multiaxisfinish-multiaxiscontour"></a><a id="the-surface"></a><a id="choosing-the-axis"></a><a id="choosing-the-passes"></a><a id="what-is-proven-and-what-is-left"></a><a id="along-an-edge-multiaxiscontour"></a><a id="engraving-and-v-grooves-depth_mm"></a>[Five-axis milling](operations/five-axis.md) | `MultiaxisFinish`, `MultiaxisContour`, `Swarf` |
| <a id="turning-lathe-a-lathe-setup"></a>[Turning](operations/turning.md) | the lathe setup, its checks, its program |
| [Turning operations](operations/turning-operations.md) | `TurnFace` to `TurnThread` |
| <a id="tool-bodies-from-a-model"></a><a id="turning-insert-premises"></a>[Turning tools](operations/turning-tools.md) | inserts, holders, boring bars, seats, tolerances, models |
| <a id="lathe-tool-changes"></a><a id="the-carriage-kept-within-a-stated-bound"></a><a id="a-machine-position-within-a-stated-bound"></a><a id="the-first-tool-on-the-next-part"></a>[Lathe tool changes](operations/turning-tool-changes.md) | what the machine does at a `T` word |
| <a id="second-chucking"></a>[Second chucking](operations/second-chucking.md) | turning a part end for end |
| <a id="plasma-and-laser-cutting-thermalcut"></a><a id="common-line-cutting"></a><a id="laser-power-per-feature-corner-ramps-and-fly-cutting"></a><a id="edge-starts-experimental-controller-support-pending"></a>[Plasma and laser cutting](operations/sheet-cutting.md) | `ThermalCut` |
| <a id="plasma-and-laser-bevel-cutting-bevelcut"></a>[Plasma and laser bevel cutting](operations/bevel-cutting.md) | `BevelCut` |
| <a id="plasma-and-laser-marking-thermalmark"></a>[Plasma and laser marking](operations/marking.md) | `ThermalMark` |
| [Probing and tool setting](operations/probing.md) | `Probe...`, `ToolSetLength`, `ToolSetDiameter` |
| <a id="mill-turn-live-tools-on-a-lathe"></a>[Mill-turn](mill-turn.md) | live tools and a C axis on a lathe |
