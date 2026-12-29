# Milling and beam tools, speeds and feeds

[All operations](../operations.md) · the cutters, holders and heads an operation takes, and how to work out
its speeds and feeds. Lathe tools are on [Turning tools](turning-tools.md),
cutters with inserts on [Indexable geometry](../indexable-geometry.md).

## Tools

`camlib.tools`: `EndMill`, `BallEndMill`, `BullEndMill(corner_radius=...)`,
`BarrelMill(diameter=, flank_radius=, corner_radius=, widest_height=None)` and
`TaperedBallEndMill(ball_diameter=, taper_angle=, diameter=None)`
([below](#barrel-and-tapered-ball-cutters)),
`Drill(point_angle=)`, `ChamferMill(angle=, tip_diameter=)`,
`ThreadMill(diameter=, tooth_height=, neck_diameter=, neck_length=)`,
`Tap(drill_diameter=, thread_length=, shank_diameter=)`,
`TSlotCutter(diameter=, width=, neck_diameter=, neck_length=)` and
`KeyseatCutter` (a cutting disk on a narrower neck),
`LollipopCutter(diameter=, neck_diameter=, neck_length=, cutting_length=None)`
(a sphere on a neck), `DovetailCutter(diameter=, angle=, cutting_length=)`
(widest at the tip, the flank `angle` degrees from the tip face),
`BoringBar(diameter=, bar_diameter=, reach=, insert_length=)`,
`Torch(kerf_width=, nozzle_diameter=, nozzle_length=, body_diameter=,
body_length=)` and `LaserHead` (the same, and
`power_range_percent=`, `feed_range_mm_min=`) and
`ProbeTool(ball_diameter=, stem_diameter=, stylus_length=, body_diameter=,
body_length=)` (complete assemblies). The cutter helpers take
`diameter`, `flute_length`, `overall_length`, `shank_diameter` and
`center_cutting` (a ball end mill and a drill cut at their centre unless told
otherwise), and optional `flutes`, `material`, `name`. Nothing the checks go by
is assumed: what a tool leaves unsaid is refused by name; `neck=Neck(diameter, length)`
models a reduced neck above the flutes. A
`ToolAssembly(id, cutter, stickout_mm, gauge_length_mm, holders)` adds how far
the tool sticks out of the holder, the gauge length (spindle gauge line to tip,
the length offset) and `HolderSection(z_min_mm, z_max_mm, radius_min_mm,
radius_max_mm)` cone sections above the tip, which the collision checks use.

### Barrel and tapered ball cutters

A **barrel** (circle-segment) cutter finishes a wall or a gentle surface with
the arc of its flank, whose radius is many times the tool's, so its passes can
stand far apart for the same scallop. `flank_radius` is that arc's radius,
`diameter` the cutter where it is widest, `widest_height` how far that is above
the tip and `corner_radius` the round at the tip, tangent to the flank. Two of
the forms in makers' catalogues are these numbers:

- the *general* barrel, with a flat tip inside its corner round, whose
  `flute_length` goes on past `widest_height` and narrows again;
- the *tangential* barrel, whose tip is a ball: leave `widest_height` out and
  `corner_radius` is the ball's.

A lens cutter (its large arc under the tip) and a conical barrel (its large
arc along a taper) are other profiles and are not described by them.

A **tapered ball** cutter is a ball tip tangent to a flank that widens by
`taper_angle` degrees per side. `diameter` is its widest cut; left out, it is
where the taper is at `flute_length`, at most the shank's.

Both take part in the stock, the clearance checks and the per-move gouge proof
with their own profile. They are cutters for a tilted or rotary tool axis:
the three-axis surface finishing operations refuse them by name, since they
plan with a ball, flat or bull-nose end. A barrel that narrows above its
widest height cuts under material and needs tri-dexel stock.

## A holder from its maker's model

Milling holders have the same need. A holder turns with the spindle, so the
body to check is what its model sweeps about the tool axis:
`camlib.tools.holder_sections_from_mesh(mesh, tip_mm=, axis=, stickout_mm=,
gauge_length_mm=, axial_resolution_mm=)` returns the `HolderSection`
cylinders of a `ToolAssembly` (per slice along the axis, the largest radius
the model reaches, the mesh's error added), from a mesh such as
`camlib.cadquery.step_mesh(path, max_error_mm=)` with its declared
placement (the model point of the tool tip and the unit direction of the
axis toward the spindle). A model that starts below the declared stickout,
does not span the range, is open, or contains a zero-area facet is refused.
The resulting sections use the ordinary assembly, stock and scene checks;
a mesh-derived milling holder is checked against fixtures on each move too.

## Speeds and feeds

Every operation requires `spindle_rpm` and `feed_mm_min` (and its other
feeds). To compute them from the tool maker's cutting data:

```python
from camlib.cutting import cutting_data

data = cutting_data(tool, surface_speed_m_min=200, feed_per_tooth_mm=0.05,
                    radial_engagement_mm=1.5, max_rpm=12000)
op = Pocket(..., spindle_rpm=data.spindle_rpm, feed_mm_min=data.feed_mm_min)
```

It applies n = 1000·Vc/(π·D) and vf = n·z·fz, raises fz for radial chip
thinning below 50% engagement (`chip_thinning=False` turns that off), uses the
effective diameter of a ball end mill at a shallow `axial_depth_mm`, and caps the
speed at `max_rpm` (reported as `rpm_limited`). The result (`CuttingData`) also
gives the `effective_diameter_mm` it used. camlib does not pick cutting data.

For opt-in drilling tool/rate proposals from explicit manufacturer or shop records, see [Declared drilling recommendations](../drilling-cutting-data.md). Existing operations retain the ordinary validation and export path.
