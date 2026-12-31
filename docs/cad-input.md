# Geometry from CAD

camlib takes planar regions, triangle meshes and turned profiles. With CadQuery
installed, `camlib.cadquery` makes them from solids and faces. It supports OCP
7.9.3.1 (CadQuery 2.8) and OCP 8.0.1.1 (CadQuery 2.9 development). Without it, build
the same objects yourself: nothing else in camlib needs CadQuery.

Load STEP or BREP in CadQuery first: the engine does not parse either. A solid does
not choose operations, tools or workholding. You do.

## What each function gives

- Planar regions from faces (`export_floor_region`), surface meshes from
  solids with a stated error (`export_surface_mesh`), `Roughing.from_solid`.
  The mesh of a solid is watertight: every facet edge is shared by two
  facets with identical end points, within a face and across the faces of a
  CAD edge (nodes on a CAD edge are points of the edge curve, and an edge is
  bisected in all its facets at once), with no zero-area facet. The stated
  error covers the distance between the edge curves and each face
  (`edge_weld_mm` per face in the mesh's `source`).
- `export_stock_mesh(solid)`: a planar-faced solid (blank, casting envelope) as
  a `StockMesh` for `StockSpec.from_mesh`.
- `flow_paths(face, stepover_mm=, ball_radius_mm=, ...)`: a face's parameter
  lines as XY passes for flow finishing, placed so the ball's contact (or,
  with `ball_radius_mm=None`, its centre) follows them.
- `turning_section(solid)`: the turned profile and bore of a solid of
  revolution about Z for a lathe setup (`TurningSetup.from_section`), proven axisymmetric by its volume.
- `tool_body_from_step(path, max_error_mm=, placement=, ...)` /
  `tool_body_from_shape(...)`: a turning tool's body from its maker's model
  (`TurningToolModel`), tessellated to a stated error, with a declared
  placement and a cross-check of the model's insert against the declared
  one; `step_mesh(path, max_error_mm=)` for a milling holder's envelope
  (`camlib.tools.holder_sections_from_mesh`). See
  [Tool bodies from a model](operations/turning-tools.md#tool-bodies-from-a-model).
- `flat_floors(shape)`: the upward horizontal faces, for
  [`Flat`](operations/surface-finishing.md#chosen-floors-floors).
- `export_face_surfaces(solid, faces)`: chosen faces and the rest of the solid, for
  [five-axis finishing](operations/five-axis.md#the-surface).
  `SolidSurface(solid)` meshes the solid once for several operations:
  `.mesh` is its whole surface, `.split(faces)` the same two parts of it.
- `deburr_levels(solid)` and `deburr_edges(solid)`: what
  [`Deburr`](operations/edges.md#deburr-deburr) breaks.

## Which surfaces, and how close

The CadQuery adapter exports planar faces (lines, circles, and bounded
approximations of ellipses/B-splines) and surfaces made of planes, cylinders,
cones, spheres, tori, extrusions, surfaces of revolution (with analytic,
B-spline, Bezier, or offset-curve meridians), B-spline and Bezier surfaces
(polynomial or rational, periodic, with poles, trimmed), and regular offset
surfaces over those bases.

A solid's mesh (`export_surface_mesh`) is watertight and comes with a proven
`surface_error_mm` no larger than the `max_error_mm` asked for. For a spline
face the proof is a bound on its second derivatives from the control nets of
its Bezier patches, taken over pieces of each patch no larger than the facet
in question (Filip, Magedson and Markot, "Surface algorithms using bounds on
derivatives", CAGD 3, 1986; the engine's `surface::spline_bounds`), and each
trim chord is bounded by the control polygon of the trimming curve's own
span. The mesh has about twice the facets of the kernel's own (unproven)
triangulation at the same deflection.

An edge so short that the kernel meshes it as one point (a few nanometres,
as two offsets of a spline outline leave) is one vertex of the mesh on every
face it bounds (#714); what that moves is part of the measured error.

## Offset curves and surfaces

Offset curves are exported too (#666): the edges `offset2D` leaves on a
spline wire, as trimming curves and as the basis curves of extruded walls.
An offset curve is its basis curve moved along its unit normal (in 3D, its
tangent crossed with the curve's offset direction, over its length), so its
derivatives are bounded from the basis curve's first three and the least
length of that cross product, each from the control nets of its Bezier
spans. The spans are taken from the B-spline's own poles and knots in exact
rational arithmetic, and halved where the hull of the derivative does not
keep off the origin. An extruded wall is bounded span by span of its basis
curve, and a trim chord over its own span: by its second derivative there,
or by the hull of the span's poles moved along the hull of its normals where
that is nearer. The basis curve may be a line, a circle, an ellipse, or a
B-spline or Bezier curve, polynomial or rational, in any plane; one that is
only C1 at a knot gives an offset with a corner there, bounded by its first
derivative. Refused by name: a basis curve that stops, has a cusp or a
corner (no normal there), and one whose tangent comes parallel to the offset
direction. A 30 x 20 mm spline pocket offset 2 mm takes 1.6 times the facets
of the same pocket drawn on the spline itself (2,876 against 1,830 at
0.005 mm).

Offset surfaces are exported too (#815): `G(u, v) = F(u, v) + d n(u, v)` with
exact closed-form bounds for planes, cylinders, spheres, cones and tori (refusing
degenerate or inverted radii and apex crossings), reduction to offset curves for
extrusions and 1D meridian subdivision for surfaces of revolution, and exact
rational Bezier third-derivative bounds with a proven positive lower bound on
`|F_u x F_v|` over dyadic sub-patches for B-spline and Bezier basis surfaces. A
basis surface that is only C1 along a knot line gives an offset with a crease
there, bounded by its first derivative across the crease; a C0 basis surface or
one whose normal vanishes on the face is refused by name.

## Spline solids

What the adapter does with a spline solid, and reports in the mesh's `source`:

- A face that is only C0 along a knot line (a crease, or a quadric the CAD
  system wrote as a NURBS with full-multiplicity knots), or the extrusion of
  a curve with such a knot, is divided there by the kernel into C1 faces that
  share the new edge (`faces_divided_at_c0`). The crease is then an edge of
  the mesh.
- A seam edge whose pcurves lean slightly from vertical or horizontal in UV is
  straightened on the adapter's private copy before meshing when the proven 3D
  move stays within the edge's tolerance (`seams_straightened`,
  `seam_straighten_error_mm`), charged to trim and surface error. Exact seams
  stay untouched; unstraightenable leaning seams are reported on mesher refusal.
- A sphere face that holds one of its sphere's poles (a dome or a dish modelled
  with an upright sphere) is meshed on the same sphere with its axis turned a
  quarter turn, so that neither pole nor the seam is on it
  (`sphere_poles_turned_off`, #583). At a pole the sphere's parameter lines
  meet and its mixed derivative is the radius itself, so the facets the bound
  proves there are a fan of slivers (1,244 of them, down to 1e-5 mm wide, at
  the top of an 80 mm cap), which Geodesic cannot plan over. Only the
  parametrization changes: the face is the same region of the same sphere with
  the same edges. Each edge gets a pcurve on the turned sphere, a C2 cubic
  through the exact sphere parameters of the edge's points at the edge's own
  parameters, and the bound on its distance from the edge (from the
  derivative bounds of each span, within a thousandth of `max_error_mm`)
  becomes the edge's tolerance, charged as CAD tolerance below. The face is
  checked (valid, same area, the solid valid with the same volume) before it
  replaces the original; a face with holes in it (a dome with a slot) has
  each loop run the way round that makes the same area (#599). A face that
  reaches within 10 degrees of its equator (a hemisphere) or holds both poles
  cannot be turned clear of them as it is: it is first cut along the circle
  45 degrees from each pole it holds (the face's exact section with the plane
  square to the sphere's axis, an edge of the solid like any other, checked
  by the solid's validity, volume and sphere area; `sphere_pole_caps_cut`),
  so that each pole is on a cap that is turned and the band between holds
  none. A face neither can be done to keeps its pole, and
  `sphere_poles_kept` says which face and why.
- The solid's own tolerances (`cad_topology_error_mm`, twice the largest) are
  part of the error. A solid whose tolerances alone exceed `max_error_mm` is
  refused; a loosely toleranced import needs a larger `max_error_mm`, or
  healing in the CAD system.
- If the kernel's triangulation does not match a face's trims, camlib first
  checks for self-intersecting UV trim polygons (for example at a zero-angle
  tangent cusp, #360): offending curved chords are bisected at their mid
  parameter on the real CAD edge across all incident faces
  (`cusp_trim_bisections`) so the kernel can triangulate with the extra shared
  nodes. If a mismatch remains, the whole solid is triangulated again, finer,
  then with the tolerances of the adapter's private copy tightened
  (`tolerances_tightened_for_meshing`; the error still charges the original
  ones). A face is never meshed on its own: its edges would not be shared with
  its neighbours.
- Refusals name the face (`face 12 (BSPLINE, 48.300 mm2): ...`): a surface
  with no bound (a singular or degenerate offset surface, or an unrecognized
  surface type), a face no triangulation matches, or `max_facets` exceeded.

## Memory

Memory is checked (#556) before it is spent, against what is available
(`CAMLIB_MEMORY_BUDGET_BYTES`, else the system's and the container's free
memory): the kernel's seed facets before they are read, then, from each
seed facet's own error bound, about how many facets the requested
`max_error_mm` needs (the next power of two above the bound over what the
face may spend: within 1.1x on the parts measured, quadrics over, splines
as low as 0.88x) and whether they fit, and while refining, each further
block beyond that estimate. A mesh that does not fit is refused with the
facet count, the memory and about the finest `max_error_mm` that fits,
instead of the process being killed part way. The kernel's own seed
triangulation (about 500 bytes a seed facet) is made before any of these
checks. Measured on 36 hemispherical bumps on an 80 x 80 mm plate at
`max_error_mm` 0.005 (922,260 facets, CPython 3.12, Linux): the export's
peak is 1,340 MB with 386 MB before it (it was 1,921 MB, the same facets),
so 0.002 mm (about 2.5 million facets) is refused in a 3 GB container.
