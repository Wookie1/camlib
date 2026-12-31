"""Regression tests for Issue #868: avoid per-face CadQuery subshape maps and per-face tessellation.

Verifies that CAD mesh and floor/deburr exporters avoid per-face `Shape.Edges()`, `Shape.Wires()`,
`Shape.Vertices()`, and `Shape.tessellate()` calls while preserving watertightness, outward
orientation, non-mutation of the caller's BRep, transformed locations, and error bounds.
"""

from collections import Counter
import math
import subprocess
import sys
import unittest
from unittest import mock

try:
    import cadquery as cq
    from OCP.BRepTools import BRepTools
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None
    BRepTools = None

from camlib.cadquery import (
    deburr_levels,
    export_face_surfaces,
    export_floor,
    export_floor_region,
    export_stock_mesh,
    export_surface_mesh,
    flat_floors,
)


def _signed_volume(triangles):
    total = 0.0
    for a, b, c in triangles:
        total += (
            a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])
        )
    return total / 6.0


def _open_directed_edges(triangles):
    counts = Counter()
    for a, b, c in triangles:
        for p, q in ((a, b), (b, c), (c, a)):
            counts[(p, q)] += 1
    return sum(1 for (p, q), n in counts.items() if n != 1 or counts.get((q, p), 0) != 1)


def _make_multi_face_plate(*, with_hole):
    wp = cq.Workplane("XY").box(40, 40, 12)
    if with_hole:
        wp = wp.faces(">Z").hole(6)
    base = wp.val()
    xr = [
        cq.Solid.extrudeLinear(
            cq.Wire.makePolygon(
                [
                    cq.Vector(-12, y - 0.2, 6),
                    cq.Vector(-12, y + 0.2, 6),
                    cq.Vector(-12, y, 5.8),
                    cq.Vector(-12, y - 0.2, 6),
                ]
            ),
            [],
            cq.Vector(24, 0, 0),
        )
        for y in range(-6, 7, 2)
    ]
    yr = [
        cq.Solid.extrudeLinear(
            cq.Wire.makePolygon(
                [
                    cq.Vector(x - 0.2, -12, 6),
                    cq.Vector(x + 0.2, -12, 6),
                    cq.Vector(x, -12, 5.8),
                    cq.Vector(x - 0.2, -12, 6),
                ]
            ),
            [],
            cq.Vector(0, 24, 0),
        )
        for x in range(-6, 7, 2)
    ]
    return base.cut(cq.Compound.makeCompound(xr)).cut(cq.Compound.makeCompound(yr))


def _count_face_calls(fn):
    """Run `fn()` while counting CadQuery `Shape.Edges/Wires/Vertices/tessellate` calls on `cq.Face`."""
    counts = Counter()
    orig = {name: getattr(cq.Shape, name) for name in ("Edges", "Wires", "Vertices", "tessellate")}

    def wrapped(name):
        base = orig[name]

        def call(self, *args, **kwargs):
            if isinstance(self, cq.Face):
                counts[name] += 1
            return base(self, *args, **kwargs)

        return call

    with (
        mock.patch.object(cq.Shape, "Edges", wrapped("Edges")),
        mock.patch.object(cq.Shape, "Wires", wrapped("Wires")),
        mock.patch.object(cq.Shape, "Vertices", wrapped("Vertices")),
        mock.patch.object(cq.Shape, "tessellate", wrapped("tessellate")),
    ):
        return fn(), counts


class CadAdapterLazyImportTest(unittest.TestCase):
    def test_importing_camlib_does_not_import_cadquery_or_ocp(self):
        code = (
            "import sys, camlib, camlib.cadquery, camlib._cad_surface; "
            "assert 'cadquery' not in sys.modules and 'OCP' not in sys.modules"
        )
        proc = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
        self.assertEqual(proc.returncode, 0, proc.stderr)


@unittest.skipIf(cq is None, "CadQuery is not installed")
class CadSubshapeAndPlanarTessellationTest(unittest.TestCase):
    def test_planar_surface_and_stock_mesh_avoid_per_face_tessellate_and_keep_brep_clean(self):
        solid = _make_multi_face_plate(with_hole=False).translate((13.5, -7.25, 4.0)).rotate((0, 0, 0), (0, 0, 1), 25.0)
        # Ensure caller BRep has no cached triangulation before export.
        BRepTools.Clean_s(solid.wrapped)
        self.assertFalse(BRepTools.Triangulation_s(solid.wrapped, 1e6))

        mesh, surf_counts = _count_face_calls(lambda: export_surface_mesh(solid, max_error_mm=0.008))
        self.assertEqual(surf_counts, Counter())
        self.assertFalse(BRepTools.Triangulation_s(solid.wrapped, 1e6))
        self.assertEqual(_open_directed_edges(mesh.triangles), 0)
        self.assertAlmostEqual(_signed_volume(mesh.triangles), solid.Volume(), delta=1e-4)

        stock, stock_counts = _count_face_calls(lambda: export_stock_mesh(solid))
        self.assertEqual(stock_counts, Counter())
        self.assertFalse(BRepTools.Triangulation_s(solid.wrapped, 1e6))
        verts = stock.to_dict()["vertices"]
        stock_tris = [tuple(tuple(verts[i]) for i in tri) for tri in stock.to_dict()["indices"]]
        self.assertEqual(_open_directed_edges(stock_tris), 0)
        self.assertAlmostEqual(_signed_volume(stock_tris), solid.Volume(), delta=1e-4)

    def test_planar_surface_mesh_enforces_max_facets_and_cancellation(self):
        solid = _make_multi_face_plate(with_hole=False)
        with self.assertRaisesRegex(ValueError, "max_facets"):
            export_surface_mesh(solid, max_error_mm=0.008, max_facets=10)
        with self.assertRaisesRegex(ValueError, "CAD surface export cancelled"):
            export_surface_mesh(solid, max_error_mm=0.008, cancel=lambda: True)
        with self.assertRaisesRegex(ValueError, "CAD stock export cancelled"):
            export_stock_mesh(solid, cancel=lambda: True)

    def test_a_planar_face_without_facets_is_refused_and_named(self):
        from OCP.BRep import BRep_Tool

        solid = cq.Workplane().box(10, 10, 10).val()
        triangulation = BRep_Tool.Triangulation_s

        def without_top(face, *args):
            top = cq.Face(face).Center().z > 4.9
            return None if top else triangulation(face, *args)

        for export in (export_surface_mesh, export_stock_mesh):
            with self.subTest(export=export.__name__):
                self.assertEqual(_open_directed_edges(export_surface_mesh(solid).triangles), 0)
                with mock.patch("OCP.BRep.BRep_Tool") as tool:
                    tool.Triangulation_s.side_effect = without_top
                    tool.Tolerance_s.side_effect = BRep_Tool.Tolerance_s
                    with self.assertRaisesRegex(
                        ValueError, r"no facets for a planar face of 100 mm2 round \(0, 0, 5\)"
                    ):
                        export(solid)

    def test_curved_surface_mesh_avoids_per_face_subshape_maps(self):
        solid = _make_multi_face_plate(with_hole=True)
        mesh, counts = _count_face_calls(lambda: export_surface_mesh(solid, max_error_mm=0.008))
        self.assertEqual(counts, Counter())
        self.assertEqual(_open_directed_edges(mesh.triangles), 0)
        self.assertLessEqual(mesh.surface_error_mm, 0.008)
        self.assertAlmostEqual(_signed_volume(mesh.triangles), solid.Volume(), delta=0.5)

    def test_sphere_pole_turning_avoids_per_face_wires(self):
        ball = cq.Workplane().sphere(30).translate((0, 0, -20))
        solid = cq.Workplane().box(16, 16, 20, centered=(True, True, False)).translate((0, 0, -5)).intersect(ball).val()
        mesh, counts = _count_face_calls(lambda: export_surface_mesh(solid, max_error_mm=0.005))
        self.assertEqual(counts, Counter())
        self.assertEqual(_open_directed_edges(mesh.triangles), 0)
        self.assertGreater(mesh.source.get("sphere_poles_turned_off", 0), 0)

    def test_face_surfaces_planar_and_curved_avoid_per_face_subshape_maps(self):
        for with_hole in (False, True):
            solid = _make_multi_face_plate(with_hole=with_hole)
            top = [f for f in solid.Faces() if f.geomType() == "PLANE" and abs(f.Center().z - 6.0) < 1e-3]
            self.assertGreater(len(top), 1)
            (chosen, rest), counts = _count_face_calls(
                lambda s=solid, t=top: export_face_surfaces(s, t, max_error_mm=0.008)
            )
            self.assertEqual(counts, Counter())
            self.assertIsNotNone(rest)
            self.assertEqual(_open_directed_edges(chosen.triangles + rest.triangles), 0)

    def test_floor_region_flat_floors_deburr_levels_and_legacy_floor_avoid_per_face_maps(self):
        solid = (
            cq.Workplane("XY")
            .box(40, 30, 12)
            .faces(">Z")
            .workplane()
            .hole(8)
            .edges("|Z")
            .fillet(3)
            .faces(">Z")
            .edges()
            .fillet(1.0)
            .val()
        )
        top_face = max(
            (f for f in solid.Faces() if f.geomType() == "PLANE" and f.normalAt().z > 0.9),
            key=lambda f: f.Center().z,
        )

        region, c_reg = _count_face_calls(lambda: export_floor_region(top_face, name="top", source={"part": "test"}))
        self.assertEqual(c_reg, Counter())
        self.assertEqual(len(region.components), 1)
        self.assertEqual(len(region.components[0].holes), 1)

        poly, c_poly = _count_face_calls(lambda: export_floor(top_face, name="top", source={"part": "test"}))
        self.assertEqual(c_poly, Counter())
        self.assertEqual(len(poly["holes"]), 1)

        floors, c_flat = _count_face_calls(lambda: flat_floors(solid, max_error_mm=0.005))
        self.assertEqual(c_flat, Counter())
        self.assertEqual(len(floors), 1)

        levels, c_deb = _count_face_calls(lambda: deburr_levels(solid, max_error_mm=0.005))
        self.assertEqual(c_deb, Counter())
        self.assertEqual(len(levels), 1)
        # The top face's outer and hole edges were filleted (R1.0), so tangent broken edges must still be reported.
        self.assertGreater(len(levels[0].broken_edges), 0)
        self.assertTrue(
            all(math.isfinite(p[0]) and math.isfinite(p[1]) for e in levels[0].broken_edges for p in e.points)
        )


if __name__ == "__main__":
    unittest.main()
