"""Curved CAD import bounds, compact transport, and actual native finishing."""

from collections import Counter
import json
import math
import os
import unittest
from functools import lru_cache
from camlib.cadquery import export_surface_mesh
from camlib._cad_surface import _interpolation_error, _surface_bounds, _bezier_bounds


@lru_cache(None)
def example():
    import importlib.util
    from pathlib import Path

    spec = importlib.util.spec_from_file_location(
        'curved_solid_example', Path(__file__).resolve().parents[2] / 'python/tests/support/curved_solid.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@lru_cache(None)
def curved_part():
    return example().target()


@lru_cache(None)
def imported_part():
    return export_surface_mesh(curved_part(), source={'revision': '1'})


class ParametricCadTest(unittest.TestCase):
    def test_whole_trimmed_solid_and_compact_indexed_wire(self):
        mesh = imported_part()
        kinds = Counter(f['kind'] for f in mesh.source['face_bounds'])
        self.assertTrue({'PLANE', 'CYLINDER', 'TORUS', 'EXTRUSION'} <= set(kinds))
        self.assertLessEqual(mesh.surface_error_mm, 0.005)
        self.assertEqual(sum(f['facets'] for f in mesh.source['face_bounds']), len(mesh.triangles))
        for face in mesh.source['face_bounds']:
            bound = (
                face['interpolation_error_mm']
                + face['trim_error_mm']
                + face['edge_weld_mm']
                + mesh.source['cad_topology_error_mm']
                + mesh.source['numerical_guard_mm']
            )
            self.assertLessEqual(bound, mesh.surface_error_mm)
        wire = mesh.to_dict()
        self.assertIn('indices', wire)
        restored = tuple(tuple(wire['vertices'][i] for i in tri) for tri in wire['indices'])
        self.assertEqual(restored, mesh.triangles)
        self.assertLess(len(json.dumps(wire)), len(json.dumps(dict(triangles=mesh.triangles))) * 0.65)

    def test_surface_bounds_cover_analytic_interpolation_on_transformed_cad(self):
        import cadquery as cq
        from OCP.BRepAdaptor import BRepAdaptor_Surface

        shapes = (
            cq.Solid.makeCylinder(3, 5),
            cq.Solid.makeCone(4, 2, 5),
            cq.Solid.makeTorus(5, 1),
            curved_part().val(),
        )
        for shape in shapes:
            shape = shape.rotate((0, 0, 0), (1, 2, 3), 31).translate((200, -50, 17))
            for face in shape.Faces():
                surface = BRepAdaptor_Surface(face.wrapped)
                bounds = _surface_bounds(surface)
                u0, u1 = surface.FirstUParameter(), surface.LastUParameter()
                v0, v1 = surface.FirstVParameter(), surface.LastVParameter()
                # Whole-patch Hessian proof is tested against independently
                # evaluated interior UV points, across long/skinny/oblique cells.
                for fu, fv in ((0.1, 0.8), (0.7, 0.03), (0.3, 0.4)):
                    uv = (
                        (u0, v0),
                        (u0 + (u1 - u0) * fu, v0 + (v1 - v0) * fv),
                        (u0 + (u1 - u0) * fu * 0.4, v0 + (v1 - v0) * fv * 0.9),
                    )
                    points = [tuple(surface.Value(*p).Coord()) for p in uv]
                    bound = _interpolation_error(uv, bounds)
                    for weights in ((0.2, 0.3, 0.5), (0.05, 0.9, 0.05), (0.6, 0.1, 0.3)):
                        p = tuple(sum(w * q[k] for w, q in zip(weights, uv)) for k in (0, 1))
                        actual = tuple(surface.Value(*p).Coord())
                        linear = tuple(sum(w * q[k] for w, q in zip(weights, points)) for k in range(3))
                        self.assertLessEqual(math.dist(actual, linear), bound + 1e-9)

    def test_rational_bezier_bounds(self):
        import cadquery as cq

        # A quadratic CAD curve supplies independent actual derivatives.
        from OCP.BRepAdaptor import BRepAdaptor_Curve

        edge = cq.Edge.makeBezier([cq.Vector(0, 0, 0), cq.Vector(2, 4, 1), cq.Vector(5, 0, 2)])
        curve = BRepAdaptor_Curve(edge.wrapped).Bezier()
        speed, accel = _bezier_bounds(curve)
        from OCP.gp import gp_Pnt, gp_Vec

        for i in range(33):
            p = gp_Pnt()
            d1 = gp_Vec()
            d2 = gp_Vec()
            curve.D2(i / 32, p, d1, d2)
            self.assertLessEqual(d1.Magnitude(), speed + 1e-12)
            self.assertLessEqual(d2.Magnitude(), accel + 1e-12)

    def test_conic_edge_bounds_and_a_cone_cut_by_planes(self):
        import cadquery as cq
        from OCP.BRepAdaptor import BRepAdaptor_Curve
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
        from OCP.gp import gp_Ax2, gp_Dir, gp_Hypr, gp_Parab, gp_Pnt, gp_Vec
        from camlib._cad_surface import _curve_bounds

        axes = gp_Ax2(gp_Pnt(3, -2, 1), gp_Dir(1, 2, 3))
        for conic in (gp_Hypr(axes, 4, 2.5), gp_Hypr(axes, 0.3, 6), gp_Parab(axes, 1.7)):
            for first, last in ((-1.5, 0.4), (0.2, 2.2), (-3, 3)):
                curve = BRepAdaptor_Curve(BRepBuilderAPI_MakeEdge(conic, first, last).Edge())
                speed, accel = _curve_bounds(curve, 3)
                most = [0.0, 0.0]
                for i in range(65):
                    p, d1, d2 = gp_Pnt(), gp_Vec(), gp_Vec()
                    curve.D2(first + (last - first) * i / 64, p, d1, d2)
                    most = [max(most[0], d1.Magnitude()), max(most[1], d2.Magnitude())]
                self.assertLessEqual(most[0], speed)
                self.assertLessEqual(most[1], accel)
                # At the end farthest out both are reached.
                self.assertAlmostEqual(most[0] / speed, 1, places=9)
                self.assertAlmostEqual(most[1] / accel, 1, places=9)
        # A slot through a cone: its straight walls meet the cone in hyperbolas.
        cone = cq.Workplane("XY").circle(19).workplane(offset=16).circle(7).loft()
        part = cone.cut(cq.Workplane("XY").center(5, 0).slot2D(14, 7, 20).extrude(30))
        kinds = {e.geomType() for e in part.val().Edges()}
        self.assertIn("HYPERBOLA", kinds)
        mesh = export_surface_mesh(part, max_error_mm=0.005)
        self.assertLessEqual(mesh.surface_error_mm, 0.005)

    def test_a_cone_trimmed_by_twisted_walls_is_followed_as_closely_as_asked(self):
        """The tip of an impeller's blade: a cone cut off by walls that twist. Its trims run in V, in millimetres, on a surface that moves
        tens of millimetres a radian: they were charged as if they strayed in U, and the export was refused at every error asked for."""
        import cadquery as cq

        def section(z, turn):
            wire = (
                cq.Workplane("XY")
                .moveTo(-7, -1.3)
                .threePointArc((0, 0.2), (7, -1.3))
                .threePointArc((8.3, 0), (7, 1.3))
                .threePointArc((0, 2.8), (-7, 1.3))
                .threePointArc((-8.3, 0), (-7, -1.3))
                .close()
                .val()
            )
            return wire.rotate(cq.Vector(-7, 0, 0), cq.Vector(-7, 0, 1), turn).moved(cq.Location(cq.Vector(24, 0, z)))

        blade = cq.Solid.makeLoft([section(0, 0), section(31, 20)], True)
        over = (
            cq.Workplane("XZ").polyline([(5, 28.5), (45, 8.5), (45, 40), (5, 40)]).close().revolve(360, (0, 0), (0, 1))
        )
        part = cq.Workplane(obj=blade).cut(over)
        self.assertIn("CONE", {face.geomType() for face in part.val().Faces()})
        for error in (0.02, 0.01):
            mesh = export_surface_mesh(part, max_error_mm=error)
            self.assertLessEqual(mesh.surface_error_mm, error)
            self.assertLess(len(mesh.triangles), 60_000)

    def test_positive_rational_weights_and_c0_join_use_valid_derivative_bounds(self):
        from OCP.gp import gp_Pnt, gp_Vec
        from OCP.Geom import Geom_BezierCurve, Geom_BSplineCurve
        from OCP.GeomAdaptor import GeomAdaptor_Curve
        from camlib._cad_surface import _curve_bounds

        try:
            from OCP.TColgp import TColgp_Array1OfPnt as Points
            from OCP.TColStd import TColStd_Array1OfReal as Reals, TColStd_Array1OfInteger as Integers
        except ImportError:
            from OCP.collections import Array1_gp_Pnt as Points, Array1_double as Reals, Array1_int as Integers
        points = Points(1, 3)
        weights = Reals(1, 3)
        for i, (x, y, w) in enumerate(((1, 0, 1), (1, 1, math.sqrt(0.5)), (0, 1, 1)), 1):
            points.SetValue(i, gp_Pnt(x, y, 0))
            weights.SetValue(i, w)
        curve = Geom_BezierCurve(points, weights)
        speed, accel = _bezier_bounds(curve)
        for i in range(33):
            p = gp_Pnt()
            d1 = gp_Vec()
            d2 = gp_Vec()
            curve.D2(i / 32, p, d1, d2)
            self.assertAlmostEqual(p.X() ** 2 + p.Y() ** 2, 1)
            self.assertLessEqual(d1.Magnitude(), speed)
            self.assertLessEqual(d2.Magnitude(), accel)
        for i, (x, y) in enumerate(((0, 0), (1, 2), (2, 0)), 1):
            points.SetValue(i, gp_Pnt(x, y, 0))
        knots = Reals(1, 3)
        multiplicities = Integers(1, 3)
        for i, (k, m) in enumerate(((0, 2), (0.5, 1), (1, 2)), 1):
            knots.SetValue(i, k)
            multiplicities.SetValue(i, m)
        spline = Geom_BSplineCurve(points, knots, multiplicities, 1)
        speed, accel = _curve_bounds(GeomAdaptor_Curve(spline), 3)
        self.assertIsNone(accel)
        # A piecewise line has zero second derivative on each span but a corner
        # at the join. The first-derivative bound covers that whole interval.
        deviation = math.dist(tuple(spline.Value(0.5).Coord()), (1, 0, 0))
        self.assertGreater(deviation, 1)
        self.assertLessEqual(deviation, speed / 2)

    def test_actual_sphere_seam_poles_budgets_and_cancellation(self):
        import cadquery as cq

        sphere = cq.Workplane('XY').sphere(2)
        mesh = export_surface_mesh(sphere, max_error_mm=0.01)
        self.assertLessEqual(mesh.surface_error_mm, 0.01)
        for tri in mesh.triangles:
            for p in (*tri, tuple(sum(p[k] for p in tri) / 3 for k in range(3))):
                self.assertLessEqual(abs(math.sqrt(sum(v * v for v in p)) - 2), mesh.surface_error_mm + 1e-9)
        with self.assertRaisesRegex(ValueError, 'max_facets'):
            export_surface_mesh(sphere, max_facets=4)
        with self.assertRaisesRegex(ValueError, 'cancelled'):
            export_surface_mesh(sphere, cancel=lambda: True)
        for kwargs in ({'max_error_mm': float('nan')}, {'max_error_mm': 0}, {'max_facets': 3}):
            with self.assertRaises(ValueError):
                export_surface_mesh(sphere, **kwargs)

    def test_native_parallel_stream_on_actual_curved_solid(self):
        from camlib.operations import Parallel
        from camlib.simulation import Simulation, StockSpec, Update, OperationUpdate
        from camlib.tools import BallEndMill, ToolAssembly, HolderSection

        tool = ToolAssembly(
            'ball',
            BallEndMill('bit', diameter=3, flute_length=20, overall_length=40, shank_diameter=3),
            25,
            50,
            (HolderSection(25, 50, 4, 4),),
        )
        operation = Parallel(
            'finish',
            tool,
            imported_part(),
            6,
            0.5,
            11,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        moves = []
        report = None
        with Simulation(
            StockSpec((0, 0, 0), (18, 14, 8.5), 0.25),
            (tool,),
            revision='1',
            initial_position_mm=(0, 0, 11),
            operations=(operation,),
            executable=os.environ.get("CAMLIB_TEST_ENGINE"),
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif isinstance(update, OperationUpdate) and update.stage == 'end':
                    report = update.report
            self.assertTrue(sim.state.finished)
            self.assertGreater(sim.state.volume()['removed_lower_mm3'], 100)
            self.assertEqual(report['rows'], report['rows_completed'])
            self.assertGreater(report['vertical_transitions'], 0)
            self.assertGreater(report['reused_segments'], 0)
            self.assertEqual(report['transition_moves'], 2 * report['vertical_transitions'])
            self.assertLessEqual(report['max_certified_path_excess_mm'], operation.path_error_mm)
            self.assertGreater(report['max_transition_height_mm'], 0.1)
        self.assertTrue(
            any(abs(m['curve']['start'][2] - m['curve']['end'][2]) > 0.01 for m in moves if m['kind'] == 'cut')
        )
        # Independent whole-segment CAD distance, including face interiors.
        import cadquery as cq
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape

        part = curved_part().val()
        for motion in moves:
            curve = motion['curve']
            self.assertEqual(curve['kind'], 'line')
            a = tuple(v + (1.5 if k == 2 else 0) for k, v in enumerate(curve['start']))
            b = tuple(v + (1.5 if k == 2 else 0) for k, v in enumerate(curve['end']))
            edge = cq.Edge.makeLine(cq.Vector(*a), cq.Vector(*b))
            distance = BRepExtrema_DistShapeShape(edge.wrapped, part.wrapped)
            self.assertTrue(distance.IsDone())
            self.assertFalse(distance.InnerSolution())
            self.assertGreaterEqual(distance.Value(), 1.5 - 1e-6)

    def test_curved_job_checked_post_partial_seek_and_material_bounds(self):
        from camlib.playback import Player, Cursor
        from camlib.material import SurfaceTarget, Verifier

        job = example().build_job()
        controls = []
        with job.post(
            'top',
            machine=example().machine_for(job),
            executable=os.environ.get('CAMLIB_TEST_ENGINE'),
            on_operation=lambda u: controls.append(u),
        ) as run:
            run.wait()
            player = Player(run)
            last = run.status()['available']
            player.seek(Cursor(last))
            self.assertTrue(player.state.finished)
            self.assertGreater(run.posting_status()['checked_motions'], 100)
            self.assertEqual(player.verification['progress']['violation'], 0)
            self.assertEqual(player.verification['progress']['uncertain'], 0)
            verifier = Verifier(SurfaceTarget('curved', '1', job.setups[0].operations[0].surface, 0))
            material = verifier.check(player.state)
            self.assertTrue(material['complete'])
            self.assertEqual(material['gouge']['definite_cells'], 0)
            self.assertGreater(material['residual']['volume_mm3'][1], 0)
            self.assertGreater([u.report for u in controls if u.stage == 'end'][0]['vertical_transitions'], 0)
            player.pause()
            player.set_speed(2)
            cursor = Cursor(last // 2, 0.5)
            player.seek(cursor)
            partial = player.state.heights.tobytes()
            player.seek(Cursor(last))
            player.seek(cursor)
            self.assertEqual(player.state.heights.tobytes(), partial)
            self.assertLess(run.posting_status()['max_chunk_bytes'], 512 * 1024)


def _ocp_arrays():
    try:
        from OCP.TColgp import TColgp_Array1OfPnt as Points, TColgp_Array2OfPnt as Points2
        from OCP.TColStd import (
            TColStd_Array1OfInteger as Integers,
            TColStd_Array1OfReal as Reals,
            TColStd_Array2OfReal as Reals2,
        )
    except ImportError:  # pragma: no cover - OCP 8 moved collection aliases.
        from OCP.collections import (
            Array1_double as Reals,
            Array1_gp_Pnt as Points,
            Array1_int as Integers,
            Array2_double as Reals2,
            Array2_gp_Pnt as Points2,
        )
    return Points, Reals, Integers, Points2, Reals2


def _make_revolved_solid(meridian_edge, p0, p1, angle_rad=None):
    import cadquery as cq
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt

    axis_bot = gp_Pnt(0.0, 0.0, p0.Z())
    axis_top = gp_Pnt(0.0, 0.0, p1.Z())
    wire = BRepBuilderAPI_MakeWire(
        BRepBuilderAPI_MakeEdge(axis_bot, p0).Edge(),
        meridian_edge,
        BRepBuilderAPI_MakeEdge(p1, axis_top).Edge(),
        BRepBuilderAPI_MakeEdge(axis_top, axis_bot).Edge(),
    ).Wire()
    face = BRepBuilderAPI_MakeFace(wire).Face()
    axis = gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
    revol = BRepPrimAPI_MakeRevol(face, axis) if angle_rad is None else BRepPrimAPI_MakeRevol(face, axis, angle_rad)
    return cq.Shape.cast(revol.Shape())


class SurfaceOfRevolutionCadTest(unittest.TestCase):
    """Proven derivative bounds and watertight export for GeomAbs_SurfaceOfRevolution (#786)."""

    def _assert_certified_watertight(self, solid, max_error_mm=0.01):
        from test_cad_watertight import (
            distance_to_mesh,
            distance_to_solid,
            edge_points,
            surface_points,
            unmatched_edges,
        )

        mesh = export_surface_mesh(solid, max_error_mm=max_error_mm)
        self.assertLessEqual(mesh.surface_error_mm, max_error_mm)
        face_bounds = mesh.source['face_bounds']
        self.assertTrue(any(f['kind'] == 'REVOLUTION' for f in face_bounds))
        self.assertEqual(sum(f['facets'] for f in face_bounds), len(mesh.triangles))
        fixed = mesh.source['cad_topology_error_mm'] + mesh.source['numerical_guard_mm']
        for face in face_bounds:
            bound = face['interpolation_error_mm'] + face['trim_error_mm'] + face['edge_weld_mm'] + fixed
            self.assertLessEqual(bound, mesh.surface_error_mm + 1e-12)
        self.assertEqual(unmatched_edges(mesh.triangles), [])
        tol = mesh.surface_error_mm + 1e-6
        self.assertLessEqual(distance_to_mesh(surface_points(solid, n=6), mesh.triangles, 0.2), tol)
        self.assertLessEqual(distance_to_mesh(edge_points(solid, n=12), mesh.triangles, 0.2), tol)
        self.assertLessEqual(distance_to_solid(solid, mesh.triangles, count=40), tol)
        return mesh

    def test_surface_of_revolution_derivative_bounds_cover_d2_and_tighten_near_axis(self):
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BSplineCurve,
            Geom_Circle,
            Geom_Ellipse,
            Geom_Hyperbola,
            Geom_Line,
            Geom_OffsetCurve,
            Geom_Parabola,
            Geom_SurfaceOfRevolution,
        )
        from OCP.GeomAbs import GeomAbs_SurfaceOfRevolution
        from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS
        from camlib._cad_surface import _local_bounds, _spline_bounds

        Points, Reals, Integers, _, _ = _ocp_arrays()

        # Rational Bezier, C0 B-spline, C1->C0 OffsetCurve, and analytic meridians.
        p_bez = Points(1, 3)
        w_bez = Reals(1, 3)
        for i, (x, z, w) in enumerate(((0.0, 0.0, 1.0), (5.0, 1.0, 0.7), (8.0, 6.0, 1.0)), 1):
            p_bez.SetValue(i, gp_Pnt(x, 0.0, z))
            w_bez.SetValue(i, w)
        rat_bez = Geom_BezierCurve(p_bez, w_bez)

        p_sp = Points(1, 4)
        for i, (x, z) in enumerate(((5.0, 0.0), (8.0, 4.0), (6.0, 8.0), (9.0, 12.0)), 1):
            p_sp.SetValue(i, gp_Pnt(x, 0.0, z))
        k_sp, m_sp = Reals(1, 2), Integers(1, 2)
        k_sp.SetValue(1, 0.0)
        k_sp.SetValue(2, 1.0)
        m_sp.SetValue(1, 4)
        m_sp.SetValue(2, 4)
        cubic_sp = Geom_BSplineCurve(p_sp, k_sp, m_sp, 3)
        offset_sp = Geom_OffsetCurve(cubic_sp, 1.2, gp_Dir(0.0, 1.0, 0.0))

        ax_z = gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        ax_xz = gp_Ax2(gp_Pnt(7.0, 0.0, 5.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0))
        trsf = gp_Trsf()
        trsf.SetRotation(gp_Ax1(gp_Pnt(10.0, 20.0, 30.0), gp_Dir(1.0, 2.0, 3.0)), 0.7)
        t2 = gp_Trsf()
        t2.SetTranslation(gp_Vec(120.0, -40.0, 17.0))
        trsf.Multiply(t2)

        cases = (
            ('line', Geom_Line(gp_Pnt(3.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 2.0)), 0.0, 6.0),
            ('circle', Geom_Circle(ax_xz, 2.0), -1.0, 1.0),
            ('ellipse', Geom_Ellipse(ax_xz, 3.0, 1.5), -1.2, 1.2),
            ('parabola', Geom_Parabola(ax_xz, 2.0), -1.5, 1.5),
            ('hyperbola', Geom_Hyperbola(ax_xz, 2.0, 1.5), -0.8, 0.8),
            ('rat_bezier', rat_bez, 0.0, 1.0),
            ('bspline', cubic_sp, 0.0, 1.0),
            ('offset_bspline', offset_sp, 0.0, 1.0),
            (
                'offset_line',
                Geom_OffsetCurve(Geom_Line(gp_Pnt(4.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 2.0)), 1.0, gp_Dir(0.0, 1.0, 0.0)),
                0.0,
                5.0,
            ),
        )
        for label, curve, v0, v1 in cases:
            rev = Geom_SurfaceOfRevolution(curve, ax_z)
            face = BRepBuilderAPI_MakeFace(rev, 0.0, math.pi, v0, v1, 1e-6).Face()
            for moved in (False, True):
                f = TopoDS.Face(face.Moved(TopLoc_Location(trsf))) if moved else face
                ad = BRepAdaptor_Surface(f)
                self.assertEqual(ad.GetType(), GeomAbs_SurfaceOfRevolution)
                sp = _spline_bounds(ad)
                whole = _surface_bounds(ad, sp)
                loc_fn = _local_bounds(ad)
                with self.subTest(meridian=label, moved=moved):
                    for k in range(17):
                        u = math.pi * k / 16.0
                        v = v0 + (v1 - v0) * (k + 0.37) / 17.0
                        p, du, dv, duu, dvv, duv = gp_Pnt(), gp_Vec(), gp_Vec(), gp_Vec(), gp_Vec(), gp_Vec()
                        ad.D2(u, v, p, du, dv, duu, dvv, duv)
                        self.assertLessEqual(du.Magnitude(), whole[0] + 1e-9)
                        self.assertLessEqual(dv.Magnitude(), whole[1] + 1e-9)
                        self.assertLessEqual(duu.Magnitude(), whole[2] + 1e-9)
                        self.assertLessEqual(duv.Magnitude(), whole[3] + 1e-9)
                        self.assertLessEqual(dvv.Magnitude(), whole[4] + 1e-9)
                    # Local sub-box interpolation check.
                    va, vb = v0 + 0.1 * (v1 - v0), v0 + 0.35 * (v1 - v0)
                    loc = sp.local(0.1, 0.5, va, vb) if sp is not None else loc_fn(va, vb)
                    uv = ((0.1, va), (0.5, va), (0.25, vb))
                    pts3 = [tuple(ad.Value(*q).Coord()) for q in uv]
                    bound = _interpolation_error(uv, loc)
                    for wts in ((0.2, 0.3, 0.5), (0.6, 0.2, 0.2)):
                        q = tuple(sum(w * r[i] for w, r in zip(wts, uv)) for i in (0, 1))
                        actual = tuple(ad.Value(*q).Coord())
                        linear = tuple(sum(w * r[i] for w, r in zip(wts, pts3)) for i in range(3))
                        self.assertLessEqual(math.dist(actual, linear), bound + 1e-9)

        # Near-axis local tightening on rational Bezier starting at r=0 (pole at v=0).
        rev_pole = Geom_SurfaceOfRevolution(rat_bez, ax_z)
        ad_pole = BRepAdaptor_Surface(BRepBuilderAPI_MakeFace(rev_pole, 0.0, math.tau, 0.0, 1.0, 1e-6).Face())
        sp_pole = _spline_bounds(ad_pole)
        near = sp_pole.local(0.0, 0.5, 0.0, 0.05)
        self.assertLess(near[0], 0.2 * sp_pole.whole[0])

        # Undivided C0 meridian knot uses the Lipschitz bound across the crease.
        p_c0 = Points(1, 3)
        for i, c in enumerate(((5.0, 0.0, 0.0), (9.0, 0.0, 5.0), (5.0, 0.0, 10.0)), 1):
            p_c0.SetValue(i, gp_Pnt(*c))
        k_c0, m_c0 = Reals(1, 3), Integers(1, 3)
        for i, (k, m) in enumerate(((0.0, 2), (0.5, 1), (1.0, 2)), 1):
            k_c0.SetValue(i, k)
            m_c0.SetValue(i, m)
        sp_c0 = Geom_BSplineCurve(p_c0, k_c0, m_c0, 1)
        ad_c0 = BRepAdaptor_Surface(
            BRepBuilderAPI_MakeFace(Geom_SurfaceOfRevolution(sp_c0, ax_z), 0.0, math.pi, 0.0, 1.0, 1e-6).Face()
        )
        bounds_c0 = _spline_bounds(ad_c0)
        self.assertEqual(bounds_c0.whole[5], 'lipschitz')
        across = bounds_c0.local(0.0, 0.1, 0.4, 0.6)
        self.assertEqual(across[5], 'lipschitz')
        uv_c0 = ((0.0, 0.4), (0.0, 0.6), (0.1, 0.4))
        p_mid = tuple(ad_c0.Value(0.0, 0.5).Coord())
        p_lin = tuple(0.5 * (a + b) for a, b in zip(ad_c0.Value(0.0, 0.4).Coord(), ad_c0.Value(0.0, 0.6).Coord()))
        self.assertGreaterEqual(_interpolation_error(uv_c0, across), math.dist(p_mid, p_lin))
        # Away from the C0 knot, second-derivative bounds hold.
        smooth = bounds_c0.local(0.0, 0.1, 0.05, 0.45)
        self.assertEqual(len(smooth), 5)

        # C1 basis B-spline inside Geom_OffsetCurve produces a C0 offset kink handled by Lipschitz.
        p_c1 = Points(1, 6)
        for i, (x, z) in enumerate(((5.0, 0.0), (7.0, 3.0), (10.0, 4.0), (12.0, 1.0), (15.0, 0.0), (18.0, 2.0)), 1):
            p_c1.SetValue(i, gp_Pnt(x, 0.0, z))
        k_c1, m_c1 = Reals(1, 3), Integers(1, 3)
        for i, (k, m) in enumerate(((0.0, 4), (0.5, 2), (1.0, 4)), 1):
            k_c1.SetValue(i, k)
            m_c1.SetValue(i, m)
        oc_c1 = Geom_OffsetCurve(Geom_BSplineCurve(p_c1, k_c1, m_c1, 3), 1.0, gp_Dir(0.0, 1.0, 0.0))
        ad_oc_c1 = BRepAdaptor_Surface(
            BRepBuilderAPI_MakeFace(Geom_SurfaceOfRevolution(oc_c1, ax_z), 0.0, math.pi, 0.0, 1.0, 1e-6).Face()
        )
        oc_rev = _spline_bounds(ad_oc_c1)
        self.assertEqual(oc_rev.whole[5], 'lipschitz')
        self.assertEqual(oc_rev.local(0.0, 0.1, 0.45, 0.55)[5], 'lipschitz')
        self.assertEqual(len(oc_rev.local(0.0, 0.1, 0.1, 0.4)), 5)

    def test_surface_of_revolution_export_watertight_and_certified(self):
        import cadquery as cq
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BSplineCurve,
            Geom_Ellipse,
            Geom_Hyperbola,
            Geom_OffsetCurve,
            Geom_Parabola,
        )
        from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
        from OCP.TopLoc import TopLoc_Location

        Points, Reals, Integers, _, _ = _ocp_arrays()

        # 1. Full 360° and partial 180° polynomial B-spline vase, moved TopLoc_Location, and slotted cut.
        pts = [(5.0, 0.0), (8.0, 5.0), (6.0, 12.0), (9.0, 20.0)]
        vase = (
            cq.Workplane('XZ')
            .moveTo(0, 0)
            .lineTo(5, 0)
            .spline(pts)
            .lineTo(0, 20)
            .close()
            .revolve(360, (0, 0, 0), (0, 1, 0))
            .val()
        )
        vase_half = (
            cq.Workplane('XZ')
            .moveTo(0, 0)
            .lineTo(5, 0)
            .spline(pts)
            .lineTo(0, 20)
            .close()
            .revolve(180, (0, 0, 0), (0, 1, 0))
            .val()
        )
        trsf = gp_Trsf()
        trsf.SetRotation(gp_Ax1(gp_Pnt(10, 20, 30), gp_Dir(1, 2, 3)), 0.7)
        t2 = gp_Trsf()
        t2.SetTranslation(gp_Vec(120, -40, 17))
        trsf.Multiply(t2)
        moved_vase = cq.Shape.cast(vase.wrapped.Moved(TopLoc_Location(trsf)))
        slotted_vase = (
            cq.Workplane('XY').add(vase).cut(cq.Workplane('XY').center(6, 0).slot2D(10, 4, 25).extrude(25)).val()
        )

        # 2. Periodic closed B-spline revolved 360° (both U and V periodic).
        loop_edge = cq.Workplane('XZ').spline([(10, 0), (13, 3), (10, 6), (7, 3)], periodic=True).val()
        torus_face = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(loop_edge.wrapped).Wire()).Face()
        periodic_torus = cq.Shape.cast(
            BRepPrimAPI_MakeRevol(torus_face, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1))).Shape()
        )

        # 3. On-axis dome cap (spline meeting Z axis at r = 0).
        dome = (
            cq.Workplane('XZ')
            .moveTo(0, 0)
            .lineTo(8, 0)
            .spline([(8, 0), (7.5, 4), (4, 7.2), (0, 8)], tangents=[(0, 1), (-1, 0)])
            .close()
            .revolve(360, (0, 0, 0), (0, 1, 0))
            .val()
        )

        # 4. Rational Bezier meridian.
        p_bez, w_bez = Points(1, 3), Reals(1, 3)
        for i, (x, z, w) in enumerate(((6.0, 0.0, 1.0), (10.0, 5.0, 0.7), (5.0, 10.0, 1.0)), 1):
            p_bez.SetValue(i, gp_Pnt(x, 0.0, z))
            w_bez.SetValue(i, w)
        rat_bez = Geom_BezierCurve(p_bez, w_bez)
        rat_solid = _make_revolved_solid(
            BRepBuilderAPI_MakeEdge(rat_bez).Edge(), rat_bez.Value(0.0), rat_bez.Value(1.0)
        )

        # 5. C0 B-spline meridian crease (divided by _divide_at_c0).
        p_c0 = Points(1, 3)
        for i, c in enumerate(((5.0, 0.0, 0.0), (9.0, 0.0, 5.0), (5.0, 0.0, 10.0)), 1):
            p_c0.SetValue(i, gp_Pnt(*c))
        k_c0, m_c0 = Reals(1, 3), Integers(1, 3)
        for i, (k, m) in enumerate(((0.0, 2), (0.5, 1), (1.0, 2)), 1):
            k_c0.SetValue(i, k)
            m_c0.SetValue(i, m)
        sp_c0 = Geom_BSplineCurve(p_c0, k_c0, m_c0, 1)
        c0_solid = _make_revolved_solid(BRepBuilderAPI_MakeEdge(sp_c0).Edge(), sp_c0.Value(0.0), sp_c0.Value(1.0))

        # 6. GeomAbs_OffsetCurve meridian (offset of cubic B-spline).
        p_off = Points(1, 4)
        for i, c in enumerate(((5.0, 0.0, 0.0), (8.0, 0.0, 4.0), (6.0, 0.0, 8.0), (9.0, 0.0, 12.0)), 1):
            p_off.SetValue(i, gp_Pnt(*c))
        k_off, m_off = Reals(1, 2), Integers(1, 2)
        k_off.SetValue(1, 0.0)
        k_off.SetValue(2, 1.0)
        m_off.SetValue(1, 4)
        m_off.SetValue(2, 4)
        oc_mer = Geom_OffsetCurve(Geom_BSplineCurve(p_off, k_off, m_off, 3), 1.5, gp_Dir(0.0, 1.0, 0.0))
        oc_solid = _make_revolved_solid(BRepBuilderAPI_MakeEdge(oc_mer).Edge(), oc_mer.Value(0.0), oc_mer.Value(1.0))

        # 7. Analytic conic meridians (ellipse, parabola, hyperbola).
        ax_xz = gp_Ax2(gp_Pnt(7.0, 0.0, 5.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0))
        el = Geom_Ellipse(ax_xz, 3.0, 1.5)
        par = Geom_Parabola(gp_Ax2(gp_Pnt(5.0, 0.0, 5.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), 2.0)
        hyp = Geom_Hyperbola(gp_Ax2(gp_Pnt(3.0, 0.0, 5.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), 2.0, 1.5)
        conic_solids = [
            (
                label,
                _make_revolved_solid(BRepBuilderAPI_MakeEdge(curve, v0, v1).Edge(), curve.Value(v0), curve.Value(v1)),
            )
            for label, curve, v0, v1 in (
                ('ellipse', el, -math.pi / 2, math.pi / 2),
                ('parabola', par, -2.0, 2.0),
                ('hyperbola', hyp, -1.0, 1.0),
            )
        ]

        solids = [
            ('bspline_vase_360', vase),
            ('bspline_vase_180', vase_half),
            ('bspline_vase_moved_loc', moved_vase),
            ('bspline_vase_slotted', slotted_vase),
            ('periodic_bspline_torus', periodic_torus),
            ('bspline_dome_on_axis', dome),
            ('rational_bezier', rat_solid),
            ('c0_bspline_crease', c0_solid),
            ('offset_bspline', oc_solid),
            *conic_solids,
        ]
        for label, solid in solids:
            with self.subTest(solid=label):
                mesh = self._assert_certified_watertight(solid, max_error_mm=0.01)
                if label == 'c0_bspline_crease':
                    self.assertGreaterEqual(mesh.source['faces_divided_at_c0'], 1)

    def test_surface_of_revolution_refusals_name_face_and_cause(self):
        import cadquery as cq
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
        from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
        from OCP.Geom import (
            Geom_Circle,
            Geom_Hyperbola,
            Geom_Line,
            Geom_OffsetCurve,
            Geom_Parabola,
            Geom_SurfaceOfRevolution,
        )
        from OCP.GeomAdaptor import GeomAdaptor_Surface
        from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt
        from camlib._cad_surface import export_curved_solid

        ax_z = gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        ax_xz = gp_Ax2(gp_Pnt(7.0, 0.0, 5.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0))

        # Unbounded meridians on untrimmed surfaces of revolution are refused.
        for curve in (
            Geom_Line(gp_Pnt(5.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 1.0)),
            Geom_Parabola(ax_xz, 2.0),
            Geom_Hyperbola(ax_xz, 2.0, 1.5),
        ):
            with self.assertRaisesRegex(ValueError, r'endless.*surface of revolution'):
                _surface_bounds(GeomAdaptor_Surface(Geom_SurfaceOfRevolution(curve, ax_z)))

        # Degenerate offset-curve meridian (tangent becomes parallel to offset direction) is refused by face name.
        circ = Geom_Circle(gp_Ax2(gp_Pnt(8.0, 0.0, 5.0), gp_Dir(0.0, 1.0, 0.0)), 3.0)
        bad_oc = Geom_OffsetCurve(circ, 0.5, gp_Dir(0.0, 0.0, 1.0))
        edge = BRepBuilderAPI_MakeEdge(bad_oc, 0.2, 3.3).Edge()
        bad_face = cq.Shape.cast(BRepPrimAPI_MakeRevol(edge, ax_z, math.pi).Shape())
        with self.assertRaisesRegex(ValueError, r'face \d+ \(REVOLUTION, .*GeomAbs_OffsetCurve.*parallel'):
            export_curved_solid(bad_face, max_error_mm=0.01, max_facets=None, source={}, cancel=None)


class OffsetSurfaceCadTest(unittest.TestCase):
    """Proven derivative bounds and watertight export for GeomAbs_OffsetSurface (#815)."""

    def _assert_certified_watertight(self, solid, max_error_mm=0.01):
        from test_cad_watertight import (
            distance_to_mesh,
            distance_to_solid,
            edge_points,
            surface_points,
            unmatched_edges,
        )

        mesh = export_surface_mesh(solid, max_error_mm=max_error_mm)
        self.assertLessEqual(mesh.surface_error_mm, max_error_mm)
        face_bounds = mesh.source['face_bounds']
        self.assertTrue(any(f['kind'] == 'OFFSET' for f in face_bounds))
        self.assertEqual(sum(f['facets'] for f in face_bounds), len(mesh.triangles))
        fixed = mesh.source['cad_topology_error_mm'] + mesh.source['numerical_guard_mm']
        for face in face_bounds:
            bound = face['interpolation_error_mm'] + face['trim_error_mm'] + face['edge_weld_mm'] + fixed
            self.assertLessEqual(bound, mesh.surface_error_mm + 1e-12)
        self.assertEqual(unmatched_edges(mesh.triangles), [])
        tol = mesh.surface_error_mm + 1e-6
        self.assertLessEqual(distance_to_mesh(surface_points(solid, n=6), mesh.triangles, 0.2), tol)
        self.assertLessEqual(distance_to_mesh(edge_points(solid, n=10), mesh.triangles, 0.2), tol)
        self.assertLessEqual(distance_to_solid(solid, mesh.triangles, count=30), tol)
        return mesh

    def test_offset_surface_derivative_bounds_cover_d2_and_c1_creases(self):
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BezierSurface,
            Geom_BSplineSurface,
            Geom_Circle,
            Geom_ConicalSurface,
            Geom_CylindricalSurface,
            Geom_OffsetSurface,
            Geom_Plane,
            Geom_SphericalSurface,
            Geom_SurfaceOfLinearExtrusion,
            Geom_SurfaceOfRevolution,
            Geom_ToroidalSurface,
        )
        from OCP.GeomAbs import GeomAbs_OffsetSurface
        from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS
        from camlib._cad_surface import _local_bounds, _spline_bounds
        from support.spline_solids import saddle_face

        Points, Reals, Integers, Points2, Reals2 = _ocp_arrays()
        ax3 = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))

        # Rational Bezier surface patch (curved dome without poles).
        poles = Points2(1, 3, 1, 3)
        weights = Reals2(1, 3, 1, 3)
        for i in range(1, 4):
            for j in range(1, 4):
                x, y = (i - 2) * 5.0, (j - 2) * 5.0
                z = 2.0 - 0.04 * (x * x + y * y) + 0.02 * x * y
                poles.SetValue(i, j, gp_Pnt(x, y, z))
                weights.SetValue(i, j, 0.75 if (i == 2 and j == 2) else 1.0)
        rat_bez_s = Geom_BezierSurface(poles, weights)

        cp = Points(1, 3)
        for i, c in enumerate(((5.0, 0.0, 0.0), (8.0, 0.0, 4.0), (6.0, 0.0, 8.0)), 1):
            cp.SetValue(i, gp_Pnt(*c))
        mer_bez = Geom_BezierCurve(cp)
        ax_z = gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        circ_mer = Geom_Circle(gp_Ax2(gp_Pnt(8.0, 0.0, 5.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), 2.0)
        saddle_surf = BRepAdaptor_Surface(saddle_face().wrapped).Surface().Surface()

        trsf = gp_Trsf()
        trsf.SetRotation(gp_Ax1(gp_Pnt(10.0, 20.0, 30.0), gp_Dir(1.0, 2.0, 3.0)), 0.7)
        t2 = gp_Trsf()
        t2.SetTranslation(gp_Vec(120.0, -40.0, 17.0))
        trsf.Multiply(t2)

        cases = (
            ('plane+2', Geom_Plane(ax3), 2.0, 0.0, 5.0, 0.0, 5.0),
            ('plane-2', Geom_Plane(ax3), -2.0, 0.0, 5.0, 0.0, 5.0),
            ('cyl+1.5', Geom_CylindricalSurface(ax3, 5.0), 1.5, 0.0, math.pi, 0.0, 5.0),
            ('cyl-1.5', Geom_CylindricalSurface(ax3, 5.0), -1.5, 0.0, math.pi, 0.0, 5.0),
            ('cyl0', Geom_CylindricalSurface(ax3, 5.0), 0.0, 0.0, math.pi, 0.0, 5.0),
            ('sphere+1.5', Geom_SphericalSurface(ax3, 5.0), 1.5, 0.0, math.pi, -0.8, 0.8),
            ('sphere-1.5', Geom_SphericalSurface(ax3, 5.0), -1.5, 0.0, math.pi, -0.8, 0.8),
            ('cone+1.5', Geom_ConicalSurface(ax3, math.radians(20.0), 4.0), 1.5, 0.0, math.pi, 0.0, 5.0),
            ('cone-1.5', Geom_ConicalSurface(ax3, math.radians(20.0), 4.0), -1.5, 0.0, math.pi, 0.0, 5.0),
            ('torus+1.0', Geom_ToroidalSurface(ax3, 10.0, 3.0), 1.0, 0.0, math.pi, 0.0, math.pi),
            ('torus-1.5', Geom_ToroidalSurface(ax3, 10.0, 3.0), -1.5, 0.0, math.pi, 0.0, math.pi),
            ('ext+1.0', Geom_SurfaceOfLinearExtrusion(mer_bez, gp_Dir(0.0, 1.0, 0.0)), 1.0, 0.0, 1.0, 0.0, 5.0),
            ('rev_bez+1.0', Geom_SurfaceOfRevolution(mer_bez, ax_z), 1.0, 0.0, math.pi, 0.0, 1.0),
            ('rev_circ+0.5', Geom_SurfaceOfRevolution(circ_mer, ax_z), 0.5, 0.0, math.pi, -1.0, 1.0),
            ('rat_bez+0.8', rat_bez_s, 0.8, 0.0, 1.0, 0.0, 1.0),
            ('rat_bez-0.8', rat_bez_s, -0.8, 0.0, 1.0, 0.0, 1.0),
            ('saddle+0.5', saddle_surf, 0.5, 0.0, 1.0, 0.0, 1.0),
            ('saddle-0.5', saddle_surf, -0.5, 0.0, 1.0, 0.0, 1.0),
        )
        for label, base, d, u0, u1, v0, v1 in cases:
            face = BRepBuilderAPI_MakeFace(Geom_OffsetSurface(base, d), u0, u1, v0, v1, 1e-6).Face()
            for moved in (False, True):
                f = TopoDS.Face(face.Moved(TopLoc_Location(trsf))) if moved else face
                ad = BRepAdaptor_Surface(f)
                self.assertEqual(ad.GetType(), GeomAbs_OffsetSurface)
                sp = _spline_bounds(ad)
                whole = _surface_bounds(ad, sp)
                loc_fn = _local_bounds(ad)
                with self.subTest(case=label, moved=moved):
                    for ku in range(7):
                        u = u0 + (u1 - u0) * (ku + 0.37) / 7.0
                        for kv in range(7):
                            v = v0 + (v1 - v0) * (kv + 0.41) / 7.0
                            p, du, dv, duu, dvv, duv = gp_Pnt(), gp_Vec(), gp_Vec(), gp_Vec(), gp_Vec(), gp_Vec()
                            ad.D2(u, v, p, du, dv, duu, dvv, duv)
                            self.assertLessEqual(du.Magnitude(), whole[0] + 1e-9)
                            self.assertLessEqual(dv.Magnitude(), whole[1] + 1e-9)
                            self.assertLessEqual(duu.Magnitude(), whole[2] + 1e-9)
                            self.assertLessEqual(duv.Magnitude(), whole[3] + 1e-9)
                            self.assertLessEqual(dvv.Magnitude(), whole[4] + 1e-9)
                    ua, ub = u0 + 0.2 * (u1 - u0), u0 + 0.45 * (u1 - u0)
                    va, vb = v0 + 0.25 * (v1 - v0), v0 + 0.5 * (v1 - v0)
                    b_loc = sp.local(ua, ub, va, vb) if sp is not None else (loc_fn(va, vb) if loc_fn else whole)
                    uv = ((ua, va), (ub, va), (0.5 * (ua + ub), vb))
                    pts3 = [tuple(ad.Value(*q).Coord()) for q in uv]
                    bound = _interpolation_error(uv, b_loc)
                    for wts in ((0.2, 0.3, 0.5), (0.6, 0.1, 0.3)):
                        q = tuple(sum(w * r[i] for w, r in zip(wts, uv)) for i in (0, 1))
                        actual = tuple(ad.Value(*q).Coord())
                        linear = tuple(sum(w * r[i] for w, r in zip(wts, pts3)) for i in range(3))
                        self.assertLessEqual(math.dist(actual, linear), bound + 1e-9)

        # C1 cubic B-spline basis (interior knot mult = 2 == deg - 1) produces a C0 crease on the offset.
        p_c1 = Points2(1, 6, 1, 2)
        xs = (0.0, 2.0, 4.0, 6.0, 8.0, 10.0)
        zs = (0.0, 2.0, 2.5, 0.5, 0.0, 1.5)
        for i in range(1, 7):
            for j, y in enumerate((0.0, 6.0), 1):
                p_c1.SetValue(i, j, gp_Pnt(xs[i - 1], y, zs[i - 1] + 0.05 * y))
        uk, um = Reals(1, 3), Integers(1, 3)
        for idx, (k, m) in enumerate(((0.0, 4), (0.5, 2), (1.0, 4)), 1):
            uk.SetValue(idx, k)
            um.SetValue(idx, m)
        vk, vm = Reals(1, 2), Integers(1, 2)
        vk.SetValue(1, 0.0)
        vk.SetValue(2, 1.0)
        vm.SetValue(1, 2)
        vm.SetValue(2, 2)
        c1_off = BRepBuilderAPI_MakeFace(
            Geom_OffsetSurface(Geom_BSplineSurface(p_c1, uk, vk, um, vm, 3, 1), 0.5), 1e-6
        ).Face()
        sp_c1 = _spline_bounds(BRepAdaptor_Surface(c1_off))
        self.assertEqual(sp_c1.whole[5], 'lipschitz')
        self.assertEqual(sp_c1.local(0.4, 0.6, 0.1, 0.9)[5], 'lipschitz')
        self.assertEqual(len(sp_c1.local(0.1, 0.4, 0.1, 0.9)), 5)

    def test_offset_surface_export_watertight_and_certified(self):
        import cadquery as cq
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
        from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BezierSurface,
            Geom_ConicalSurface,
            Geom_CylindricalSurface,
            Geom_OffsetSurface,
            Geom_Plane,
            Geom_SphericalSurface,
            Geom_SurfaceOfLinearExtrusion,
            Geom_SurfaceOfRevolution,
            Geom_ToroidalSurface,
        )
        from OCP.gp import gp_Ax1, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
        from OCP.TopLoc import TopLoc_Location
        from support.spline_solids import offset_surface_solid

        Points, _, _, Points2, Reals2 = _ocp_arrays()
        ax3 = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        cp = Points(1, 3)
        for i, c in enumerate(((5.0, 0.0, 0.0), (8.0, 0.0, 4.0), (6.0, 0.0, 8.0)), 1):
            cp.SetValue(i, gp_Pnt(*c))
        mer_bez = Geom_BezierCurve(cp)

        poles = Points2(1, 3, 1, 3)
        weights = Reals2(1, 3, 1, 3)
        for i in range(1, 4):
            for j in range(1, 4):
                x, y = (i - 2) * 5.0, (j - 2) * 5.0
                z = 2.0 - 0.04 * (x * x + y * y) + 0.02 * x * y
                poles.SetValue(i, j, gp_Pnt(x, y, z))
                weights.SetValue(i, j, 0.75 if (i == 2 and j == 2) else 1.0)
        rat_bez_s = Geom_BezierSurface(poles, weights)

        saddle_off = offset_surface_solid()
        trsf = gp_Trsf()
        trsf.SetRotation(gp_Ax1(gp_Pnt(10.0, 20.0, 30.0), gp_Dir(1.0, 2.0, 3.0)), 0.7)
        t2 = gp_Trsf()
        t2.SetTranslation(gp_Vec(120.0, -40.0, 17.0))
        trsf.Multiply(t2)
        moved_saddle_off = cq.Shape.cast(saddle_off.wrapped.Moved(TopLoc_Location(trsf)))

        def prism_offset(base, d, u0, u1, v0, v1, vec):
            face = BRepBuilderAPI_MakeFace(Geom_OffsetSurface(base, d), u0, u1, v0, v1, 1e-6).Face()
            return cq.Shape.cast(BRepPrimAPI_MakePrism(face, vec).Shape())

        solids = (
            ('saddle_offset', saddle_off),
            ('saddle_offset_moved', moved_saddle_off),
            ('plane+1', prism_offset(Geom_Plane(ax3), 1.0, 0.0, 6.0, 0.0, 6.0, gp_Vec(0.0, 0.0, -4.0))),
            (
                'cyl+1',
                prism_offset(
                    Geom_CylindricalSurface(ax3, 5.0), 1.0, 0.0, math.pi / 2, 0.0, 6.0, gp_Vec(-2.0, -2.0, 0.0)
                ),
            ),
            (
                'cyl-1.5',
                prism_offset(
                    Geom_CylindricalSurface(ax3, 5.0), -1.5, 0.0, math.pi / 2, 0.0, 6.0, gp_Vec(-2.0, -2.0, 0.0)
                ),
            ),
            (
                'sphere+1',
                prism_offset(
                    Geom_SphericalSurface(ax3, 5.0), 1.0, 0.0, math.pi / 2, -0.5, 0.5, gp_Vec(-2.0, -2.0, 0.0)
                ),
            ),
            (
                'sphere-1.5',
                prism_offset(
                    Geom_SphericalSurface(ax3, 5.0), -1.5, 0.0, math.pi / 2, -0.5, 0.5, gp_Vec(-2.0, -2.0, 0.0)
                ),
            ),
            (
                'cone+1',
                prism_offset(
                    Geom_ConicalSurface(ax3, math.radians(20.0), 4.0),
                    1.0,
                    0.0,
                    math.pi / 2,
                    0.0,
                    5.0,
                    gp_Vec(-2.0, -2.0, 0.0),
                ),
            ),
            (
                'cone-1.5',
                prism_offset(
                    Geom_ConicalSurface(ax3, math.radians(20.0), 4.0),
                    -1.5,
                    0.0,
                    math.pi / 2,
                    0.0,
                    5.0,
                    gp_Vec(-2.0, -2.0, 0.0),
                ),
            ),
            (
                'torus+1',
                prism_offset(
                    Geom_ToroidalSurface(ax3, 10.0, 3.0), 1.0, 0.0, math.pi / 2, -0.5, 0.5, gp_Vec(-2.0, -2.0, 0.0)
                ),
            ),
            (
                'torus-1.5',
                prism_offset(
                    Geom_ToroidalSurface(ax3, 10.0, 3.0), -1.5, 0.0, math.pi / 2, -0.5, 0.5, gp_Vec(-2.0, -2.0, 0.0)
                ),
            ),
            (
                'ext+0.8',
                prism_offset(
                    Geom_SurfaceOfLinearExtrusion(mer_bez, gp_Dir(0.0, 1.0, 0.0)),
                    0.8,
                    0.0,
                    1.0,
                    0.0,
                    5.0,
                    gp_Vec(-3.0, 0.0, 0.0),
                ),
            ),
            (
                'rev+0.8',
                prism_offset(
                    Geom_SurfaceOfRevolution(mer_bez, gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))),
                    0.8,
                    0.0,
                    math.pi / 2,
                    0.0,
                    1.0,
                    gp_Vec(-3.0, -3.0, 0.0),
                ),
            ),
            ('rat_bez+0.8', prism_offset(rat_bez_s, 0.8, 0.0, 1.0, 0.0, 1.0, gp_Vec(0.0, 0.0, -5.0))),
            ('rat_bez-0.8', prism_offset(rat_bez_s, -0.8, 0.0, 1.0, 0.0, 1.0, gp_Vec(0.0, 0.0, -5.0))),
        )
        for label, solid in solids:
            with self.subTest(solid=label):
                self._assert_certified_watertight(solid, max_error_mm=0.01)

    def test_offset_surface_refusals_name_face_and_cause(self):
        import cadquery as cq
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BezierSurface,
            Geom_ConicalSurface,
            Geom_CylindricalSurface,
            Geom_OffsetSurface,
            Geom_SphericalSurface,
            Geom_SurfaceOfRevolution,
            Geom_ToroidalSurface,
        )
        from OCP.GeomAdaptor import GeomAdaptor_Surface
        from OCP.gp import gp_Ax1, gp_Ax3, gp_Dir, gp_Pnt
        from camlib._cad_surface import export_curved_solid
        from support.spline_solids import folded_sheet_block, singular_offset_surface_solid

        Points, _, _, Points2, _ = _ocp_arrays()
        ax3 = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))

        # Degenerate or inverted analytic offsets are refused cleanly.
        for base, d, pattern in (
            (Geom_CylindricalSurface(ax3, 5.0), -6.0, r'offset cylinder radius must stay positive'),
            (Geom_SphericalSurface(ax3, 5.0), -5.0, r'offset sphere radius must stay positive'),
            (Geom_SphericalSurface(ax3, 5.0), -6.0, r'offset sphere radius must stay positive'),
        ):
            face = cq.Shape.cast(
                BRepBuilderAPI_MakeFace(Geom_OffsetSurface(base, d), 0.0, math.pi, -0.5, 0.5, 1e-6).Face()
            )
            with self.assertRaisesRegex(ValueError, rf'face \d+ \(OFFSET, .*{pattern}'):
                export_curved_solid(face, max_error_mm=0.01, max_facets=None, source={}, cancel=None)

        cone = Geom_ConicalSurface(ax3, math.radians(20.0), 4.0)
        with self.assertRaisesRegex(ValueError, r'offset cone crosses or collapses at apex'):
            _surface_bounds(GeomAdaptor_Surface(Geom_OffsetSurface(cone, -5.0), 0.0, math.pi, 0.0, 5.0))
        with self.assertRaisesRegex(ValueError, r'endless CAD offset cone'):
            _surface_bounds(GeomAdaptor_Surface(Geom_OffsetSurface(cone, 1.0)))
        for tor, d in (
            (Geom_ToroidalSurface(ax3, 10.0, 3.0), -3.0),
            (Geom_ToroidalSurface(ax3, 10.0, 3.0), -4.0),
            (Geom_ToroidalSurface(ax3, 2.0, 3.0), 1.0),
        ):
            with self.assertRaisesRegex(ValueError, r'offset torus requires regular basis'):
                _surface_bounds(GeomAdaptor_Surface(Geom_OffsetSurface(tor, d), 0.0, math.pi, 0.0, math.pi))

        # C0 basis B-spline (discontinuous normal) is refused by face name.
        fold_surf = next(
            BRepAdaptor_Surface(f.wrapped).Surface().Surface()
            for f in folded_sheet_block().Faces()
            if f.geomType() == 'BSPLINE'
        )
        fold_off = cq.Shape.cast(BRepBuilderAPI_MakeFace(Geom_OffsetSurface(fold_surf, 0.3, True), 1e-6).Face())
        with self.assertRaisesRegex(ValueError, r'face \d+ \(OFFSET, .*C0 U-knot'):
            export_curved_solid(fold_off, max_error_mm=0.01, max_facets=None, source={}, cancel=None)

        # Pinched Bezier solid (singular normal along edge) is refused by face name.
        with self.assertRaisesRegex(ValueError, r'face \d+ \(OFFSET, .*cannot certify positive basis normal norm'):
            export_surface_mesh(singular_offset_surface_solid(), max_error_mm=0.01)

        # Off-center interior singularity (Fu = 0 at u = 0.3, neither corner nor midpoint) is refused.
        ip2 = Points2(1, 4, 1, 2)
        b_off = (-0.027, 0.063, -0.147, 0.343)
        for i in range(1, 5):
            for j, y in enumerate((0.0, 5.0), 1):
                ip2.SetValue(i, j, gp_Pnt(10.0 * b_off[i - 1], y, 0.0))
        off_sing = BRepBuilderAPI_MakeFace(Geom_OffsetSurface(Geom_BezierSurface(ip2), 0.5), 1e-6).Face()
        with self.assertRaisesRegex(ValueError, r'cannot certify positive basis normal norm'):
            _surface_bounds(BRepAdaptor_Surface(off_sing))

        # Revolution offset whose meridian touches the axis is refused by face name.
        cp_pole = Points(1, 3)
        for i, c in enumerate(((0.0, 0.0, 0.0), (4.0, 0.0, 2.0), (6.0, 0.0, 6.0)), 1):
            cp_pole.SetValue(i, gp_Pnt(*c))
        rev_pole = Geom_SurfaceOfRevolution(
            Geom_BezierCurve(cp_pole), gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        )
        rev_pole_off = cq.Shape.cast(
            BRepBuilderAPI_MakeFace(Geom_OffsetSurface(rev_pole, 0.5), 0.0, math.pi, 0.0, 1.0, 1e-6).Face()
        )
        with self.assertRaisesRegex(ValueError, r'face \d+ \(OFFSET, .*cannot certify positive revolution normal norm'):
            export_curved_solid(rev_pole_off, max_error_mm=0.01, max_facets=None, source={}, cancel=None)

        # Negative-nappe cone offset crossing the apex is refused (RefRadius + d*cos(a) < 0
        # so EquivalentSurface is null on both OCCT 7.9 and OCCT 8.0).
        cone_neg_apex = Geom_ConicalSurface(ax3, 0.5, 1.0)
        with self.assertRaisesRegex(ValueError, r'offset cone crosses or collapses at apex'):
            _surface_bounds(GeomAdaptor_Surface(Geom_OffsetSurface(cone_neg_apex, -2.0), 0.0, math.pi, -10.0, -4.0))

        # Non-unit TopLoc_Location scale factor is refused cleanly.
        from OCP.gp import gp_Trsf
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS

        scale2 = gp_Trsf()
        scale2.SetScale(gp_Pnt(0.0, 0.0, 0.0), 2.0)
        scaled_cyl = TopoDS.Face(
            BRepBuilderAPI_MakeFace(
                Geom_OffsetSurface(Geom_CylindricalSurface(ax3, 5.0), 2.0), 0.0, math.pi, 0.0, 5.0, 1e-6
            )
            .Face()
            .Moved(TopLoc_Location(scale2))
        )
        with self.assertRaisesRegex(ValueError, r'non-unit TopLoc_Location scale factor'):
            _surface_bounds(BRepAdaptor_Surface(scaled_cyl))

    def test_offset_surface_negative_nappe_and_mirrored_handedness(self):
        """Regression tests for negative-nappe cones, left-handed mirrored analytic bases
        (`BRepBuilderAPI_Transform(..., copy=True)`), and reflected `Moved(mirror)` faces."""
        from OCP.BRepAdaptor import BRepAdaptor_Surface
        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform
        from OCP.Geom import (
            Geom_BezierCurve,
            Geom_BezierSurface,
            Geom_Circle,
            Geom_ConicalSurface,
            Geom_CylindricalSurface,
            Geom_OffsetSurface,
            Geom_SphericalSurface,
            Geom_SurfaceOfLinearExtrusion,
            Geom_SurfaceOfRevolution,
            Geom_ToroidalSurface,
        )
        from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS
        from camlib._cad_surface import _local_bounds, _spline_bounds

        Points, _, _, Points2, _ = _ocp_arrays()
        ax3 = gp_Ax3(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        mir = gp_Trsf()
        mir.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)))

        rev_cp = Points(1, 3)
        for i, c in enumerate(((4.0, 0.0, 0.0), (5.5, 0.0, 3.0), (4.5, 0.0, 6.0)), 1):
            rev_cp.SetValue(i, gp_Pnt(*c))
        rev_bez = Geom_SurfaceOfRevolution(
            Geom_BezierCurve(rev_cp), gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0))
        )

        bs_pts = Points2(1, 3, 1, 3)
        for i, x in enumerate((0.0, 5.0, 10.0), 1):
            for j, y in enumerate((0.0, 5.0, 10.0), 1):
                z = 1.5 if (i == 2 and j == 2) else (0.4 if (i == 2 or j == 2) else 0.0)
                bs_pts.SetValue(i, j, gp_Pnt(x, y, z))
        bez_surf = Geom_BezierSurface(bs_pts)

        cases = (
            ('neg_cone_pos', Geom_ConicalSurface(ax3, 0.5, 1.0), 0.5, 0.0, math.pi, -10.0, -4.0),
            ('neg_cone_neg', Geom_ConicalSurface(ax3, 0.5, 1.0), -0.5, 0.0, math.pi, -10.0, -4.0),
            ('pos_cone', Geom_ConicalSurface(ax3, 0.5, 4.0), 2.0, 0.0, math.pi, 0.0, 5.0),
            ('cyl', Geom_CylindricalSurface(ax3, 5.0), 2.0, 0.0, math.pi, 0.0, 5.0),
            ('sphere', Geom_SphericalSurface(ax3, 5.0), 2.0, 0.0, math.pi, -0.5, 0.5),
            ('torus', Geom_ToroidalSurface(ax3, 10.0, 3.0), 2.0, 0.0, math.pi, -0.5, 0.5),
            (
                'ext_circle',
                Geom_SurfaceOfLinearExtrusion(
                    Geom_Circle(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 5.0), gp_Dir(0.0, 0.0, 1.0)
                ),
                2.0,
                0.0,
                math.pi,
                0.0,
                5.0,
            ),
            ('rev_bezier', rev_bez, 0.5, 0.0, math.pi, 0.0, 1.0),
            ('bezier_surf', bez_surf, 0.5, 0.0, 1.0, 0.0, 1.0),
        )
        for label, base, d, u0, u1, v0, v1 in cases:
            plain = BRepBuilderAPI_MakeFace(Geom_OffsetSurface(base, d), u0, u1, v0, v1, 1e-6).Face()
            moved_mir = TopoDS.Face(plain.Moved(TopLoc_Location(mir)))
            copied_mir = TopoDS.Face(BRepBuilderAPI_Transform(plain, mir, True).Shape())
            double_mir = TopoDS.Face(copied_mir.Moved(TopLoc_Location(mir)))
            for variant, face in (
                ('plain', plain),
                ('moved_mirror', moved_mir),
                ('transform_mirror', copied_mir),
                ('transform_and_moved_mirror', double_mir),
            ):
                ad = BRepAdaptor_Surface(face)
                sp = _spline_bounds(ad)
                whole = _surface_bounds(ad, sp)
                loc_fn = _local_bounds(ad)
                with self.subTest(case=label, variant=variant):
                    for ku in range(5):
                        u = u0 + (u1 - u0) * (ku + 0.37) / 5.0
                        for kv in range(5):
                            v = v0 + (v1 - v0) * (kv + 0.41) / 5.0
                            p, du, dv, duu, dvv, duv = gp_Pnt(), gp_Vec(), gp_Vec(), gp_Vec(), gp_Vec(), gp_Vec()
                            ad.D2(u, v, p, du, dv, duu, dvv, duv)
                            self.assertLessEqual(du.Magnitude(), whole[0] + 1e-9)
                            self.assertLessEqual(dv.Magnitude(), whole[1] + 1e-9)
                            self.assertLessEqual(duu.Magnitude(), whole[2] + 1e-9)
                            self.assertLessEqual(duv.Magnitude(), whole[3] + 1e-9)
                            self.assertLessEqual(dvv.Magnitude(), whole[4] + 1e-9)
                            if loc_fn is not None:
                                lb = loc_fn(max(v0, v - 0.5), min(v1, v + 0.5))
                                self.assertLessEqual(du.Magnitude(), lb[0] + 1e-9)
                                self.assertLessEqual(duu.Magnitude(), lb[2] + 1e-9)
