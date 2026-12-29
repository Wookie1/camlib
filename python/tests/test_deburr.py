"""Deburr (#11, #92, #93, #94): the top and accessible side edges of a part
are broken to the requested size with a chamfer, ball-end or bull-nose mill,
next to vertical or drafted walls, sloped edges with a ball and vertical ones
with the side of a ball-end or bull-nose mill (#750); every convex
edge is accounted for; concave, already broken (filleted) and unreachable
stretches are reported, never silently dropped."""

import math
import unittest

from camlib import Deburr, Job, OperationNode, Pocket, Setup, StockSpec
from camlib.operations import HelicalEntry
from camlib.simulation import OperationUpdate
from camlib.tools import BallEndMill, BullEndMill, ChamferMill, EndMill, HolderSection, ToolAssembly

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

EM6 = ToolAssembly(
    "em6",
    EndMill("em6", diameter=6, flute_length=18, overall_length=60, shank_diameter=6, center_cutting=True),
    30,
    100,
    (HolderSection(30, 100, 8, 12),),
)
C90 = ToolAssembly(
    "c90",
    ChamferMill(
        "c90",
        angle=90,
        tip_diameter=0.2,
        diameter=6,
        flute_length=4,
        overall_length=50,
        center_cutting=True,
        shank_diameter=6,
    ),
    20,
    60,
    (HolderSection(20, 60, 8, 16),),
)


B3 = ToolAssembly(
    "b3",
    BallEndMill("b3", diameter=3, flute_length=6, overall_length=50, shank_diameter=3),
    20,
    60,
    (HolderSection(20, 60, 8, 16),),
)
R4 = ToolAssembly(
    "r4",
    BullEndMill(
        "r4", corner_radius=1, diameter=4, flute_length=6, overall_length=50, shank_diameter=4, center_cutting=True
    ),
    20,
    60,
    (HolderSection(20, 60, 8, 16),),
)


def part():
    # A 40 x 30 x 10 block with a 20 x 10 pocket 4 deep.
    return (
        cq.Workplane("XY")
        .box(40, 30, 10, centered=False)
        .cut(cq.Workplane("XY").box(20, 10, 4, centered=False).translate((10, 10, 6)))
    )


def job(levels, surface, region, deburr=None):
    pocket = Pocket(
        "pocket",
        EM6,
        region,
        top_z_mm=10,
        floor_z_mm=6,
        stepdown_mm=2,
        stepover_mm=2.5,
        clearance_z_mm=30,
        entry=HelicalEntry(),
        feed_mm_min=800,
        plunge_mm_min=300,
        spindle_rpm=10000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    deburr = deburr or Deburr(
        "deburr",
        C90,
        surface,
        levels,
        0.5,
        30,
        tip_clearance_mm=0.3,
        feed_mm_min=600,
        plunge_mm_min=200,
        spindle_rpm=10000,
        tool_number=2,
        length_register=2,
        coolant="flood",
    )
    setup = Setup(
        "top",
        StockSpec((0, 0, 0), (40, 30, 10), 0.1),
        (EM6, deburr.tool),
        (OperationNode(pocket, sources=()), OperationNode(deburr, sources=())),
        (0, 0, 40),
    )
    return Job("deburr", "1", (setup,))


def _chamfer_top(solid, top_leg, wall_leg):
    """The solid with its top face's edges chamfered top_leg on the top face
    and wall_leg on the walls (CadQuery's two lengths go to the faces in an
    order of its own: the one that leaves the top face as asked is kept)."""
    for first, second in ((top_leg, wall_leg), (wall_leg, top_leg)):
        chamfered = solid.faces(">Z").edges().chamfer(first, second)
        top = chamfered.faces(">Z").val()
        expected = solid.faces(">Z").val().Area()
        box = solid.faces(">Z").val().BoundingBox()
        # Each side moves in by top_leg.
        width, depth = box.xlen - 2 * top_leg, box.ylen - 2 * top_leg
        if abs(top.Area() - width * depth) < 1e-6 * expected:
            return chamfered
    raise AssertionError("CadQuery's chamfer did not leave the requested top leg")


@unittest.skipIf(cq is None, "CadQuery is required")
def break_against_fillet(solid, edges, motions, ball, radius):
    """(how far the tool goes past the fillet of ``radius`` on these edges, how far it stays short of touching it), mm:
    over points of each edge, with the solid's own faces there, along the fillet's arc from face to face. Nothing of
    camlib's is asked but where it moves the tool: a ball and its shank, upright."""
    import numpy as np

    places = []
    for m in motions:
        if m["kind"] == "rapid":
            continue
        a, b = np.array(m["curve"]["start"]), np.array(m["curve"]["end"])
        n = max(2, int(np.linalg.norm(b - a) / 0.04) + 1)
        places.append(a + (b - a) * np.linspace(0, 1, n)[:, None])
    places = np.concatenate(places) + [0, 0, ball]

    def inside(p):
        """How deep a point is in the tool, at the worst: negative outside it."""
        d = places - p
        across = np.hypot(d[:, 0], d[:, 1])
        return ball - np.min(np.where(p[2] > places[:, 2], across, np.linalg.norm(d, axis=1)))

    beyond = short = -math.inf
    for edge in edges:
        shape = solid.val().Edges()[int(edge.id.split("-")[1])]
        faces = [f for f in solid.val().Faces() if any(shape.isSame(e) for e in f.Edges())]
        for t in np.linspace(0.03, 0.97, 40):
            e = shape.positionAt(t)
            n1, n2 = (np.array(f.normalAt(e).normalized().toTuple()) for f in faces)
            b = (n1 + n2) / np.linalg.norm(n1 + n2)
            centre = np.array(e.toTuple()) - b * radius / (b @ n1)
            depths = []
            for s in np.linspace(0, 1, 9):
                w = (1 - s) * n1 + s * n2
                depths.append(inside(centre + radius * w / np.linalg.norm(w)))
            beyond, short = max(beyond, *depths), max(short, -max(depths))
    return beyond, short


def deepest_past_fillets(solid, edges, motions, ball, radius):
    """How deep the tool goes into the part as CadQuery finishes it, mm (0: no deeper than 0.004): over points of the
    solid with each edge filleted by itself, those no other edge's fillet takes away. Unlike ``break_against_fillet``
    it holds where the faces bend across the break, and at corners, where one break runs into the next."""
    import numpy as np
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_OUT

    shape = solid.val()
    filleted = [shape.fillet(radius, [shape.Edges()[int(e.id.split("-")[1])]]) for e in edges]
    assert all(f.isValid() and f.Volume() < shape.Volume() for f in filleted)
    inside = [BRepClass3d_SolidClassifier(f.Solids()[0].wrapped) for f in filleted]
    places = []
    for m in motions:
        if m["kind"] != "rapid":
            a, b = np.array(m["curve"]["start"]), np.array(m["curve"]["end"])
            n = max(2, int(np.linalg.norm(b - a) / 0.04) + 1)
            places.append(a + (b - a) * np.linspace(0, 1, n)[:, None])
    places = np.concatenate(places) + [0, 0, ball]
    places = places[places[:, 2] < shape.BoundingBox().zmax + ball]
    worst = 0.0
    for f in filleted:
        vertices, triangles = f.tessellate(0.002, 0.05)
        vertices = np.array([v.toTuple() for v in vertices])
        points = np.concatenate([vertices, vertices[np.array(triangles)].mean(1)])
        for part in np.array_split(points, len(points) // 400 + 1):
            d = places[None] - part[:, None]
            across = np.hypot(d[..., 0], d[..., 1])
            depth = ball - np.where(d[..., 2] < 0, across, np.hypot(across, d[..., 2])).min(1)
            for i in np.argsort(-depth):
                if depth[i] <= max(worst, 0.004):
                    break
                for c in inside:
                    c.Perform(gp_Pnt(*map(float, part[i])), 2e-3)
                    if c.State() == TopAbs_OUT:
                        break
                else:
                    worst = float(depth[i])
    return worst


class DeburrTest(unittest.TestCase):
    def test_pocketed_part_edges_are_broken_and_concave_edges_reported(self):
        from camlib.cadquery import deburr_levels, export_floor_region, export_surface_mesh

        solid = part()
        levels = deburr_levels(solid, source={"test": "deburr"})
        # The top (with the pocket's outline as a hole) and the pocket floor.
        self.assertEqual([level.z_mm for level in levels], [10, 6])
        floor = levels[1].regions[0]
        surface = export_surface_mesh(solid, max_error_mm=0.001)
        pocket_region = export_floor_region(
            next(f for f in solid.val().Faces() if f.normalAt().z > 0.999 and abs(f.Center().z - 6) < 1e-9),
            name="pocket",
            source={"test": "deburr"},
        )
        self.assertEqual(
            floor.components[0].outer.vertices.__len__(), pocket_region.components[0].outer.vertices.__len__()
        )
        report = None
        with job(levels, surface, pocket_region).regenerate() as run:
            for event in run:
                update = event.update
                if isinstance(update, OperationUpdate) and update.stage == "end" and update.operation == "deburr":
                    report = update.report
            self.assertTrue(run.finished)
            state = run.states["top"]
        # Material: the stock against the part with its top edges chamfered
        # 0.5 x 45 degrees (the requested break).
        from camlib.cadquery import export_inner_patches
        from camlib.export import material_status
        from camlib.material import Options, SurfaceTarget, Verifier

        broken = solid.faces(">Z").edges().chamfer(0.5)
        target = SurfaceTarget(
            "deburred",
            "1",
            export_surface_mesh(broken, max_error_mm=0.001),
            0,
            inner_patches=export_inner_patches(broken),
        )
        material = Verifier(target, Options(max_findings=4096)).check(state)
        self.assertEqual(material["gouge"]["definite_cells"], 0, material["gouge"])
        # Not a violation; possible-only cells remain where the target's
        # height varies inside a stock cell (the 45 degree breaks, walls).
        self.assertNotEqual(material_status(material), "violation")
        # The same stock against the sharp part is a definite excess: the
        # check sees the breaks.
        sharp = SurfaceTarget(
            "sharp", "1", export_surface_mesh(solid, max_error_mm=0.001), 0, inner_patches=export_inner_patches(solid)
        )
        self.assertEqual(material_status(Verifier(sharp, Options(max_findings=64)).check(state)), "violation")
        self.assertEqual(report["levels"], 2)
        # Every convex edge (the block's top and the pocket's rim) is broken.
        self.assertEqual(report["unreachable_length_mm"], 0)
        # The tool axis runs 0.405 out from each edge (tip radius 0.1 + tip
        # clearance 0.3 + half the boundary tolerance): round the block's
        # corners, and inside the pocket a rectangle 0.405 smaller each side.
        import math

        offset = 0.1 + 0.3 + 0.005
        expected = (2 * (40 + 30) + 2 * math.pi * offset) + (2 * (20 + 10) - 8 * offset)
        self.assertAlmostEqual(report["cut_length_mm"], expected, delta=0.01)
        # The pocket floor's boundary is concave all round: reported, not cut.
        self.assertGreater(report["concave_length_mm"], 2 * (20 + 10) - 1)
        self.assertTrue(all("concave" in s["reason"] for s in report["skipped"]))

    def test_ball_and_bull_nose_breaks_stay_inside_the_filleted_part(self):
        from camlib.cadquery import deburr_levels, export_inner_patches, export_surface_mesh
        from camlib.export import material_status
        from camlib.material import Options, SurfaceTarget, Verifier

        solid = part()
        levels = deburr_levels(solid, source={"test": "deburr"})
        surface = export_surface_mesh(solid, max_error_mm=0.001)
        pocket_region = levels[1].regions[0]
        sharp = SurfaceTarget(
            "sharp", "1", export_surface_mesh(solid, max_error_mm=0.001), 0, inner_patches=export_inner_patches(solid)
        )
        # A ball given the fillet to stay inside; a bull-nose given the leg.
        for tool, size in ((B3, {"break_radius_mm": 0.8}), (R4, {"width_mm": 0.4})):
            with self.subTest(tool=tool.id):
                deburr = Deburr(
                    "deburr",
                    tool,
                    surface,
                    levels,
                    size.get("width_mm"),
                    30,
                    tip_clearance_mm=0.3,
                    break_radius_mm=size.get("break_radius_mm"),
                    feed_mm_min=600,
                    plunge_mm_min=200,
                    spindle_rpm=10000,
                    tool_number=2,
                    length_register=2,
                    coolant="flood",
                )
                report = None
                with job(levels, surface, pocket_region, deburr).regenerate() as run:
                    for event in run:
                        update = event.update
                        if (
                            isinstance(update, OperationUpdate)
                            and update.stage == "end"
                            and update.operation == "deburr"
                        ):
                            report = update.report
                    self.assertTrue(run.finished)
                    state = run.states["top"]
                self.assertEqual(report["break_profile"], "arc")
                self.assertEqual(report["unreachable_length_mm"], 0)
                # The pocket floor's boundary is concave all round: reported.
                self.assertGreater(report["concave_length_mm"], 2 * (20 + 10) - 1)
                self.assertTrue(all("concave" in s["reason"] for s in report["skipped"]))
                if "break_radius_mm" in size:
                    self.assertAlmostEqual(report["fillet_radius_mm"], 0.8, places=12)
                else:
                    self.assertAlmostEqual(report["face_width_mm"], 0.4, places=12)
                    self.assertAlmostEqual(report["wall_depth_mm"], 0.4, places=12)
                # Material: against the part filleted (CadQuery) with the
                # fillet the break stays inside, no definite gouge.
                rho = report["fillet_radius_mm"]
                filleted = solid.faces(">Z").edges().fillet(rho)
                target = SurfaceTarget(
                    "filleted",
                    "1",
                    export_surface_mesh(filleted, max_error_mm=0.001),
                    0,
                    inner_patches=export_inner_patches(filleted),
                )
                material = Verifier(target, Options(max_findings=4096)).check(state)
                self.assertEqual(material["gouge"]["definite_cells"], 0, material["gouge"])
                # Against the sharp part the breaks are a definite violation.
                self.assertEqual(material_status(Verifier(sharp, Options(max_findings=64)).check(state)), "violation")

    def _deburr_only(self, solid, width_mm=0.5, tool=C90):
        """Runs Deburr alone on a block of stock around ``solid`` (the stock
        outside the part is not machined first: only gouges are checked)."""
        from camlib.cadquery import deburr_levels, export_surface_mesh

        levels = deburr_levels(solid, source={"test": "deburr"})
        surface = export_surface_mesh(solid, max_error_mm=0.001)
        box = solid.val().BoundingBox()
        op = Deburr(
            "deburr",
            tool,
            surface,
            levels,
            width_mm,
            30,
            tip_clearance_mm=0.3,
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=10000,
            tool_number=2,
            length_register=2,
            coolant="flood",
        )
        setup = Setup(
            "top",
            StockSpec((box.xmin - 4, box.ymin - 4, box.zmin), (box.xmax + 4, box.ymax + 4, box.zmax), 0.1),
            (tool,),
            (OperationNode(op, sources=()),),
            (box.xmin - 4, box.ymin - 4, 40),
        )
        report = None
        with Job("deburr", "1", (setup,)).regenerate() as run:
            for event in run:
                update = event.update
                if isinstance(update, OperationUpdate) and update.stage == "end" and update.operation == "deburr":
                    report = update.report
            self.assertTrue(run.finished)
            state = run.states["top"]
        return report, state

    def test_drafted_block_is_broken_all_round_to_the_requested_width(self):
        from camlib.cadquery import export_inner_patches, export_surface_mesh
        from camlib.material import Options, SurfaceTarget, Verifier

        draft = 5
        solid = cq.Workplane("XY").rect(30, 20).extrude(10, taper=draft)
        report, state = self._deburr_only(solid)
        self.assertEqual(report["skipped"], [])
        self.assertEqual(report["unreachable_length_mm"], 0)
        (level,) = report["level_details"]
        self.assertAlmostEqual(level["max_wall_draft_deg"], draft, places=6)
        # The cone (45 degrees) ends the break on the drafted wall at depth
        # h = w / (tan 45 - tan 5); its lower edge keeps the tip clearance:
        # the axis is at least h tan 5 further out than for a vertical wall,
        # and at most w k / (1 - k), k = sqrt 2 tan 5, where the drafted
        # corner edges lean out sqrt 2 times as far.
        t = math.tan(math.radians(draft))
        h, k = 0.5 / (1 - t), math.sqrt(2) * t
        x = level["axis_offset_mm"]
        self.assertTrue(0.4 + h * t - 1e-9 <= x <= 0.4 + 0.5 * k / (1 - k) + 1e-9, level)
        # The face width is exact: the cone's radius at the face is x + 0.5.
        self.assertAlmostEqual(level["tip_z_mm"], 10 - (x + 0.5 - 0.1), places=9)
        # Material: against the part chamfered by CadQuery with those legs
        # (0.5 on the top face, h / cos(draft) along the drafted wall).
        chamfered = _chamfer_top(solid, 0.5, h / math.cos(math.radians(draft)))
        target = SurfaceTarget(
            "chamfered",
            "1",
            export_surface_mesh(chamfered, max_error_mm=0.001),
            0,
            inner_patches=export_inner_patches(chamfered),
        )
        material = Verifier(target, Options(max_findings=4096)).check(state)
        self.assertEqual(material["gouge"]["definite_cells"], 0, material["gouge"])

    def test_draft_beyond_the_half_angle_is_reported(self):
        solid = cq.Workplane("XY").rect(30, 20).extrude(2, taper=50)
        report, _ = self._deburr_only(solid)
        self.assertEqual(report["runs"], 0)
        self.assertGreater(report["unreachable_length_mm"], 2 * (30 + 20) - 2 * 4 * 2 * math.tan(math.radians(50)))
        self.assertTrue(all("drafted too steeply" in s["reason"] for s in report["skipped"]), report["skipped"])

    def test_filleted_edges_are_reported_as_already_broken(self):
        # A block with its two long top edges filleted: those count as broken.
        solid = cq.Workplane("XY").box(30, 20, 10, centered=False).edges("|X and >Z").fillet(1)
        report, _ = self._deburr_only(solid)
        broken = [s for s in report["skipped"] if "already broken" in s["reason"]]
        # Both long edges (30 each) and the path's corner arcs around them.
        self.assertGreater(report["already_broken_length_mm"], 2 * 30)
        self.assertTrue(broken)
        # The sharp short edges are cut; only where the cone would reach the
        # fillet's end (a curved edge, #94) next to each corner are they not.
        self.assertGreater(report["cut_length_mm"], 2 * 18 - 4 * 2)
        self.assertLess(report["unreachable_length_mm"], 4 * 2)

    def test_every_convex_edge_is_accounted_for_and_sloped_edges_are_broken(self):
        from camlib.cadquery import deburr_edges, deburr_levels, export_inner_patches, export_surface_mesh
        from camlib.export import material_status
        from camlib.material import Options, SurfaceTarget, Verifier

        # A block 40 x 20: flat top Z10 for x in 20..40, rising on a slope
        # to Z16 at x = 0 (a concave edge at x = 20).
        solid = cq.Workplane("XZ").polyline([(0, 0), (40, 0), (40, 10), (20, 10), (0, 16)]).close().extrude(-20)
        edges = deburr_edges(solid)
        # Bottom 4, the flat top's 3 and the slope's top edge: horizontal;
        # the slope's 2 sides: sloped; the 4 corners: vertical. The valley
        # at x = 20 is concave: not listed.
        self.assertEqual(sorted(e.kind for e in edges), ["horizontal"] * 8 + ["sloped"] * 2 + ["vertical"] * 4)
        levels = deburr_levels(solid)
        surface = export_surface_mesh(solid, max_error_mm=0.001)
        # The stock is not machined to the part first: flutes long enough to
        # reach the lowest edge through it.
        ball = ToolAssembly(
            "b3l",
            BallEndMill("b3l", diameter=3, flute_length=18, overall_length=50, shank_diameter=3),
            20,
            60,
            (HolderSection(20, 60, 8, 16),),
        )
        deburr = Deburr(
            "deburr",
            ball,
            surface,
            levels,
            None,
            30,
            tip_clearance_mm=0.3,
            break_radius_mm=0.8,
            edges=edges,
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=10000,
            tool_number=2,
            length_register=2,
            coolant="flood",
        )
        box = solid.val().BoundingBox()
        setup = Setup(
            "top",
            StockSpec((box.xmin - 4, box.ymin - 4, box.zmin), (box.xmax + 4, box.ymax + 4, box.zmax), 0.1),
            (ball,),
            (OperationNode(deburr, sources=()),),
            (box.xmin - 4, box.ymin - 4, 40),
        )
        report = None
        with Job("deburr", "1", (setup,)).regenerate() as run:
            for event in run:
                update = event.update
                if isinstance(update, OperationUpdate) and update.stage == "end" and update.operation == "deburr":
                    report = update.report
            self.assertTrue(run.finished)
            state = run.states["top"]
        # Every listed edge is accounted for: cut, or not with a reason.
        by_id = {e["id"]: e for e in report["edges"]}
        self.assertEqual(sorted(by_id), sorted(e.id for e in edges))
        for edge in edges:
            entry = by_id[edge.id]
            self.assertEqual(entry["kind"], edge.kind)
            if entry["status"] != "cut":
                self.assertTrue(entry["reasons"], entry)
            if edge.kind == "vertical":
                # Broken with the ball's side, down to its round end (#750).
                self.assertEqual(entry["status"], "partly cut")
                self.assertAlmostEqual(entry["cut_length_mm"], entry["length_mm"] - 1.5, delta=1e-3)
                self.assertIn("round end", entry["reasons"][0])
            elif max(p[2] for p in edge.points) < 1e-9:
                # The bottom edges: a face next to them faces down.
                self.assertEqual(entry["status"], "skipped")
                self.assertIn("faces down", entry["reasons"][0])
            else:
                # The top edges, sloped or horizontal, are broken; the flat
                # top's stop where the slope rises from it.
                self.assertIn(entry["status"], ("cut", "partly cut"), entry)
                self.assertGreater(entry["cut_length_mm"], 0.5 * entry["length_mm"], entry)
        sloped = [by_id[e.id] for e in edges if e.kind == "sloped"]
        self.assertTrue(all(e["cut_length_mm"] > 0.75 * e["length_mm"] for e in sloped), sloped)
        # Material: against the part with the broken edges filleted 0.8 by
        # CadQuery (the fillet the breaks stay inside), no definite gouge;
        # against the sharp part, a violation.
        cut_ids = {e.id for e in edges if by_id[e.id]["cut_length_mm"] > 0}
        cut_edges = [edge for index, edge in enumerate(solid.val().Edges()) if f"edge-{index}" in cut_ids]
        filleted = cq.Workplane("XY").add(solid.val().fillet(0.8, cut_edges))
        target = SurfaceTarget(
            "filleted",
            "1",
            export_surface_mesh(filleted, max_error_mm=0.001),
            0,
            inner_patches=export_inner_patches(filleted),
        )
        material = Verifier(target, Options(max_findings=4096)).check(state)
        self.assertEqual(material["gouge"]["definite_cells"], 0, material["gouge"])
        sharp = SurfaceTarget(
            "sharp", "1", export_surface_mesh(solid, max_error_mm=0.001), 0, inner_patches=export_inner_patches(solid)
        )
        self.assertEqual(material_status(Verifier(sharp, Options(max_findings=64)).check(state)), "violation")

    def test_a_blocks_corners_are_broken_and_the_program_reads_back(self):
        # A block with one corner of 60 degrees, cut round to 1 mm below it.
        outline = [(5, 5), (35, 5), (25, 22.32), (5, 22.32)]
        block = cq.Workplane("XY").polyline(outline).close().extrude(8)
        # The same block on a plate, its corners ending on the plate's top.
        plate = cq.Workplane("XY").box(38, 26, 2, centered=False).translate((1, 1, -2))
        r4 = dict(diameter=4, flute_length=10, overall_length=50, shank_diameter=4, center_cutting=True)
        bull, square = BullEndMill("r4", corner_radius=0.5, **r4), EndMill("sq4", **r4)
        for solid, cutter, floor in ((block, bull, -1), (block, square, -1), (plate.union(block), square, 0)):
            with self.subTest(cutter=cutter.id, floor=floor):
                self.corners_broken(solid, cutter, floor, outline)

    def corners_broken(self, solid, cutter, floor, outline):
        from support.curved_solid import machine_for

        from camlib import Contour
        from camlib.cadquery import deburr_edges, export_inner_patches, export_surface_mesh
        from camlib.material import Options, SurfaceTarget, Verifier
        from camlib.planar import Boundary, Component, PlanarRegion

        edges = tuple(e for e in deburr_edges(solid) if e.kind == "vertical" and min(p[2] for p in e.points) > -1)
        self.assertEqual(len(edges), 4)
        em = ToolAssembly(
            "em6",
            EndMill("em6", diameter=6, flute_length=12, overall_length=60, shank_diameter=6, center_cutting=True),
            30,
            100,
            (HolderSection(30, 100, 8, 12),),
        )
        side = ToolAssembly(cutter.id, cutter, 20, 60, (HolderSection(20, 60, 8, 16),))
        common = dict(feed_mm_min=600, plunge_mm_min=200, spindle_rpm=10000, coolant="flood")
        around = Contour(
            "around",
            em,
            PlanarRegion("block", (Component(Boundary.polygon(outline)),)),
            floor,
            3,
            20,
            tool_number=1,
            length_register=1,
            **common,
        )
        deburr = Deburr(
            "deburr",
            side,
            export_surface_mesh(solid, max_error_mm=0.001),
            (),
            0.5,
            20,
            tip_clearance_mm=0.3,
            edges=edges,
            tool_number=2,
            length_register=2,
            **common,
        )
        setup = Setup(
            "top",
            StockSpec((-3, -3, -3), (43, 31, 8), 0.1),
            (em, side),
            (OperationNode(around, sources=()), OperationNode(deburr, sources=())),
            (-3, -3, 40),
        )
        work = Job("corners", "1", (setup,))
        report = None
        with work.regenerate() as run:
            for event in run:
                update = event.update
                if isinstance(update, OperationUpdate) and update.stage == "end" and update.operation == "deburr":
                    report = update.report
            state = run.states["top"]
        self.assertEqual([e["status"] for e in report["edges"]], ["cut"] * 4, report["edges"])
        # Against the block chamfered by CadQuery: legs of 0.5, no gouge.
        broken = solid.edges(cq.selectors.BoxSelector((4, 4, 0.1), (36, 26, 7.9))).chamfer(0.5)
        target = SurfaceTarget(
            "broken",
            "1",
            export_surface_mesh(broken, max_error_mm=0.001),
            min(floor, solid.val().BoundingBox().zmin) - 0.01,
            inner_patches=export_inner_patches(broken),
        )
        material = Verifier(target, Options(max_findings=4096)).check(state)
        self.assertEqual(material["gouge"]["definite_cells"], 0, material["gouge"])
        with work.post("top", machine=machine_for(work)) as posted:
            # Every block is decoded again and compared with the plan.
            posted.wait()
            status = posted.posting_status()
        self.assertEqual(status.get("error"), None, status)

    def test_curved_sloped_edges_are_broken_and_the_program_reads_back(self):
        from support.curved_solid import machine_for

        from camlib.cadquery import deburr_edges, export_surface_mesh

        def wedge(width):
            # Falling 1 in 4 toward +x, from Z14.
            return cq.Workplane("XZ").polyline([(0, 0), (40, 0), (40, 4), (0, 14)]).close().extrude(-width)

        box = cq.Workplane("XY").box(40, 30, 20, centered=False)
        hole = wedge(30).cut(cq.Workplane("XY").center(20, 15).circle(7).extrude(20))
        boss = wedge(30).intersect(cq.Workplane("XY").center(20, 15).circle(9).extrude(20))
        # Straight edges and round ones that go on into each other: one pass.
        slot = wedge(30).cut(cq.Workplane("XY").center(20, 15).slot2D(17, 8, 30).extrude(20))
        round_side = wedge(30).intersect(box.edges("|Z").fillet(6))
        ball = ToolAssembly(
            "b3l",
            BallEndMill("b3l", diameter=3, flute_length=18, overall_length=50, shank_diameter=3),
            20,
            60,
            (HolderSection(20, 60, 8, 16),),
        )
        for name, solid in (("hole", hole), ("slot", slot), ("boss", boss), ("round", round_side)):
            with self.subTest(name):
                # The top's edges, of a hole or slot only its own.
                edges = tuple(
                    e
                    for e in deburr_edges(solid)
                    if e.kind != "vertical"
                    and min(p[2] for p in e.points) > 1
                    and (name not in ("hole", "slot") or all(6 < p[0] < 34 and 3 < p[1] < 27 for p in e.points))
                )
                self.assertTrue(edges)
                self.assertTrue(any(e.face_normals for e in edges))
                deburr = Deburr(
                    "deburr",
                    ball,
                    export_surface_mesh(solid, max_error_mm=0.001),
                    (),
                    None,
                    30,
                    tip_clearance_mm=0.2,
                    break_radius_mm=0.8,
                    edges=edges,
                    feed_mm_min=600,
                    plunge_mm_min=200,
                    spindle_rpm=10000,
                    tool_number=1,
                    length_register=1,
                    coolant="flood",
                )
                setup = Setup(
                    "top",
                    StockSpec((-4, -4, 0), (44, 34, 14), 0.1),
                    (ball,),
                    (OperationNode(deburr, sources=()),),
                    (-4, -4, 40),
                )
                work = Job("curved", "1", (setup,))
                report, motions = None, []
                with work.regenerate() as run:
                    for event in run:
                        update = event.update
                        if not isinstance(update, OperationUpdate):
                            motions.append(update.motion)
                        elif update.stage == "end":
                            report = update.report
                for edge, entry in zip(edges, report["edges"], strict=True):
                    long = solid.val().Edges()[int(edge.id.split("-")[1])].Length()
                    self.assertAlmostEqual(entry["length_mm"], long, delta=0.02)
                    self.assertEqual((entry["status"], entry["reasons"]), ("cut", []), entry)
                self.assertEqual(report["runs"], 1)
                # The breaks touch the fillet of 0.8 and stay inside it, from the solid's own edges and faces.
                beyond, short = break_against_fillet(solid, edges, motions, 1.5, 0.8)
                self.assertLess(beyond, 0.01)
                self.assertLess(short, 0.02)
                with work.post("top", machine=machine_for(work)) as posted:
                    posted.wait()
                    status = posted.posting_status()
                self.assertEqual(status.get("error"), None, status)

    def test_breaks_keep_inside_the_fillet_where_faces_bend_and_run_to_the_corners(self):
        from support.curved_solid import machine_for

        from camlib.cadquery import deburr_edges, export_surface_mesh

        cone = cq.Workplane("XY").center(20, 15).circle(19).workplane(offset=16).circle(7).loft()
        # The hole's wall bends into the break: sized between flat planes it
        # would go 0.038 mm past the fillet.
        hole = cone.cut(cq.Workplane("XY").center(27, 15).circle(4).extrude(30))
        # Three broken edges meet at each of its corners.
        boss = cone.intersect(cq.Workplane("XY").center(23, 17).circle(5.5).extrude(30))
        # Straight edges beside a round top, higher than the ball's centre.
        bar = cq.Workplane("YZ").center(15, -8).circle(22).extrude(40)
        bar = bar.intersect(cq.Workplane("XY").box(40, 30, 40, centered=False))
        # On a steep slope the way down a slot's side runs on into its round end.
        joint = cq.Workplane("XZ").polyline([(0, 0), (40, 0), (40, 3), (0, 24)]).close().extrude(-30)
        joint = joint.cut(cq.Workplane("XY").center(17, 13).slot2D(11.4, 5.4, 126).extrude(40))
        for name, solid, diameter, radius, cell in (
            ("hole", hole, 2, 0.9, 0.2),
            ("boss", boss, 3, 0.6, 0.2),
            ("bar", bar, 4, 0.3, 0.2),
            ("joint", joint, 4, 0.9, 0.2),
        ):
            with self.subTest(name):
                solid = cq.Workplane(solid.val())
                edges = tuple(
                    e for e in deburr_edges(solid) if e.kind != "vertical" and min(p[2] for p in e.points) > 1
                )
                ball = ToolAssembly(
                    "ball",
                    # Flutes over the whole block, which nothing has cut yet.
                    BallEndMill("ball", diameter=diameter, flute_length=25, overall_length=60, shank_diameter=diameter),
                    30,
                    70,
                    (HolderSection(30, 70, 8, 16),),
                )
                box = solid.val().BoundingBox()
                deburr = Deburr(
                    "deburr",
                    ball,
                    export_surface_mesh(solid, max_error_mm=0.002),
                    (),
                    None,
                    box.zmax + 10,
                    tip_clearance_mm=0.05,
                    break_radius_mm=radius,
                    edges=edges,
                    feed_mm_min=600,
                    plunge_mm_min=200,
                    spindle_rpm=10000,
                    tool_number=1,
                    length_register=1,
                    coolant="flood",
                )
                setup = Setup(
                    "top",
                    StockSpec((box.xmin - 3, box.ymin - 3, 0), (box.xmax + 3, box.ymax + 3, box.zmax), cell),
                    (ball,),
                    (OperationNode(deburr, sources=()),),
                    (box.xmin - 3, box.ymin - 3, box.zmax + 20),
                )
                work = Job("bent", "1", (setup,))
                report, motions = None, []
                with work.regenerate() as run:
                    for event in run:
                        update = event.update
                        if not isinstance(update, OperationUpdate):
                            motions.append(update.motion)
                        elif update.stage == "end":
                            report = update.report
                broken = [e for e, k in zip(edges, report["edges"], strict=True) if k["cut_length_mm"] > 0]
                if name == "hole":
                    # Steep on its lower side, where a break that wide does not fit.
                    self.assertEqual(report["edges"][1]["status"], "cut")
                    self.assertTrue(all(k["cut_length_mm"] > 0.5 for k in report["edges"]), report["edges"])
                else:
                    self.assertEqual([k["status"] for k in report["edges"]], ["cut"] * len(edges), report["edges"])
                self.assertLess(deepest_past_fillets(solid, broken, motions, diameter / 2, radius), 0.012)
                with work.post("top", machine=machine_for(work)) as posted:
                    posted.wait()
                    status = posted.posting_status()
                self.assertEqual(status.get("error"), None, status)

    def test_wide_breaks_on_sharp_corners_keep_to_the_exact_fillet(self):
        import numpy as np

        from camlib.cadquery import deburr_edges, export_surface_mesh

        # A slot through a cone: its corners go down to 45 degrees, where a break of 0.9 meets the faces 2.2 mm from
        # the edge. The fillet's centre lies 0.9 inside both: on the slot's outline that much larger, and on the
        # cone that much smaller. (CadQuery's own fillet between a cone and a cylinder is up to 0.02 mm off it.)
        top, turned, radius, ball = 3.0, math.radians(30), 0.9, 2.0
        cone = cq.Workplane("XY").center(20, 15).circle(19).workplane(offset=16).circle(top).loft()
        solid = cone.cut(cq.Workplane("XY").center(22.8, 14.9).slot2D(13.5, 7.5, 30).extrude(40))
        solid = cq.Workplane(solid.val())

        def outline(off):
            r, n = 3.75 + off, 4000
            t, x = np.linspace(-math.pi / 2, math.pi / 2, 2 * n), np.linspace(-3, 3, n)
            a = np.concatenate([3 + r * np.cos(t), x[::-1], -3 - r * np.cos(t), x])
            b = np.concatenate([r * np.sin(t), 0 * x + r, -r * np.sin(t), 0 * x - r])
            c, s = math.cos(turned), math.sin(turned)
            return 22.8 + a * c - b * s, 14.9 + a * s + b * c

        def height(x, y, off):
            k = (19 - top) / 16
            return (19 - off * math.hypot(1, k) - np.hypot(x - 20, y - 15)) / k

        rim, x, y = outline(0), *outline(radius)
        centres = np.stack([x, y, height(x, y, radius)], 1)
        edges = []
        for e in deburr_edges(solid, max_error_mm=0.002):
            p = solid.val().Edges()[int(e.id.split("-")[1])].positionAt(0.5)
            beside = np.hypot(rim[0] - p.x, rim[1] - p.y).min()
            if beside < 5e-3 and abs(height(p.x, p.y, 0) - p.z) < 1e-3:
                edges.append(e)
        self.assertGreaterEqual(len(edges), 3)
        tool = ToolAssembly(
            "ball",
            BallEndMill("ball", diameter=2 * ball, flute_length=25, overall_length=60, shank_diameter=2 * ball),
            30,
            70,
            (HolderSection(30, 70, 8, 16),),
        )
        deburr = Deburr(
            "deburr",
            tool,
            export_surface_mesh(solid, max_error_mm=0.002),
            (),
            None,
            30,
            tip_clearance_mm=0.05,
            break_radius_mm=radius,
            edges=tuple(edges),
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=10000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        setup = Setup(
            "top",
            StockSpec((-2, -7, 0), (42, 37, 16), 0.2),
            (tool,),
            (OperationNode(deburr, sources=()),),
            (-2, -7, 40),
        )
        report, off = None, []
        with Job("sharp", "1", (setup,)).regenerate() as run:
            for event in run:
                update = event.update
                if isinstance(update, OperationUpdate):
                    report = update.report if update.stage == "end" else report
                elif update.motion["kind"] == "cut":
                    a, b = (np.array(update.motion["curve"][k]) + (0, 0, ball) for k in ("start", "end"))
                    for t in (0, 0.5, 1):
                        away = np.linalg.norm(centres - (a + t * (b - a)), axis=1).min()
                        off.append(ball + radius - away)
        self.assertEqual([e["status"] for e in report["edges"]], ["cut"] * len(edges), report["edges"])
        self.assertGreater(len(off), 200)
        # Into the fillet, and short of it.
        self.assertLess(max(off), 0.006)
        self.assertGreater(min(off), -0.006)

    def test_breaks_beside_a_wall_do_not_depend_on_the_stock_grid(self):
        from support.curved_solid import machine_for

        from camlib.cadquery import deburr_edges, deburr_levels, export_surface_mesh

        def box(x, y, z, at):
            return cq.Workplane("XY").box(x, y, z, centered=False).translate(at)

        def tool(cutter):
            return ToolAssembly(cutter.id, cutter, 30, 70, (HolderSection(30, 70, 8, 16),))

        ball = tool(BallEndMill("ball", diameter=3, flute_length=20, overall_length=60, shank_diameter=3))
        flat = tool(
            EndMill("flat", diameter=3, flute_length=20, overall_length=60, shank_diameter=3, center_cutting=True)
        )
        # A step's long edges run up to a wall: as far as the ball itself fits.
        step = box(30, 20, 6, (0, 0, 0)).union(box(10, 20, 12, (30, 0, 0)))
        # A corner 3.4 from a wall, for a mill of 3.
        corner = box(10, 20, 10, (0, 0, 0)).union(box(10, 32, 10, (13.4, 0, 0))).union(box(23.4, 40, 2, (0, 0, -2)))
        cut = {}
        for name, solid, cutter, levels, wanted in (
            ("step", step, ball, 1, lambda e: e.kind == "horizontal" and e.points[0][2] == 6),
            ("corner", corner, flat, 0, lambda e: e.kind == "vertical" and e.points[0][:2] == (10, 20)),
        ):
            for cell in (0.05, 0.2):
                with self.subTest(name, cell=cell):
                    edges = tuple(e for e in deburr_edges(solid) if wanted(e))
                    self.assertEqual(len(edges), 3 if name == "step" else 1)
                    deburr = Deburr(
                        "deburr",
                        cutter,
                        export_surface_mesh(solid, max_error_mm=0.001),
                        tuple(v for v in deburr_levels(solid) if v.z_mm == 6)[:levels],
                        0.4,
                        30,
                        tip_clearance_mm=0.2,
                        edges=edges,
                        feed_mm_min=600,
                        plunge_mm_min=200,
                        spindle_rpm=10000,
                        tool_number=1,
                        length_register=1,
                        coolant="flood",
                    )
                    size = solid.val().BoundingBox()
                    setup = Setup(
                        "top",
                        StockSpec((-6, -6, size.zmin), (size.xmax + 6, size.ymax + 6, size.zmax), cell),
                        (cutter,),
                        (OperationNode(deburr, sources=()),),
                        (-6, -6, 40),
                    )
                    work = Job("wall", "1", (setup,))
                    with work.regenerate() as run:
                        for event in run:
                            if isinstance(event.update, OperationUpdate) and event.update.stage == "end":
                                report = event.update.report
                    cut[name, cell] = [e["cut_length_mm"] for e in report["edges"]]
                    with work.post("top", machine=machine_for(work)) as posted:
                        posted.wait()
                        status = posted.posting_status()
                    self.assertEqual(status.get("error"), None, status)
        self.assertEqual(cut["corner", 0.05], [10])
        self.assertEqual(cut["corner", 0.2], [10])
        self.assertEqual(cut["step", 0.05], cut["step", 0.2])
        self.assertGreater(sum(cut["step", 0.2]), 77)

    def test_needs_a_chamfer_mill(self):
        from camlib.cadquery import deburr_levels, export_surface_mesh

        solid = part()
        op = Deburr(
            "deburr",
            EM6,
            export_surface_mesh(solid),
            deburr_levels(solid)[:1],
            0.5,
            30,
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=10000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        setup = Setup(
            "top", StockSpec((0, 0, 0), (40, 30, 10), 0.1), (EM6,), (OperationNode(op, sources=()),), (0, 0, 40)
        )
        with self.assertRaisesRegex(Exception, "chamfer mill"):
            with Job("d", "1", (setup,)).regenerate() as run:
                list(run)


if __name__ == "__main__":
    unittest.main()
