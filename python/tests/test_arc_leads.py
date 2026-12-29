"""Arc leads on a contour (#510): a tangent arc that curves with a round
bore's wall where a straight lead leaves it at once. The posted program is
read back here by a decoder of its own (G0/G1/G2/G3 with I/J centres) and
every fed point is held to the bore."""

import math
import unittest

import camlib
from camlib.planar import Boundary, Component, PlanarRegion
from test_cutter_compensation import machine
from test_tapping import posted_text

# A 30 mm bore (radius 15) at (20, 20), cut with a 6 mm end mill: the tool
# centre runs on a circle of radius 15 - 3 - 0.005 (the half-budget margin).
CENTER, BORE, RADIUS = (20.0, 20.0), 15.0, 3.0


def job(**contour):
    holder = (camlib.HolderSection(35, 60, 8, 8),)
    tool = camlib.ToolAssembly(
        "em6",
        camlib.EndMill("e6", diameter=6, flute_length=20, overall_length=60, shank_diameter=6, center_cutting=True),
        35,
        60,
        holder,
    )
    part = PlanarRegion(
        "part",
        (Component(Boundary.polygon(((0, 0), (40, 0), (40, 40), (0, 40))), (Boundary.circle(CENTER, BORE),)),),
    )
    values = dict(boundaries="holes", lead_in_mm=2, lead_out_mm=2)
    values.update(contour)
    op = camlib.Contour(
        "bore",
        tool,
        part,
        4,
        3,
        14,
        feed_mm_min=600,
        plunge_mm_min=150,
        spindle_rpm=12000,
        tool_number=1,
        length_register=1,
        coolant="flood",
        **values,
    )
    setup = camlib.Setup(
        "top",
        stock=camlib.StockSpec((0, 0, 0), (40, 40, 10), 0.2),
        tools=(tool,),
        operations=(camlib.OperationNode(op, sources=()),),
        initial_position_mm=(0, 0, 14),
    )
    return camlib.Job("comp", "1", (setup,))


def words(line):
    """{letter: [values]} of an NC block (comments dropped)."""
    line = line.split("(")[0].split(";")[0]
    out = {}
    for token in line.split():
        out.setdefault(token[0].upper(), []).append(float(token[1:]))
    return out


def fed_points(nc, step=0.05):
    """Every fed XY point of the program, at most `step` mm apart, with the
    blocks that turn cutter compensation on and off and the block after."""
    at = [0.0, 0.0, 0.0]
    motion = None
    points, switches = [], []
    for i, line in enumerate(nc):
        w = words(line)
        for g in w.get("G", []):
            if g in (0, 1, 2, 3):
                motion = int(g)
            if g in (40, 41, 42):
                switches.append(i)
        if not any(k in w for k in "XYZ"):
            continue
        end = [w.get(k, [at[n]])[0] for n, k in enumerate("XYZ")]
        if motion == 1:
            length = math.dist(at[:2], end[:2])
            n = max(1, math.ceil(length / step))
            points += [(at[0] + (end[0] - at[0]) * k / n, at[1] + (end[1] - at[1]) * k / n) for k in range(n + 1)]
        elif motion in (2, 3):
            c = (at[0] + w["I"][0], at[1] + w["J"][0])
            a0 = math.atan2(at[1] - c[1], at[0] - c[0])
            a1 = math.atan2(end[1] - c[1], end[0] - c[0])
            sweep = a1 - a0
            if motion == 3 and sweep <= 0:
                sweep += 2 * math.pi
            if motion == 2 and sweep >= 0:
                sweep -= 2 * math.pi
            r = math.dist(at[:2], c)
            n = max(1, math.ceil(r * abs(sweep) / step))
            points += [
                (c[0] + r * math.cos(a0 + sweep * k / n), c[1] + r * math.sin(a0 + sweep * k / n)) for k in range(n + 1)
            ]
        at = end
    return points, switches


class ArcLeadTest(unittest.TestCase):
    def test_straight_two_millimetre_leads_leave_the_bore(self):
        # The adversarial case: 2 mm straight leads go past the wall.
        j = job()
        with self.assertRaisesRegex(Exception, "or an arc lead \\(lead_in_arc\\)"):
            posted_text(j, machine(j))

    def test_arc_leads_with_straight_parts_stay_in_the_bore_with_wear_compensation(self):
        arc = camlib.ArcLead(4, 90)
        j = job(lead_in_arc=arc, lead_out_arc=arc, compensation="wear")
        nc = posted_text(j, machine(j))
        start = nc.index("M3 S12000")
        self.assertTrue(any(line.startswith(("G2 ", "G3 ")) for line in nc[start:]))
        points, switches = fed_points(nc[start:])
        # The tool centre never further from the bore's centre than its
        # path (the sampling error of a chord of 0.05 mm on radius 4 is
        # under 1e-4 mm; the posted 3 decimals add 1e-3).
        far = max(math.dist(p, CENTER) for p in points)
        self.assertLessEqual(far, BORE - RADIUS - 0.005 + 2e-3, far)
        # Compensation goes on and off on straight moves only (FANUC alarm
        # PS0034: not in a G02/G03 block).
        body = nc[start:]
        self.assertTrue(switches)
        for i in switches:
            self.assertFalse(words(body[i]).get("G", [0])[0] in (2, 3), body[i])
            following = words(body[i + 1]).get("G", [])
            self.assertIn(1.0, following, body[i : i + 2])

    def test_clearance_switches_extend_the_straight_tangents_of_the_arc_leads(self):
        from dataclasses import replace
        from test_lnc_mill_post import lnc, LNCMillPost, LNCMillDecoder

        arc = camlib.ArcLead(4, 90)
        j = job(
            lead_in_arc=arc, lead_out_arc=arc, compensation="wear", clearance_wear_mm=0.02, radial_allowance_mm=0.05
        )
        tool = replace(machine(j).tools[0], max_register_wear_mm=0.02)
        table = lnc((tool,), max_sweep_rad=math.pi / 2)
        nc = posted_text(j, table, LNCMillPost, LNCMillDecoder, lowering=camlib.LoweringOptions(native_arcs=True))
        # At clearance, the on/off move must extend the straight portion
        # of the rounded lead below it in the same XY direction.
        xy_moves = []
        at = [0.0, 0.0, 14.0]
        for line in nc:
            w = words(line)
            end = [w.get(k, [at[n]])[0] for n, k in enumerate("XYZ")]
            if at[:2] != end[:2]:
                xy_moves.append((at, end, w.get("G", [])))
            at = end
        switched = 0
        for i, (start, end, gs) in enumerate(xy_moves):
            if any(g in (41, 42) for g in gs):
                lead_start, lead_end, _ = xy_moves[i + 1]
            elif 40 in gs:
                lead_start, lead_end, _ = xy_moves[i - 1]
            else:
                continue
            self.assertEqual((start[2], end[2]), (14.0, 14.0))
            self.assertLess(lead_end[2], 10.0)
            for axis in (0, 1):
                self.assertAlmostEqual(end[axis] - start[axis], lead_end[axis] - lead_start[axis], delta=0.002)
            self.assertAlmostEqual(math.dist(start[:2], end[:2]), 2.0, delta=0.002)
            switched += 1
        self.assertEqual(switched, 4)

    def test_an_arc_alone_with_wear_compensation_is_refused(self):
        j = job(
            lead_in_arc=camlib.ArcLead(4, 90), lead_out_arc=camlib.ArcLead(4, 90), lead_in_mm=0, compensation="wear"
        )
        with self.assertRaisesRegex(Exception, "with arc leads set lead_in_mm and lead_out_mm too"):
            posted_text(j, machine(j))

    def test_an_arc_too_big_for_the_bore_is_refused_with_the_radius_that_fits(self):
        j = job(lead_in_arc=camlib.ArcLead(14, 90), lead_in_mm=0, lead_out_mm=0)
        with self.assertRaisesRegex(Exception, "an arc of radius .* mm through 90 degrees fits here"):
            posted_text(j, machine(j))


if __name__ == "__main__":
    unittest.main()
