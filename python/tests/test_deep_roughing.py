"""Roughing deeper than the flutes (#725): what is above them goes down between walls the layers above cut."""

import unittest

import camlib
from camlib.simulation import Simulation, SimulationError, Update
from camlib.tools import Neck

HALF = (30.0, 15.0)
TOP, FLOOR = 26.0, 2.0


def flat(areas):
    """A part as the flat areas ``((x0, y0, x1, y1), z)`` seen from above."""
    out = []
    for (x0, y0, x1, y1), z in areas:
        out += [((x0, y0, z), (x1, y0, z), (x1, y1, z)), ((x0, y0, z), (x1, y1, z), (x0, y1, z))]
    return camlib.SurfaceMesh(out)


def pocket():
    """A plate 80 x 50 x 26 mm with one pocket 60 x 30 mm, 24 mm deep."""
    x, y = HALF
    return flat(
        (
            ((-40, -25, 40, -y), TOP),
            ((-40, y, 40, 25), TOP),
            ((-40, -y, -x, y), TOP),
            ((x, -y, 40, y), TOP),
            ((-x, -y, x, y), FLOOR),
        )
    )


def two_pockets():
    """The plate with two pockets 30 x 30 mm, one 24 mm deep and one 12."""
    y = HALF[1]
    return flat(
        (
            ((-40, -25, 40, -y), TOP),
            ((-40, y, 40, 25), TOP),
            ((-40, -y, -35, y), TOP),
            ((-5, -y, 5, y), TOP),
            ((35, -y, 40, y), TOP),
            ((-35, -y, -5, y), FLOOR),
            ((5, -y, 35, y), TOP - 12),
        )
    )


def tool(slimmer_mm, flutes_mm=10):
    """An 8 mm end mill with 10 mm flutes; above them its shank, or a neck this much slimmer on each side."""
    neck = Neck(8 - 2 * slimmer_mm, 22) if slimmer_mm else None
    cutter = camlib.EndMill(
        "e8", diameter=8, flute_length=flutes_mm, overall_length=80, shank_diameter=8, neck=neck, center_cutting=True
    )
    return camlib.ToolAssembly("d8", cutter, 34, 74, (camlib.HolderSection(34, 74, 12, 12),))


def run(clearing, slimmer_mm, cell_mm, part=pocket, flutes_mm=10, **options):
    mill = tool(slimmer_mm, flutes_mm)
    operation = camlib.Roughing(
        "rough",
        mill,
        part(),
        top_z_mm=TOP,
        floor_z_mm=FLOOR,
        stepdown_mm=8,
        clearance_z_mm=TOP + 10,
        clearing=clearing,
        feed_mm_min=800,
        plunge_mm_min=200,
        spindle_rpm=3000,
        tool_number=1,
        length_register=1,
        coolant="flood",
        **options,
    )
    stock = camlib.StockSpec((-40, -25, 0), (40, 25, TOP), cell_mm)
    setup = camlib.Setup("top", stock, (mill,), (operation,), (0, 0, 45))
    moves = []
    with Simulation(**camlib.Job("deep", "1", (setup,)).compile().setup("top").simulation_options()) as sim:
        for u in sim.run_operations():
            if isinstance(u, Update):
                moves.append((u.motion["kind"], u.motion["curve"]))
        return moves, sim.state.volume()


class DeepRoughing(unittest.TestCase):
    def test_a_slimmer_neck_is_never_refused_where_a_full_shank_passes(self):
        for name, clearing in (
            ("adaptive", camlib.AdaptiveClearing(2)),
            ("offset", camlib.OffsetClearing(3)),
            ("raster", camlib.RasterClearing(3)),
        ):
            with self.subTest(name):
                # Three layers of 8 mm under flutes of 10: the second and third put the shank between the walls.
                shank, left = run(clearing, 0, 1)
                self.assertGreater(len(shank), 50)
                self.assertLess(min(curve["end"][2] for _, curve in shank), FLOOR + 0.1)
                # 0.1 mm of room, less than a seventh of a stock cell's half-diagonal.
                neck, same = run(clearing, 0.1, 1)
                self.assertEqual(neck, shank)
                self.assertEqual(same, left)

    def test_layers_as_deep_as_the_flutes_are_long_are_taken(self):
        # The guard camlib keeps over the layer above is not depth of cut, and a shank may start on that layer's floor.
        for name, clearing in (
            ("adaptive", camlib.AdaptiveClearing(2)),
            ("offset", camlib.OffsetClearing(3)),
            ("raster", camlib.RasterClearing(3)),
        ):
            for slimmer in (0, 0.25):
                with self.subTest(name, slimmer=slimmer):
                    longer, left = run(clearing, slimmer, 1)
                    even, same = run(clearing, slimmer, 1, flutes_mm=8)
                    self.assertEqual(even, longer)
                    self.assertEqual(same, left)
        with self.assertRaisesRegex(SimulationError, "cutting length"):
            run(camlib.OffsetClearing(3), 0, 1, flutes_mm=7.99)

    def test_passes_roll_onto_walls_the_layers_above_cut(self):
        # Pockets of two depths and step-up layers 2 mm apart: no layer's passes are another's, and they still come up
        # to its walls and into its corners, where a shank as wide as the cutter has nothing to spare.
        for name, clearing, options, levels in (
            ("adaptive", camlib.AdaptiveClearing(2), dict(stepup_mm=2), {2, 10, 16, 18}),
            ("offset", camlib.OffsetClearing(3), {}, {2, 10, 18}),
            ("raster", camlib.RasterClearing(3), {}, {2, 10, 18}),
        ):
            with self.subTest(name):
                moves, left = run(clearing, 0, 1, two_pockets, **options)
                floors = {round(curve["end"][2]) for kind, curve in moves if kind == "cut"}
                self.assertLessEqual(levels, floors)
                # Both pockets are cut out, 30 x 30 mm down to the lowest level over their floors, less the corners'
                # roundings.
                depth = (TOP - 2) + (TOP - (16 if 16 in levels else 18))
                self.assertGreater(left["removed_upper_mm3"], 0.97 * 30 * 30 * depth)


if __name__ == "__main__":
    unittest.main()
