"""Synthetic parts with ruled walls, their closed meshes and the jobs that cut them (#6)."""

import math

import camlib
from camlib.motion import Arc, Line
from camlib.surface import SurfaceMesh

CUT = dict(
    gouge_tolerance_mm=0.01,
    holder_clearance_mm=0.5,
    approach_mm=2,
    feed_mm_min=600,
    plunge_mm_min=300,
    spindle_rpm=8000,
    coolant="flood",
)

LENGTH, DEPTH, HEIGHT = 40.0, 12.0, 16.0
# The head of the twisted wall leaves its foot by this much per mm along it: 4.3 degrees one way at one end, 4.3 the
# other at the other.
TWIST = 0.06


def head_y(x):
    return TWIST * (x - LENGTH / 2)


def twisted_mesh(columns=40, rows=8):
    """The block between the twisted wall and the plane y = DEPTH, closed.

    A bilinear cell leaves its two triangles by a quarter of its twist: here TWIST * 1 mm / rows / 4 = 0.0019 mm."""
    xs = [LENGTH * i / columns for i in range(columns + 1)]

    def wall(i, k):
        return (xs[i], head_y(xs[i]) * k / rows, HEIGHT * k / rows)

    def back(i, z):
        return (xs[i], DEPTH, z)

    out = []

    def quad(a, b, c, d):
        out.extend(((a, b, c), (a, c, d)))

    for i in range(columns):
        for k in range(rows):
            # Seen from the tool, at -y, x runs to the right and z up.
            quad(wall(i, k), wall(i + 1, k), wall(i + 1, k + 1), wall(i, k + 1))
        quad(wall(i, rows), wall(i + 1, rows), back(i + 1, HEIGHT), back(i, HEIGHT))
        quad(wall(i + 1, 0), wall(i, 0), back(i, 0.0), back(i + 1, 0.0))
        quad(back(i + 1, 0.0), back(i, 0.0), back(i, HEIGHT), back(i + 1, HEIGHT))
    for i, turned in ((0, False), (columns, True)):
        fan = [wall(i, k) for k in range(rows + 1)] + [back(i, HEIGHT)]
        for a, b in zip(fan, fan[1:]):
            out.append((back(i, 0.0), a, b) if not turned else (back(i, 0.0), b, a))
    return SurfaceMesh(tuple(out), TWIST * LENGTH / columns / rows / 4)


def mill(diameter=8, flute_length=20):
    return camlib.ToolAssembly(
        "em",
        camlib.EndMill(
            "em-cutter",
            diameter=diameter,
            flute_length=flute_length,
            overall_length=70,
            shank_diameter=diameter,
            center_cutting=True,
        ),
        40,
        80,
        (camlib.HolderSection(40, 80, 12, 12),),
    )


def twisted_operation(tool, **changes):
    options = dict(
        side="right",
        direction="conventional",
        wall_tolerance_mm=0.02,
        lead_radius_mm=3,
        clearance_z_mm=30,
        part=twisted_mesh(),
        tool_number=1,
        length_register=1,
        **CUT,
    )
    options.update(changes)
    wall = camlib.GuideWall(
        foot=(Line((0.0, 0.0, 0.0), (LENGTH, 0.0, 0.0)),),
        head=(Line((0.0, head_y(0.0), HEIGHT), (LENGTH, head_y(LENGTH), HEIGHT)),),
    )
    return camlib.Swarf("wall", tool, (wall,), **options)


def twisted_setup(cell_size_mm=0.25, **changes):
    tool = mill()
    return dict(
        stock=camlib.DexelStockSpec((0, -3, 0), (LENGTH, DEPTH, HEIGHT), cell_size_mm=cell_size_mm),
        tools=(tool,),
        operations=(twisted_operation(tool, **changes),),
        revision="1",
        initial_position_mm=(-10, -10, 40),
    )


def upright_setup():
    """A round boss of radius 10 with an upright wall: the same operation with a tool axis that never turns."""
    tool = mill()
    wall = camlib.GuideWall(
        foot=(Arc((10.0, 0.0, 0.0), (10.0, 0.0, 0.0), (0.0, 0.0, 0.0), 2 * math.pi),),
        head=(Arc((10.0, 0.0, 10.0), (10.0, 0.0, 10.0), (0.0, 0.0, 10.0), 2 * math.pi),),
    )
    operation = camlib.Swarf(
        "boss",
        tool,
        (wall,),
        side="right",
        direction="climb",
        wall_tolerance_mm=0.01,
        lead_radius_mm=3,
        clearance_z_mm=20,
        tool_number=1,
        length_register=1,
        **CUT,
    )
    return dict(
        stock=camlib.StockSpec((-13, -13, 0), (13, 13, 10), 0.25),
        tools=(tool,),
        operations=(operation,),
        revision="1",
        initial_position_mm=(0, 0, 30),
    )
