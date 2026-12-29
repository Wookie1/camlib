"""Synthetic parts for five-axis finishing (#6), as meshes from their own equations: a dome, a twisted blade side and a
trench under a high wall."""

import math

import camlib

SPHERE, CENTRE = 40.0, -26.0
HALF = 9.0


def height_field(z, xs, ys):
    """Facets of ``z(x, y)`` over the grid ``xs`` by ``ys``, counterclockwise seen from +Z."""

    def at(i, j):
        return (float(xs[i]), float(ys[j]), float(z(xs[i], ys[j])))

    out = []
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            a, b, c, d = at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)
            out += [(a, b, c), (a, c, d)]
    return out


def solid_under(z, xs, ys, floor=0.0):
    """The closed solid between that height field and the plane ``z = floor``."""
    top = height_field(z, xs, ys)
    count = {}
    for t in top:
        for k in range(3):
            count[t[k], t[(k + 1) % 3]] = True

    def down(p):
        return (p[0], p[1], floor)

    out = list(top)
    for p, q in count:
        if (q, p) not in count:
            out += [(q, p, down(p)), (q, down(p), down(q))]
    out += [(down(a), down(c), down(b)) for a, b, c in top]
    return out


def steps(low, high, n):
    return [low + (high - low) * i / n for i in range(n + 1)]


def dome_z(x, y):
    return math.sqrt(SPHERE**2 - x * x - y * y) + CENTRE


# Cells of 0.5 mm: the deepest a facet lies under the sphere is its circumradius squared over 2 R, 0.125 / 80.
DOME_GRID = steps(-HALF, HALF, 36)
DOME_ERROR = 0.0016


def dome_surface():
    return camlib.SurfaceMesh(height_field(dome_z, DOME_GRID, DOME_GRID), DOME_ERROR)


def dome_solid():
    return camlib.SurfaceMesh(solid_under(dome_z, DOME_GRID, DOME_GRID), DOME_ERROR)


def assembly(cutter, stickout=45, holder=14):
    return camlib.ToolAssembly(
        cutter.id + "-holder",
        cutter,
        stickout,
        stickout + 45,
        (camlib.HolderSection(stickout, stickout + 45, holder, holder),),
    )


CUT = dict(
    clearance_mm=0.5,
    retract_mm=1,
    feed_mm_min=1200,
    plunge_mm_min=400,
    spindle_rpm=12000,
    tool_number=1,
    length_register=1,
    coolant="flood",
)


def job(name, operation, stock, start):
    setup = camlib.Setup(
        "top",
        stock=stock,
        tools=(operation.tool,),
        operations=(camlib.OperationNode(operation, sources=()),),
        initial_position_mm=start,
    )
    return camlib.Job(name, "1", (setup,))


def dome_job(cell_mm=0.25, **values):
    """The dome with a 6 mm ball leading 15 degrees, constant-stepover passes inward from its edge."""
    tool = assembly(camlib.BallEndMill("ball6", diameter=6, flute_length=14, overall_length=75, shank_diameter=6))
    operation = camlib.MultiaxisFinish(
        "finish",
        tool,
        dome_surface(),
        **{
            "passes": camlib.GeodesicPasses(),
            "axis": camlib.SurfaceAxis(lead_deg=15),
            "clearance_z_mm": 30,
            "stepover_mm": 0.8,
            "link_within_mm": 2,
            **CUT,
            **values,
        },
    )
    stock = camlib.DexelStockSpec((-HALF, -HALF, 0), (HALF, HALF, 14.25), cell_size_mm=cell_mm)
    return job("dome", operation, stock, (0, 0, 40))


def blade_z(x, y):
    """A cambered blade side, twisted 24 degrees along its 30 mm span."""
    return 10 + 2.5 * (1 - (x / 10) ** 2) + x * math.tan(math.radians(12 - 0.8 * y))


def blade_job(cell_mm=0.25):
    """The blade side along its span with a 10 mm bull-nose cutter, rows by scallop height, axes smoothed by how fast
    they turn along the path."""
    tool = assembly(
        camlib.BullEndMill(
            "bull10",
            corner_radius=2,
            diameter=10,
            flute_length=22,
            overall_length=80,
            shank_diameter=10,
            center_cutting=True,
        )
    )
    # Curvature is largest across the chord, 0.05 / mm: cells of 0.5 mm lie within 0.125 / 40 of it.
    surface = camlib.SurfaceMesh(height_field(blade_z, steps(-10, 10, 40), steps(0, 30, 60)), 0.0032)
    operation = camlib.MultiaxisFinish(
        "finish",
        tool,
        surface,
        camlib.ParallelPasses(angle_deg=90),
        camlib.SurfaceAxis(lead_deg=8),
        clearance_z_mm=30,
        scallop_height_mm=0.01,
        link_within_mm=5,
        max_deviation_deg=3,
        max_turn_deg_mm=2,
        **CUT,
    )
    top = max(blade_z(x, y) for x in steps(-10, 10, 40) for y in steps(0, 30, 60))
    stock = camlib.DexelStockSpec((-10, 0, 0), (10, 30, math.ceil(top * 4) / 4 + 0.25), cell_size_mm=cell_mm)
    return job("blade", operation, stock, (0, 0, 40))


def trench_z(x, y):
    return y * y / 60


def cavity_job(cell_mm=0.25):
    """A trench's rounded floor under a 40 mm wall the holder reaches over: the tool has to lean away beside it."""
    tool = assembly(
        camlib.BallEndMill("ball8", diameter=8, flute_length=16, overall_length=70, shank_diameter=8),
        stickout=30,
        holder=14,
    )
    xs = steps(0, 16, 8)
    # Cells of 0.5 mm across a curvature of 1/30: sag 0.25 / 240.
    surface = camlib.SurfaceMesh(height_field(trench_z, xs, steps(-10, 9, 38)), 0.0012)
    a, b, c, d = (-30, 14, -2), (46, 14, -2), (46, 14, 40), (-30, 14, 40)
    operation = camlib.MultiaxisFinish(
        "finish",
        tool,
        surface,
        camlib.ParallelPasses(),
        camlib.FixedAxis(),
        clearance_z_mm=50,
        stepover_mm=1,
        part=camlib.SurfaceMesh([(a, b, c), (a, c, d)]),
        avoid_tilt_deg=35,
        link_within_mm=3,
        **CUT,
    )
    stock = camlib.DexelStockSpec((0, -10, -2), (16, 9, 3), cell_size_mm=cell_mm)
    return job("cavity", operation, stock, (0, 0, 60))


RING, GROOVE_DEPTH, GROOVE_ANGLE = 5.0, 0.4, 60.0


def groove_job(cell_mm=0.1):
    """A ring of radius 5 engraved 0.4 mm deep into the finished dome with a 60 degree V-bit square to it."""
    tool = assembly(
        camlib.ChamferMill(
            "v60",
            angle=GROOVE_ANGLE,
            tip_diameter=0,
            diameter=6,
            flute_length=6,
            overall_length=75,
            shank_diameter=6,
            center_cutting=True,
        )
    )
    # Chords of 2.5 degrees leave a ring of 5 mm by 5 (1 - cos 1.25 degrees) = 0.0012 mm.
    turns = [math.tau * (k % 144) / 144 for k in range(145)]
    ring = [(RING * math.cos(a), RING * math.sin(a)) for a in turns]
    operation = camlib.MultiaxisContour(
        "engrave",
        tool,
        dome_surface(),
        [[(x, y, dome_z(x, y)) for x, y in ring]],
        camlib.SurfaceAxis(),
        clearance_z_mm=30,
        depth_mm=GROOVE_DEPTH,
        width_error_mm=0.03,
        **CUT,
    )
    triangles = dome_solid().triangles
    places = {p: i for i, p in enumerate(dict.fromkeys(p for t in triangles for p in t))}
    dome = camlib.StockMesh(places, [tuple(places[p] for p in t) for t in triangles])
    stock = camlib.DexelStockSpec((-HALF, -HALF, 0), (HALF, HALF, 14.25), cell_size_mm=cell_mm, blank=dome)
    return job("groove", operation, stock, (0, 0, 40))
