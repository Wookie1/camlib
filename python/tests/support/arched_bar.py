"""Synthetic CAM regression input: an arched bar lying across a plate at an odd angle (#39).

A plate 72 x 60 x 4 mm carries a bar 60 mm long and 20 mm wide with a round top of 14 mm radius, turned 35 degrees. No
axis of the machine lies along or across it, so the direction of a raster's rows is worth choosing. Made without CAD:
the bar's top is known exactly, and the mesh with it.
"""

import math

from camlib import Job, OperationNode, Setup
from camlib.operations import Parallel, RampEntry
from camlib.simulation import StockMesh, StockSpec
from camlib.surface import SurfaceMesh
from camlib.tools import BallEndMill, HolderSection, ToolAssembly

SIZE, BASE = (72.0, 60.0), 4.0
CENTRE, TURN = (36.0, 30.0), 35.0
LENGTH, WIDTH, ROUND = 60.0, 20.0, 14.0
STRIPS = 48
# What a rough leaves on the part.
LEFT = 0.3
CUT = dict(feed_mm_min=1200, plunge_mm_min=400, spindle_rpm=12000, coolant="flood", tool_number=1, length_register=1)

_FLANK = math.asin(WIDTH / 2 / ROUND)
_SIN, _COS = math.sin(math.radians(TURN)), math.cos(math.radians(TURN))


def place(along, across):
    """A point of the bar, from its middle along and across it, on the plate."""
    return (CENTRE[0] + along * _COS - across * _SIN, CENTRE[1] + along * _SIN + across * _COS)


def height(x, y):
    """The part's height."""
    dx, dy = x - CENTRE[0], y - CENTRE[1]
    along, across = dx * _COS + dy * _SIN, dy * _COS - dx * _SIN
    if abs(along) > LENGTH / 2 or abs(across) > WIDTH / 2:
        return BASE
    return BASE + math.sqrt(ROUND**2 - across**2) - ROUND * math.cos(_FLANK)


def surface():
    """The plate's top and the bar's, which stands on it: a facet is the top of all that lies under it."""

    def at(along, k):
        flank = _FLANK * (2 * k / STRIPS - 1)
        x, y = place(along, ROUND * math.sin(flank))
        return (x, y, BASE + ROUND * (math.cos(flank) - math.cos(_FLANK)))

    a, b, c, d = ((x, y, BASE) for x, y in ((0, 0), (SIZE[0], 0), SIZE, (0, SIZE[1])))
    triangles = [(a, b, c), (a, c, d)]
    half = LENGTH / 2
    for k in range(STRIPS):
        a, b, c, d = at(-half, k), at(half, k), at(half, k + 1), at(-half, k + 1)
        triangles += [(a, b, c), (a, c, d)]
    # The chords' height under the arc.
    error = ROUND * (1 - math.cos(_FLANK / STRIPS))
    return SurfaceMesh(tuple(triangles), error, source=dict(model="arched bar", revision="1"))


def blank():
    """The part with at least LEFT on it, as a closed mesh on a 1 mm grid."""
    nx, ny = int(SIZE[0]), int(SIZE[1])
    near = (-1, -0.5, 0, 0.5, 1)
    top = {
        (i, j): (float(i), float(j), LEFT + max(height(i + u, j + v) for u in near for v in near))
        for i in range(nx + 1)
        for j in range(ny + 1)
    }
    bottom = {key: (x, y, 0.0) for key, (x, y, _) in top.items()}
    triangles = []
    for i in range(nx):
        for j in range(ny):
            q = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
            for a, b, c in ((q[0], q[1], q[2]), (q[0], q[2], q[3])):
                triangles += [(top[a], top[b], top[c]), (bottom[a], bottom[c], bottom[b])]
    edge = [(i, 0) for i in range(nx)] + [(nx, j) for j in range(ny)]
    edge += [(i, ny) for i in range(nx, 0, -1)] + [(0, j) for j in range(ny, 0, -1)]
    for p, q in zip(edge, edge[1:] + edge[:1]):
        triangles += [(bottom[p], bottom[q], top[q]), (bottom[p], top[q], top[p])]
    return StockSpec.from_mesh(StockMesh.from_triangles(triangles), 0.5)


def job(**options):
    """The whole top finished with a 6 mm ball, on what a rough left."""
    tool = ToolAssembly(
        "ball6",
        BallEndMill("b6", diameter=6, flute_length=30, overall_length=75, flutes=2, shank_diameter=6),
        45,
        95,
        (HolderSection(45, 95, 20, 20),),
    )
    op = Parallel(
        "finish",
        tool,
        surface(),
        BASE - 0.1,
        0.5,
        20,
        entry=RampEntry(angle_deg=10, min_length_mm=1),
        **CUT,
        **options,
    )
    setup = Setup("top", blank(), (tool,), (OperationNode(op, sources=()),), (0, 0, 40))
    return Job("arched-bar", "1", (setup,))
