# Multi-axis guide

How to write a job for a machine with rotary axes: tilted setups (3+1, 3+2),
work round one axis (wrapped, rotary), and passes whose tool turns while it cuts
(swarf, five-axis finishing). First comes the machine, because a job on a
wrongly declared one passes every check and still crashes.

What each operation does and refuses is in [Operations](operations.md), the
words each control gets in [Postprocessors](posts.md#machines-with-rotary-axes),
the mathematics in [Multi-axis machining](multi-axis.md). The examples are one
script, run in order (`python/tests/test_multi_axis_guide.py` runs it). Its
machine and its cutting data are made up: put your own in their place.

## 1. Declare the machine

camlib knows no machine and guesses nothing from a joint's letter: builders
differ in which way A, B and C turn. You declare each rotary joint.

```python
import math

import camlib
from camlib.motion import Line
from camlib.planar import Boundary, Component, PlanarRegion

# A trunnion: a cradle A along X, 50 mm below the table's face, that carries a round table C.
trunnion = camlib.Kinematics(
    (
        camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, -50), 3000, travel_deg=(-30, 120)),
        camlib.RotaryJoint("C", "work", (0, 0, -1), (0, 0, 0), 6000, wraps=True),
    ),
    gauge_mm=(0, 0, 0),
    part_to_machine=camlib.WorkFrame((0, 0, 0)),
)
machine = camlib.RotaryMachine(trunnion, min_mm=(-300, -300, -100), max_mm=(300, 300, 400))

# A mill with one rotary table along X, which turns without end.
bar_table = camlib.RotaryMachine(
    camlib.Kinematics((camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 0), 3600, wraps=True),)),
    min_mm=(-100, -100, 0),
    max_mm=(100, 100, 200),
)
```

- **Order.** The joints that carry the part first, from the machine's base to the
  part (the cradle before the table on it), then those that carry the tool, from
  the base to the spindle. At most two in all.
- **`side`.** `"work"` turns the part, `"head"` the tool.
- **`axis`.** The direction a **positive** word turns that body about, by the
  right-hand rule: point the right thumb along it and the fingers curl the way the
  part (or the head) goes. A table often has the negative axis: here positive A
  turns the part about -X.
- **`point_mm`.** Any point on the joint's centre line, in machine coordinates,
  with every rotary joint at zero.
- **`gauge_mm`.** Where the spindle's gauge point is when X, Y and Z all read 0. On
  this made-up machine that is the centre of the table's face; on many it is the
  top of the travel, and then the table is at a negative Z.
- **`part_to_machine`.** The part's zero and directions on the machine with the
  rotary joints at zero: what the work offset holds.
- **`travel_deg`** or **`wraps=True`**, and the greatest rate in degrees a minute.
- `prefer=("A", "+")`, not needed here, picks between the two ways most directions
  can be reached by the sign of one joint. Without it the shorter turn is taken.
- `clamp_codes=("M10", "M11")` on a joint names its brake's codes, on and off,
  where the program works them.

`RotaryMachine` adds the travel of X, Y and Z, and with `crash_model=` the
machine's bodies ([machine checking](machine.md#rotary-joints)). Without them the
turn between two setups is proven clear of the stock only, not of the cradle, the
column or a clamp. With them a five-axis operation also leans its tool only where
the head, the table and what holds the part stand clear of each other, so no limit
on the tilt has to be guessed.

## 2. Check the signs before the first cut

A wrong sign, centre or part zero is not found by any check in camlib: the
program is compared with the machine as declared. Compare the declaration with the
machine, by hand, once.

**Which way each joint turns.** `pose(linear, rotary_deg, gauge)` says which point
of the part is at the tip, and which way the tool points in the part, with the
joints standing there. For the trunnion, with a tool 100 mm long:

```python
# C at 90: the tip 10 mm to the +X side of the centre is over the part's +Y side.
tip, axis = trunnion.pose((10, 0, 100), (0, 90), 100)
assert math.dist(tip, (0, 10, 0)) < 1e-9 and math.dist(axis, (0, 0, 1)) < 1e-9

# A at 90: the part's -Y side is up.
tip, axis = trunnion.pose((0, 0, 100), (90, 0), 100)
assert math.dist(axis, (0, -1, 0)) < 1e-9
```

Now do it. Take the tool out, move the spindle well clear, and command each joint
alone to +10 degrees:

| Declared | What a positive word must do |
| --- | --- |
| `"work"`, `(-1, 0, 0)` | the edge of the table toward -Y rises |
| `"work"`, `(1, 0, 0)` | the edge toward +Y rises |
| `"work"`, `(0, -1, 0)` | the edge toward +X rises |
| `"work"`, `(0, 1, 0)` | the edge toward -X rises |
| `"work"`, `(0, 0, -1)` | the table turns clockwise seen from above |
| `"work"`, `(0, 0, 1)` | the table turns counterclockwise seen from above |
| `"head"`, `(0, 1, 0)` | the tool's tip swings toward -X, the spindle's upper end toward +X |
| `"head"`, `(1, 0, 0)` | the tip swings toward +Y, the upper end toward -Y |

If it goes the other way, turn the declared `axis` round. Do not change the
control's parameter to suit camlib.

**Where the centres are.** Clamp a block, touch one corner of it with a probe or an
edge finder of known length with every rotary joint at 0, and touch the same corner
again with each joint turned. `linear` gives what X, Y and Z must read:

```python
corner = (20, 10, 0)  # in the part's coordinates
for rotary, reads in (((0, 0), (20, 10, 100)), ((0, 90), (10, -20, 100)), ((90, 0), (20, 50, 40))):
    assert math.dist(trunnion.linear(corner, rotary, 100), reads) < 1e-9
```

Three readings that agree show the signs, the centres and the part's zero
together. One that is off by the same amount in every position is the part's zero
or the tool's length. One that is right at 0 and off at 90 is a centre
(`point_mm`): the error is the distance between the two centres times
`2 sin(angle / 2)`, 1.41 times it at 90 degrees. camlib takes the centres as
declared, without an interval for their error, so measure them as closely as the
part needs.

**The first program.** Run it above the part first, in single block with the rapid
turned down: after each turn the tool should stand square over the face you expect.
For a tool centre point mode, turn the joints with the tool standing over a mark on
the table and see that it stays there. If it wanders, the control's own centres or
tool length are not the ones camlib was told.

## 3. Turned setups on one stock (3+1)

One stock for the job, in the part's coordinates; each `Setup.frame` says where its
zero is and, by its z, which way is up. The job solves the angles.

```python
mill = camlib.ToolAssembly(
    "mill6",
    camlib.EndMill("em6", diameter=6, flute_length=20, overall_length=60, shank_diameter=6, center_cutting=True),
    stickout_mm=40,
    gauge_length_mm=70,
    holders=(camlib.HolderSection(40, 70, 8, 8),),
)
cutting = dict(
    feed_mm_min=600, plunge_mm_min=150, spindle_rpm=8000, coolant="flood", tool_number=1, length_register=1
)
checks = camlib.StreamChecks(stock_contact=camlib.StockContactOptions())


def rectangle(name, x0, y0, x1, y1):
    corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    return PlanarRegion(name, (Component(Boundary.polygon(corners)),))


# A 3 mm deep pocket in each long side of a 20 mm square bar: at A 90 the part's -Y is up.
sides = ((0, 0, 1), (0, -1, 0), (0, 0, -1), (0, 1, 0))
bar = camlib.Job(
    "bar",
    "1",
    tuple(
        camlib.Setup(
            f"side{k}",
            stock=None,
            tools=(mill,),
            operations=(
                camlib.Pocket(
                    "pocket",
                    mill,
                    rectangle("area", 5, -6, 25, 6),
                    top_z_mm=10,
                    floor_z_mm=7,
                    stepdown_mm=1.5,
                    stepover_mm=2.5,
                    clearance_z_mm=20,
                    **cutting,
                ),
            ),
            initial_position_mm=(0, 0, 40),
            frame=camlib.WorkFrame((0, 0, 0), (1, 0, 0), (0, z[2], -z[1]), z),
            verification=checks,
            rotary=bar_table,
            index_position_mm=(15, 0, 150),
        )
        for k, z in enumerate(sides)
    ),
    stock=camlib.DexelStockSpec((0, -10, -10), (30, 10, 10), cell_size_mm=0.5),
)
assert [round(s.rotary["rotary_deg"][0]) for s in bar.compile().setups] == [0, 90, 180, 270]
```

`index_position_mm` is machine X, Y and Z while the table turns to the setup. The
turn is proven clear of the stock there, holder included. Leave `rotary` and
`index_position_mm` out to turn the part by hand: each setup is then a program of
its own, on the same stock.

Give the finished part as `Job(part=camlib.SolidCheck(...))` whenever you have it:
every move of every setup is then proven not to cut into it.

## 4. A tilted plane (3+2)

The same, with a frame that leans. This one cuts a 45 degree flat along the top
edge at +X, 3 mm deep at the edge:

```python
s = math.sqrt(0.5)
# Square to the flat, and a point 3 mm down that direction from the edge.
up = (s, 0, s)
foot = (20 - 3 * s, 0, 20 - 3 * s)
flat = camlib.Job(
    "flat",
    "1",
    (
        camlib.Setup(
            "flat",
            stock=None,
            tools=(mill,),
            operations=(
                # Past the material on every side: it falls away from the flat.
                camlib.Pocket(
                    "flat",
                    mill,
                    rectangle("area", -9, -16, 9, 16),
                    top_z_mm=3,
                    floor_z_mm=0,
                    stepdown_mm=1.5,
                    stepover_mm=2.5,
                    clearance_z_mm=15,
                    **cutting,
                ),
            ),
            initial_position_mm=(0, 0, 40),
            frame=camlib.WorkFrame(foot, (s, 0, -s), (0, 1, 0), up),
            verification=checks,
            rotary=machine,
            index_position_mm=(0, 0, 300),
        ),
    ),
    stock=camlib.DexelStockSpec((-20, -10, 0), (20, 10, 20), cell_size_mm=0.5),
)
angles = flat.compile().setup("flat").rotary["rotary_deg"]
assert math.dist(angles, (45, 90)) < 1e-6
```

A at -45 with C at -90 would point the same way and is outside A's travel.
`compile().setup(id).rotary` also lists the solutions not taken and why.
`RotaryMachine(rotary_deg=...)` states the angles instead.

## 5. Round one axis: rotary and wrapped

`RotaryRoughing` and `RotaryFinishing` cut a closed mesh with the tool on the axis'
radius while the part turns; `Wrap` puts a flat drawing on the cylinder. All in one
setup, whose Z is square to the axis.

State the stock as it is in the chuck. Square stock is the box
(`DexelStockSpec(min, max, cell)`); a round bar is
`DexelStockSpec.round_bar(radius_mm, from_mm, to_mm, cell_size_mm)`, about X unless
`axis=` and `point_mm=` say otherwise. A bar given as its box has four corners that
are not there: the rapids must clear them, and the first levels cut air. A casting or
a pre-machined blank is `DexelStockSpec.from_mesh(StockMesh(...), cell_size_mm)`.

```python
def cylinder(radius, length, n=96):
    """A closed bar along X; its flats lie inside the circle by up to its stated error."""
    ring = [2 * math.pi * k / n for k in range(n)]
    at = [(radius * math.cos(a), radius * math.sin(a)) for a in ring]
    facets = []
    for (ya, za), (yb, zb) in zip(at, at[1:] + at[:1]):
        facets += [
            ((0, ya, za), (0, yb, zb), (length, yb, zb)),
            ((0, ya, za), (length, yb, zb), (length, ya, za)),
            ((0, 0, 0), (0, yb, zb), (0, ya, za)),
            ((length, 0, 0), (length, ya, za), (length, yb, zb)),
        ]
    return camlib.SurfaceMesh(tuple(facets), radius * (1 - math.cos(math.pi / n)) + 1e-6)


axis = camlib.RotaryAxis(point_mm=(0, 0, 0), direction=(1, 0, 0), zero=(0, 0, 1))
round_cut = dict(
    cutting, tool=mill, surface=cylinder(10, 30), axis=axis, x_mm=(0, 30), floor_radius_mm=8, clearance_radius_mm=25
)
# Drawn flat: x along the bar, y round it as arc length at radius 10, z outward from there.
slot = camlib.Pocket(
    "slot",
    mill,
    rectangle("slot", 10, -6, 20, 6),
    top_z_mm=0,
    floor_z_mm=-2,
    stepdown_mm=1,
    stepover_mm=2,
    clearance_z_mm=15,
    **cutting,
)
shaft = camlib.Job(
    "shaft",
    "1",
    (
        camlib.Setup(
            "round",
            stock=None,
            tools=(mill,),
            operations=(
                camlib.RotaryRoughing(
                    "rough", stock_radius_mm=17, stepdown_mm=2, stepover_mm=2.5, allowance_mm=0.4, **round_cut
                ),
                camlib.RotaryFinishing("finish", stepover=camlib.PassDistance(2.5), pattern="rings", **round_cut),
                camlib.Wrap(slot, axis, radius_mm=10),
            ),
            initial_position_mm=(0, 0, 40),
            verification=checks,
            rotary=bar_table,
            index_position_mm=(15, 0, 150),
        ),
    ),
    stock=camlib.DexelStockSpec((0, -12, -12), (30, 12, 12), cell_size_mm=0.75),
)
shaft.compile()
```

A cutter over the axis leaves walls parallel to itself. Where the walls have to run
along the part's radii, give `Wrap(..., walls=camlib.RadialWalls(lead_mm=1))`. A
drawing may run past a whole turn. On a table without an end (`wraps=True`) rings
are cut one after another the same way round, and it is never wound back between
them. One that turns only so far goes to and fro, a ring each way.

## 6. Swarf: a ruled wall with the side of the cutter

Say the wall by its foot and head curves (or by a face, `FaceWall`), and how far
the cut may leave it: a straight cutter cannot lie on a wall that twists.

```python
side_mill = camlib.ToolAssembly(
    "mill8",
    camlib.EndMill("em8", diameter=8, flute_length=20, overall_length=70, shank_diameter=8, center_cutting=True),
    40,
    80,
    (camlib.HolderSection(40, 80, 12, 12),),
)
# Upright in the middle, leaning 4.3 degrees one way at one end and the other way at the other.
wall = camlib.GuideWall(
    foot=(Line((0, 0, 0), (40, 0, 0)),),
    head=(Line((0, -1.2, 16), (40, 1.2, 16)),),
)
swarf = camlib.Job(
    "swarf",
    "1",
    (
        camlib.Setup(
            "wall",
            stock=None,
            tools=(side_mill,),
            operations=(
                camlib.Swarf(
                    "wall",
                    side_mill,
                    wall,
                    side="right",
                    direction="conventional",
                    wall_tolerance_mm=0.02,
                    lead_radius_mm=3,
                    clearance_z_mm=30,
                    # The end of a leaning cutter is not level. Half a millimetre under the foot it leaves
                    # nothing standing beside the wall.
                    end=camlib.FootEnd(below_mm=0.5),
                    gouge_tolerance_mm=0.01,
                    holder_clearance_mm=0.5,
                    approach_mm=2,
                    **cutting,
                ),
            ),
            initial_position_mm=(-10, -10, 40),
            verification=checks,
            rotary=machine,
            index_position_mm=(0, 0, 300),
        ),
    ),
    stock=camlib.DexelStockSpec((0, -3, 0), (40, 12, 16), cell_size_mm=0.5),
)
swarf.compile()
```

The operation's report gives `deviation_mm`, the least and greatest distance of the
cut from the wall, proven between the samples; more than `wall_tolerance_mm` is
refused. Give `part=` (the operation's) so that the pass is proven against more than
the wall, and `Job(part=...)` for the run's own checks: both allow that deviation on
the wall and nowhere else, and the run's report names it in `deviations`.

## 7. Five-axis finishing

Give the faces to finish, the contact path and which way the tool leans.

```python
ball = camlib.ToolAssembly(
    "ball6",
    camlib.BallEndMill("ball", diameter=6, flute_length=14, overall_length=75, shank_diameter=6),
    45,
    90,
    (camlib.HolderSection(45, 90, 14, 14),),
)


def cap(x, y):
    """A sphere of radius 40 with its top at z 14."""
    return math.sqrt(40**2 - x * x - y * y) - 26


grid = [-5 + 0.5 * k for k in range(21)]
facets = []
for x in grid[:-1]:
    for y in grid[:-1]:
        a, b, c, d = ((u, v, cap(u, v)) for u, v in ((x, y), (x + 0.5, y), (x + 0.5, y + 0.5), (x, y + 0.5)))
        facets += [(a, b, c), (a, c, d)]
dome = camlib.Job(
    "dome",
    "1",
    (
        camlib.Setup(
            "dome",
            stock=None,
            tools=(ball,),
            operations=(
                camlib.MultiaxisFinish(
                    "finish",
                    ball,
                    # The facets lie under the sphere by up to 0.5^2 / 2 / (2 * 40) mm.
                    camlib.SurfaceMesh(tuple(facets), 0.0016),
                    camlib.ParallelPasses(),
                    camlib.SurfaceAxis(lead_deg=15),
                    clearance_z_mm=30,
                    stepover_mm=0.8,
                    clearance_mm=0.5,
                    retract_mm=1,
                    **cutting,
                ),
            ),
            initial_position_mm=(0, 0, 40),
            verification=checks,
            rotary=machine,
            index_position_mm=(0, 0, 300),
        ),
    ),
    stock=camlib.DexelStockSpec((-5, -5, 0), (5, 5, 14.25), cell_size_mm=0.5),
)
dome.compile()
```

Declare the error your mesh really has: a mesh declared exact is finished as the
polyhedron it is, the tool swinging at every edge. Put everything else the tool must
keep off, clamps too, into `part=`; `avoid_tilt_deg=` then lets it turn away where it
would touch, by the least angle that clears, to within 0.1 degree. How to choose
the axis and the passes is in
[Operations](operations/five-axis.md#five-axis-finishing-multiaxisfinish-multiaxiscontour).

## 8. Run it, and write the program

```python
def results(job):
    """What each setup left, and the worst of all checks."""
    with job.regenerate() as run:
        for _ in run:
            pass
    return run.results, run.status
```

`results[setup_id].state` is the stock, `.findings` every check that is not clear.
`job.post_program` writes one program for all setups, reads it back, and runs what it
read on the same stock with the same checks. Here for LinuxCNC, whose example post is
in `examples/` (put it on `PYTHONPATH`):

```python
from linuxcnc_rotary_post import define_machine, rotary_words


def linuxcnc(job):
    """The job's machine on LinuxCNC, every tool changed with its tip kept where it is."""
    header = job.compile().setups[0].program_header()
    kinematics = job.setups[0].rotary.kinematics
    return define_machine(
        "Made-up mill",
        tuple(
            camlib.ToolSetting.for_tool(t, number=1, length_register=1, position_after_mm=header.initial_position_mm)
            for t in header.tools
        ),
        kinematics,
        rotary_words(
            decimals=3,
            axis_tolerance_deg=0.02,
            wrapped=(False,) * len(kinematics.joints),
            inverse_time_decimals=4,
            # The machine's own words for its tool centre point kinematics, for tools that turn while they cut.
            tool_centre_words=("M428", "M429"),
            tool_length_wired=True,
        ),
        tool_change_position_mode="preserve_tip",
        output_units="mm",
        decimals=3,
        max_feed_mm_min=10000,
        max_spindle_rpm=30000,
        rapid_mm_min=6000,
        planes=("xy", "xz", "yz"),
        arcs=True,
        helices=True,
        max_sweep_rad=math.tau,
        max_tool_number=99,
        max_length_register=99,
        tool_changes=True,
        flood=True,
        mist=False,
    )


def write(job, path):
    return job.post_program(machine=linuxcnc(job), path=path, accept={"unchecked_machine"})
```

`accept={"unchecked_machine"}` says on purpose that the machine's bodies were not
checked; what the release covers, and how to have them checked, is in
[Programs](operations/setups.md#programs). An `uncertain` or `violation` result refuses the
program, and nothing is written.

Settings such as `wrapped`, the tool centre words and the wiring of the tool length
are the control's: read them in its configuration.
[Rotary control settings](rotary-control-settings.md) lists them for every control.

## Limits

- Two rotary joints at most, each turning about one line; no tool changer or
  tailstock as a joint.
- A tool that leans or turns needs tri-dexel stock. Avoid areas and containment of
  the setup are refused with it: use `part=`, or the machine's bodies.
- The rotary centres, directions and the part's place are taken as declared
  (section 2).
- The cutting moves are proven for the path as written. Servo lag, blending and the
  control's own smoothing are not modelled.
- No program has yet been proven on a real machine: dry-run and single-block it.
