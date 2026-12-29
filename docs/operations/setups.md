# Several setups on one stock

[All operations](../operations.md) · 3+1 and 3+2: one part cut from several directions, turned by hand or by
the machine. The [multi-axis guide](../multi-axis-guide.md) has complete jobs.

A job whose setups cut the same piece from different directions keeps **one** tri-dexel stock, in the part's own
coordinates. Each setup starts from exactly what the ones before it left, undercuts included, so a later setup's rest
cuts, entries and rapids see the earlier cuts.

```python
job = camlib.Job(
    "bracket", "1", setups,
    stock=camlib.DexelStockSpec((0, -20, -20), (40, 20, 20), cell_size_mm=0.25),
    part=camlib.SolidCheck("bracket", "1", finished_part_mesh, tolerance_mm=0.4, gouge_tolerance_mm=0.02),
)
```

- The stock is the box, or what stands in it: `DexelStockSpec.round_bar(radius_mm, from_mm, to_mm, cell_size_mm, axis=,
  point_mm=)` for a round bar, `DexelStockSpec.from_mesh(StockMesh(...), cell_size_mm)` for any closed solid (a casting,
  a forging, a pre-machined blank) with its undercuts and holes. Rapids, entries and rest cuts see it as it is.
- `Setup.frame` places a setup in the part: its origin and directions in the part's coordinates, its z the way the tool
  points (tip to spindle). Every operation is written in the setup's own coordinates, as in any setup, with +Z up.
- Leave `Setup.stock` `None`. Planners work from a height view of the shared stock along the setup's Z, on a grid over
  the whole stock at its cell size; give a `StockSpec` box there (it must cover the whole stock) for another cell size.
- `part` is optional: the finished part, a closed mesh in the part's coordinates. Every move of every setup is proven
  not to cut into it, and the finished stock is compared with it once, after the last setup. Where two cut walls meet
  the rays decide to about 1.5 cells, so `tolerance_mm` should be no less; `gouge_tolerance_mm` is the moves' own.

`job.regenerate()` runs the setups in order. `run.results[setup_id]` has the stock it left (`state`), every check
result that is not clear (`findings`, `status`) and its joint values (`rotary`); `run.part` is the finished stock against
the part and `run.status` the worst of all. `job.record(setup_id)`, `job.post(setup_id)` and `job.post_nc(setup_id)` run
the setups before it first; `stock_before=run.results[...]` gives them what those left instead.

## By hand, or on a rotary table (3+1)

Without `Setup.rotary` the operator turns the part between the setups, and each setup is a program of its own, in the
setup's own coordinates: leave `Machine.frame` out, or give it the setup's frame. With it
the machine turns the part. Declare its joints as [the machine's kinematics](../python.md), with the part placed on it by
`part_to_machine`:

```python
a = camlib.RotaryJoint("A", "work", (-1, 0, 0), (0, 0, 120), 3600, travel_deg=(-10, 370), clamp_codes=("M10", "M11"))
table = camlib.RotaryMachine(
    camlib.Kinematics((a,), gauge_mm=(0, 0, 600), part_to_machine=camlib.WorkFrame((0, 0, 120))),
    min_mm=(-300, -200, -500), max_mm=(300, 200, 0),
    crash_model=machine_model,
)

# The four sides of a bar along X: the table turns about -X, so at A 90 the part's -Y is up.
sides = [(0, 0, 1), (0, -1, 0), (0, 0, -1), (0, 1, 0)]
setups = tuple(
    camlib.Setup(
        f"side{k}",
        stock=None,
        tools=(mill,),
        operations=(camlib.OperationNode(pocket),),
        initial_position_mm=(0, 0, 50),
        frame=camlib.WorkFrame((0, 0, 0), (1, 0, 0), (0, z[2], -z[1]), z),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        rotary=table,
        index_position_mm=(0, 0, -100) if k else None,
    )
    for k, z in enumerate(sides)
)
```

`frame.z` is all that says which way up: the job solves the joint values. `index_position_mm` is where machine X, Y and
Z stand while the machine turns **to** a setup: with the tool clear of the part, what holds it and the turning table.
There is no default, and a setup the machine turns to is refused without one.

## On two rotary axes (3+2)

The same, with both joints declared and each setup's plane tilted. This one looks at a face 30 degrees from the top,
its X along the face:

```python
c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
tilted = camlib.WorkFrame(origin_mm=(60, 20, 40), x=(c, 0, -s), y=(0, 1, 0), z=(s, 0, c))
trunnion = camlib.RotaryMachine(
    camlib.Kinematics(
        (
            camlib.RotaryJoint("A", "work", (-1, 0, 0), a_point, 3600, travel_deg=(-120, 30)),
            camlib.RotaryJoint("C", "work", (0, 0, -1), c_point, 7200, wraps=True),
        ),
        part_to_machine=part_on_table,
        prefer=("A", "-"),
    ),
    min_mm=low, max_mm=high,
)
camlib.Setup("chamfered_face", stock=None, frame=tilted, rotary=trunnion, index_position_mm=(0, 0, -50), **rest)
```

Two joints usually reach a direction in two ways. The job takes, in this order: one that keeps the setup's start and its
whole stock inside the linear travel; the sign `prefer` asks for; the least turning time from the setup before.
`job.compile().setup(id).rotary` says what was taken (`rotary_deg`, `index_time_s`, the range of machine X, Y and Z over
the stock, `linear_mm`, whether that whole range is in the travel, `whole_stock_in_travel`, and how the setup's X lies on
the machine, `x_turn_deg`) and lists every other solution with its `reason`. `RotaryMachine(rotary_deg=...)` states the
values instead.

`index_position_mm` may be given to the first setup too: a program that is not told where the rotary joints stand at its
start turns them to that setup there.

## What is refused, and when

Before anything moves, naming the setup: a direction the joints cannot give, or only outside their travel (with the angle
it would take); a setup whose start is outside the linear travel in every solution; a stated `rotary_deg` that does not
point the tool along the setup's Z.

While a setup is planned: a move that leaves the linear travel; and the move to the next setup when it is not proven
clear. That move is part of the setup it leaves: up to the index position, across, brakes off, the turn, brakes on,
across and down to the next setup's start. The tool, its holder included, is checked against the stock all the way round,
and with `crash_model` (the machine's bodies, with the same kinematics) every body against every other, the two that may
touch named. One joint turns at a time where that is needed to pass, and where the machine's rapids are not declared to
run on a line. The brakes are typed events (`camlib.motion.RotaryClamp`).

The checks of a setup are those of any setup, in its own coordinates: a scene's fixtures are where they stand in that
setup. The machine's own bodies are proven for the index move here, and for every move of the posted program, index moves
included, by its check against `Machine.crash_model`.

## Programs

`job.post_nc(setup_id, machine=...)` writes one setup's program. Where the machine turns, `Machine.kinematics` must be the
ones the setups were planned for. `job.post_program(machine=..., path=..., accept=...)` writes one program for the whole
job, with the index moves and the brakes between; it is read back, and what was read is run on the one stock with every
setup's checks and the comparison with the finished part, and against the machine's bodies (`Machine.crash_model`) from
the first block to the last, before the file is released. Without a crash model it needs `accept={"unchecked_machine"}`,
as `post_nc` does. A tool that stays in the spindle from one setup to the next is not changed again. The program has to
know where the rotary joints stand as it starts: `Machine.rotary_setup=RotarySetup(start_rotary_deg=...)`, the crash
model's `initial_rotary_deg`, or an `index_position_mm` for the first setup too, where the program then turns them. A
program whose first setup starts at that position goes there first (Z, then X and Y), whether or not a joint turns.
Before the tool first comes down the program names every rotary joint, so that a run for the next part turns back what
this one leaves turned. It does so where that turn is shown clear of the machine and the new blank: at the first setup's
index position, at the top of Z over it, or after the tool change; where it is at none of them, `premises` says which
joint to put back by hand ([Postprocessors](../posts.md)).
`post` and `post_nc` choose the same place. They write the program as they plan it and know where it ends only then, so
where the turn back meets something the setup is planned and written once more for each place tried, as the program is
checked for release (`export`, `check_release`, `check_machine`). The run of `post` is then that program's: its playback,
its journal and its text; a `Player` made before has to be made again.
`on_operation` and `on_progress` give each setup's planning as it goes. `on_replay` gives what a player shows: every move
of the program as read back, index moves included, with the stock after it (`state.changed_rays(update)`: only what the
move changed), its line in the program and its time; also for a program that is then refused.
`job.programs()` gives the planned programs to a post of your own, each with a `RotarySetup`: its joint values, its index
position and the planned way to it (`index_moves`).

Not supported: lathe setups, per-cell blank bounds (`InitialStock`: give the blank's solid to the job's stock) and the
regeneration cache on a shared stock.
