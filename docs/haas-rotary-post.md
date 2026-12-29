# Haas mills with rotary axes

`examples/haas_rotary_post.py` adds the fourth and fifth axis to the
[Haas NGC post](haas-ngc-post.md): its settings, numbers and initialization are
the same. The rotary words are from the Mill Operator's Manual 96-8210 (2020 and
rev. T, March 2023) and the UMC supplement (2020), quoted with pages in
[Multi-axis controllers, 3](multi-axis-controllers.md#3-haas-ngc). How a
machine, its setups and their modes are declared is in
[Posts](posts.md#machines-with-rotary-axes).

```python
from haas_rotary_post import HaasRotaryDecoder, HaasRotaryPost, define_machine, rotary_words
from camlib.post import post_setups

words = rotary_words(
    kinematics,
    decimals=3,
    axis_tolerance_deg=0.01,
    modes=("joints", "plane", "tool_centre_point"),
    inverse_time_decimals=3,
    plane_function="G254",
    b_offset_is_zero=True,
)
machine = define_machine("My UMC", tool_settings, kinematics, words, traverse_feed_mm_min=6000,
                         coordinate_system="fanuc", h_t_agreement=True, g92_shift_mm=(0, 0, 0),
                         rotation_scaling=True, **declared)
done = post_setups(setups, machine, post=HaasRotaryPost, decoder=HaasRotaryDecoder)
```

## What it writes

| Topic | Choice | Source |
| --- | --- | --- |
| Before a turn | `G53 G0 Z`, `G53 G0 X`, `G53 G0 Y`, then the rotary axes, one in a block | `G53` "will also ignore tool offsets" (p. 344). Rapids move each axis at its own rate (p. 244), so each block has one linear axis |
| Start | every rotary axis is named before the first tool change, also where it stands there | run again, the program finds the table where it left it, and turns it back: from `C1080.` to `C0.` that is three turns, as `C960.` is 960 degrees |
| Brakes | `M11`/`M13` before the turn, `M10`/`M12` after | p. 245, where `RotaryJoint.clamp_codes` declares that the program works them |
| Rotary words | the angle on an endless scale | the manual's own `C960.` turns 960 degrees |
| Tables, plane mode | `G43 H`, `G254`, X and Y, then Z, ..., `G255` | the work offset turns with the table; all rotary motion is complete before it, X/Y and Z in separate blocks (UMC supplement, p. 21). The offset's B value must be 0 |
| Heads, plane mode | `G43 H`, `G268 X Y Z I J K Q123`, ..., `G269` | `G268` turns no axis: the program turns them before it, and the decoder refuses a plane the tool is not square to |
| Tool centre point | every rotary axis to 0, `G234 H`, the turn with the tip walked round, ..., back to 0, `G49` | "The rotary axes must be at 0 before commanding G234" (96-8210 rev. T, p. 395). The turns are made at the index position |
| Feed | `G93` for every block that turns an axis, `F` at most 45000 | p. 244 |
| Cylinder | `G107 A0. Y0. R<radius>`, ..., `G107` | one table along machine X or Y |

How the tool axis moves inside a `G234` block is not stated. The program gives
the rotary angles, and the axes are taken to move linearly, which is the law
with the larger deviation from the plan.

## What must be declared

- `plane_function`: `"G254"` for tables, `"G268"` for a head (or a control that
  has it).
- `b_offset_is_zero=True` for `G254`.
- `cylinder=dict(sense=, zero_deg=)`: which way a positive `G107` word turns the
  axis; the manual does not say. Prove it on the machine.

## Not written

- `G253`, which lets the control choose which way its axes turn: the program
  turns them itself.
- `G234` together with `G254`; `G112`, a lathe code.
- An arc in a plane that is not one of the setup's own, and everything under
  `G234`, is written as checked lines.

No controller has run these programs.
