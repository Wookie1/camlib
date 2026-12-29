# Centroid mills with rotary axes

`examples/centroid_rotary_post.py` adds one or two rotary axes to the
[Centroid CNC12 post](centroid-post.md): its settings and initialization are the
same. The rotary words are from the *Milling Machine Operators Manual*, CNC12
v5.42+, quoted with pages in
[Multi-axis controllers, 5](multi-axis-controllers.md#5-centroid-cnc12). How a
machine, its setups and their modes are declared is in
[Posts](posts.md#machines-with-rotary-axes).

```python
from centroid_rotary_post import CentroidRotaryDecoder, CentroidRotaryPost, define_machine, rotary_words
from camlib.post import post_setups

words = rotary_words(
    kinematics,
    decimals=3,
    axis_tolerance_deg=0.01,
    modes=("joints",),
    inverse_time="minutes",
    inverse_time_max=99999,
    inverse_time_decimals=3,
    smoothing_off=True,
    short_move_merging_off=True,
    twcs_off=True,
)
machine = define_machine("My router", tool_settings, kinematics, words, traverse_feed_mm_min=3000,
                         decimals=3, **declared)
done = post_setups(setups, machine, post=CentroidRotaryPost, decoder=CentroidRotaryDecoder)
```

## What it writes

| Topic | Choice | Manual |
| --- | --- | --- |
| Before a turn | `G49`, `G53 Z`, `G53 X`, `G53 Y`, then the rotary axes | p. 251: `G53` is itself the rapid move, for its own block. Whether it leaves a length offset out is not stated, so the offset is cancelled first |
| Start | every rotary axis is named before the first tool change, also where it stands there. Run again it is turned back over every turn it made | neither manual has a rule for a shorter way, so the word is taken as the angle on an endless scale |
| Traverses | `G1` at `traverse_feed_mm_min` | as in the three-axis post |
| Tool centre point | `G43.4 H`, `G1` blocks, `G49` | p. 250: "the tip of the tool moves in a straight line", for `G1`. No other move is written |
| Feed | `G93` for every block that turns an axis | what `F` in `G94` means for such a block is not stated |

How the tool axis moves inside a `G43.4` block is not stated. The program gives
the rotary angles, and the axes are taken to move linearly, which is the law
with the larger deviation from the plan.

## What must be declared

- `inverse_time`: `"minutes"`, or `"seconds"` with bit 3 of parameter 56 set.
- `smoothing_off` (parameter 220 is not 1), `short_move_merging_off` (parameter
  86 is 0) and `twcs_off` (the work offset says TWCS=No): each otherwise changes
  what the blocks do, and the post is refused without them.
- `words_turn_with_table=True` for `G43.4` with a rotary table: the manual does
  not say whether X Y Z turn with it. Prove it on the machine, or post in the
  `joints` mode, which needs no such premise.

## Not written

- `G68.1`, the tilted plane: where it puts the plane's origin is not stated.
  Tilted setups on a table use the `joints` mode.
- Cylinder and polar modes: CNC12 has none on a mill.

No controller has run these programs.
