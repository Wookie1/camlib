# FANUC mills with rotary axes

`examples/fanuc_30i_rotary_post.py` writes programs for FANUC 30i/31i/32i-MODEL
B machining centres with one or two rotary axes, and for the 0i-MODEL F
without tool centre point control. The words are from B-64484EN/03 ("F30") and
B-64604EN-2/01 ("F0F-M"), quoted with pages in
[Multi-axis controllers, 1](multi-axis-controllers.md#1-fanuc-30i31i32i-model-b-and-0i-model-f).
How a machine, its setups and their modes are declared is in
[Posts](posts.md#machines-with-rotary-axes).

```python
from fanuc_30i_rotary_post import FanucRotaryDecoder, FanucRotaryPost, define_machine, rotary_words
from camlib.post import post_setups

words = rotary_words(
    kinematics,
    control="30i-B",
    decimals=3,
    axis_tolerance_deg=0.01,
    modes=("joints", "plane", "tool_centre_point"),
    linear_rapids=True,          # LRP, 1401#1 = 1
    roll_over=(False, True),     # ROA, 1008#0, for each rotary axis
    inverse_time_max=9999.999,
    inverse_time_decimals=3,
    tool_centre=dict(posture_control=True, deviation_mm=0.005, wkp=0, inz=1, trc=0, adx=0,
                     high_speed_smooth=False),
    plane=dict(cfw=0),
)
machine = define_machine("My 5-axis", tool_settings, kinematics, words, **declared)
done = post_setups(setups, machine, post=FanucRotaryPost, decoder=FanucRotaryDecoder)
```

## What it writes

| Topic | Choice | Source |
| --- | --- | --- |
| Before a turn | `G49` with the control point's own position, then `G53 G0 Z`, `G53 G0 X Y` | F30, p. 300: cancel the length offset before `G53`. A bare `G49` moves the machine by the offset unless TOS (5006#6) = 1, so it is written with the position it stands at |
| Length | `G43 H` in the block of the setup's first position | F0F-M, p. 187: a bare `G43` is a move by the offset |
| Tilted plane | `G68.2 P3 Q1 X Y Z I J K`, `G68.2 P3 Q2 I J K`, `G53.1`, ..., `G49`, `G69` | F30, pp. 799-800. Two vectors, so no angle is rounded. The rotary axes are at the setup's angles before it: `G53.1` finds nothing to turn while the tool is over the part |
| Tool centre point | `G43.4 H P1` with posture control, `G43.4 H P0` without; `L0` where the high-speed smooth option is fitted | `P` is always written: left out, parameter 19604#0 decides. `P1` moves the tool axis on the great circle, `P0` moves the rotary axes linearly. `P3` changes the axis within a tolerance of its own and is refused |
| Table coordinates | the tip on the turned part (WKP = 0), or on the machine (WKP = 1) | F30, p. 695, parameter 19696#5 |
| Feed | `G93` for every block that turns an axis; `G94` with millimetres and degrees in one root where inverse time is not declared | F30, p. 132 and 1.10 of the controllers page. With RFD (1408#0) = 1 `G94` is not written for such a block |
| Cylinder | `G1`, `G7.1 A<radius>`, ..., `G7.1 A0.` | F30, p. 66: `F` is the speed on the circumference; no `G0` inside |
| Face | `G1`, `G12.1`, ..., `G13.1` | no `G0` inside |
| Numbers | always with a decimal point | without one the control may read least increments |

## What must be declared

- `deviation_mm`: parameter 19752 with CRS (19746#6) = 1. Under `G43.4` the
  control may leave the tip's line by that much; it is added to every block's
  error and has to fit in `tolerance_mm` with it. With CRS = 0 the manual
  bounds nothing, and tool centre point control is refused.
- `tit=0` (19605#7) for a machine with a rotary axis in the head that uses
  `G93`: with 1 the control leaves tool centre point control without an alarm
  (F30, pp. 706, 2101).
- `inz` (19754#5): with 0 the table must be at 0 when `G43.4` starts (F30, p.
  696), and the program turns it there first.
- `trc` (11260#7): with 1 a rapid under `G43.4` does not keep the tip on its
  line (F30, p. 709); traverses are then feed moves.
- `cfw` (11221#4): with 1 `G53.1` turns an axis that the tool direction leaves
  free (F30, pp. 835-836), and such a setup is refused in the plane mode.
- `polar=dict(x=, second=, sense=)`: whether X and C inside `G12.1` are radius
  or diameter figures. FANUC's manuals disagree, a wrong one halves or doubles
  the figure, and there is no default. Prove it on the machine.
- `roll_over`: the axes with ROA = 1. They take the shorter way to a word
  (RAB = 0, RAA = 0), so longer turns are written in parts, and
  `start_rotary_deg` is needed. Every rotary axis is named before the first tool
  change, also where it stands there: run again, one with roll-over goes back the
  shorter way (either way when it is half a turn), and one without unwinds the
  turns it made.

## Not written

- `G43.5` and the other forms where the tool axis is a vector: the control
  chooses the rotary angles, and the program would not say which.
- Arcs under `G43.4`: they are written as checked lines.
- Axes with RAB or RAA = 1: what a signed word does there is not stated in full.
- `G43.4`, `G43.5` and `G12.1` on the 0i-F: its machining centre manual
  (edition /01) does not have them.

No controller has run these programs. The parameters are inputs you supply.
