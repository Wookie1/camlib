# SINUMERIK mills with rotary axes

`examples/siemens840d_rotary_post.py` writes native SINUMERIK programs for 840D
sl, ONE and 828D machines with one or two rotary axes. Every word is from
Siemens' programming, cycles and transformation manuals, quoted with pages in
[Multi-axis controllers, 2](multi-axis-controllers.md#2-siemens-sinumerik-840d-sl-828d-one).
How a machine, its setups and their modes are declared is in
[Posts](posts.md#machines-with-rotary-axes).

```python
from siemens840d_rotary_post import Siemens840DRotaryDecoder, Siemens840DRotaryPost, define_machine, rotary_words
from camlib.post import post_setups

words = rotary_words(
    kinematics,
    control="840D",
    decimals=4,
    axis_tolerance_deg=0.01,
    modes=("joints", "plane", "tool_centre_point"),
    inverse_time_max=99999,
    inverse_time_decimals=3,
    swivel=dict(record="", reference="C"),
    orientation=dict(law="great_circle", md21104=True, md21180=0, pole_limit_deg=2, oriaxesfr=True),
)
machine = define_machine("My 5-axis", tool_settings, kinematics, words,
                         coolant_codes={"off": "M9", "flood": "M8"}, **declared)
done = post_setups(setups, machine, post=Siemens840DRotaryPost, decoder=Siemens840DRotaryDecoder)
```

## What it writes

| Topic | Choice |
| --- | --- |
| Start | `G601` and `CFTCP`: exact stop at every block end, and `F` at the cutter's centre; `RTLION`: `G0` moves the axes together along a line, not each on its own (SPG, pp. 186-189) |
| Work offset | `G54` to `G57`, then `G505` and `G506` on 840D sl and ONE, `G58` and `G59` on 828D. On 840D sl `G58` and `G59` replace parts of the programmable offset instead, and 828D has no `G505` or `G506` (SPG, pp. 150-151, 330-331) |
| Before a turn | the mode is left first, then `G0 SUPA Z... D0`, `G0 SUPA X... Y... D0`, Siemens' own form. `SUPA` suppresses every frame for its block, `D0` the tool length |
| Rotary words | `A=90` for an axis between limits; `C=ACP(270)` or `C=ACN(270)` for one that runs round (`RotaryJoint.wraps`), so the way is stated. `DC`, the shorter way, is refused when read |
| Start | every rotary axis is named before the first tool change, also where it stands there: `G0 A=0 C=ACP(0)`. Run again, `A` goes back on its scale and `C` in the positive direction to 0, less than a turn |
| Tilted plane | `CYCLE800(0,"record",0,57,X,Y,Z,A,B,C,0,0,0,dir,0,1)`, ..., `CYCLE800()`. `_MODE` 57 turns about X, then the new Y, then the new Z. The axes are at their angles before it, and `_DIR` is the side of the reference axis they stand on: the decoder works out both pairs of angles and refuses a call that would turn the machine over the part |
| Tool centre point | `TRAORI`, the work offset again, `ORIWKS` `ORIVECT` for a great circle or `ORIMKS` `ORIAXES`/`ORIAXESFR` for linear rotary axes, ..., `TRAFOOF`, the work offset again. Selecting or ending a transformation drops the work offset |
| Near the pole | inside $MC_TRAFO5_POLE_LIMIT the control leaves the great circle and moves the rotary axes linearly: those blocks have to fit `axis_tolerance_deg` with that difference and the limit counted, or are written with `ORIMKS` |
| Feed | `G93` for every block that turns an axis, `G94` for the rest: how rotary axes count in `F` under `G94` depends on `FGROUP` and machine data |
| Cylinder | `TRACYL(<diameter>)`: X from the table's axis, Z along it, Y round it. **Lines only** |
| Face | `TRANSMIT` |

## What must be declared

- `swivel`: the name of the `CYCLE800` data record (`""` when there is one) and
  the rotary axis its direction refers to.
- `orientation`: `law`; `md21104` ($MC_ORI_IPO_WITH_G_CODE), which decides
  whether `ORIVECT` or `ORIWKS` rules; `md21180`, which must be 0, or the control
  changes the end angles itself; the pole limit; whether the software has
  `ORIAXESFR`. With MD21104 = FALSE a great circle needs the tool axis as a
  vector, and the program would no longer say which angles the axes take: use
  `law="joints"`.
- `cylinder=dict(sense=, zero_deg=)` (MD24810, MD24800) and
  `face=dict(sense=, zero_deg=)` (MD24910, MD24900).
- `coolant_codes`: the builder's M codes.
- `compressor`, on an 828D: whether it has NC block compression, an option there
  in 2013 (SPG, p. 458) and standard on its mills in software 5.25 (S828,
  p. 1146). The program ends it with `COMPOF` where it does; where it doesn't,
  the control has no such word.

## Not written

- On the 828D: more than four axes in a block (S828, p. 672), and great circles,
  which it does not have.
- Tool axes as vectors (`A3= B3= C3=`), arcs under `TRAORI` and `TRACYL` (they
  become checked lines), `TRACYL` with groove side offset, and the milling
  cycles of the control (holes are explicit moves).
- `SPOS` positioning of a spindle used as the C axis: the C axis is declared as
  a rotary axis, already switched to axis mode.

No controller has run these programs. The machine data are inputs you supply.
