# LinuxCNC mills with rotary axes

`examples/linuxcnc_rotary_post.py` declares a LinuxCNC 2.9 mill with one or two
rotary axes; the post and the decoder are camlib's own
(`camlib.multiaxis_post.RotaryGCodePost`, `RotaryGCodeDecoder`). What the words
mean was read in LinuxCNC's source and documentation at commit 401819e, quoted in
[Multi-axis controllers, 4](multi-axis-controllers.md#4-linuxcnc-29). How a
machine, its setups and their modes are declared is in
[Posts](posts.md#machines-with-rotary-axes), with an example for this control.

## What it writes

| Topic | Choice |
| --- | --- |
| Before a turn | `G53 G0 Z`, `G53 G0 X Y`, then `G0 A... C...`. `G53` words are the machine's own position, whatever length offset is active |
| Brakes | the blocks of `RotaryJoint.clamp_codes`. LinuxCNC's interpreter has no `M10` or `M11`: a brake is a digital output (`"M64 P0"` engages, `"M65 P0"` releases), or a remapped or user-defined M code of the configuration |
| Setup held at an angle | `G43 H` and the setup in the work offset's coordinates; with an upright spindle arcs and drilling cycles stay whole |
| Start | every rotary axis is named before the first tool change, also where it stands there. Run again, `C0` unwinds the turns the table made; with `WRAPPED_ROTARY = 1` it goes on to 0 in the positive direction |
| Rotary words | the angle as it stands, or, on an axis with `WRAPPED_ROTARY = 1`, within a turn, its sign the way it goes |
| Rapids | one straight line of X Y Z and A B C, so `G0` is used for traverses |
| Feed | `G93` for blocks that turn an axis. In `G94` LinuxCNC takes `F` over X Y Z alone, and as degrees a minute when only rotary axes move; the decoder reads both |
| Tool centre point | the two words of `tool_centre_words` around the pass. The rotary axes are at 0 when they are written, because offsets "are generally applicable only for the type 0 default startup kinematics" and the two agree there. In between, the rotary axes move linearly while the tip stays on its line |

LinuxCNC has no tilted plane, cylinder or polar words. With G43 along machine Z
and no tool centre point, a tilted head is posted with
`dataclasses.replace(words, length_in_program=True)`: the program then fits only
the declared gauge lengths.

## What must be declared

- `wrapped`: `[AXIS_L] WRAPPED_ROTARY` for each rotary axis. With 1 the program
  needs `start_rotary_deg`, where the axes stand when it starts.
- `tool_centre_words`: which words select the tool centre point kinematics and
  the identity kinematics in this configuration, for example
  `("M428", "M429")`. The shipped configurations give those two codes different
  meanings, so read them in the machine's own remaps.
- `tool_length_wired=True`: `motion.tooloffset.z` drives the kinematics' tool
  offset pin. Unwired, its tool has length 0.

The rotary programs are run in LinuxCNC's own interpreter in CI as the
three-axis ones are ([what that shows](posts.md#checked-in-linuxcncs-own-interpreter)):
explicit positions with their `G53` retracts, work and length offsets, wrapped
and unwrapped rotary words, `G93` times and the brakes' outputs. The interpreter
runs no kinematics module, so of a tool centre point pass it shows the words and
their times, not the module's motion. No machine has run them.
