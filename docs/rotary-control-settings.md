# Rotary control settings

What to read off a control before you declare a machine with rotary axes. A post
needs these because the same words do different things under other settings.
Nothing has a default: a missing value refuses the words that need it.

First declare the machine itself, and check its signs, as in the
[multi-axis guide](multi-axis-guide.md#1-declare-the-machine). What each word
means, quoted from the makers' manuals, is in
[Multi-axis controllers](multi-axis-controllers.md). No post has been proven on a
real machine.

## Modes each post writes

| Control | Explicit positions (`joints`) | Tilted plane (`plane`) | Tool centre point (`tool_centre_point`) | Cylinder (`cylindrical`) | Face (`polar`) |
| --- | --- | --- | --- | --- | --- |
| [LinuxCNC](linuxcnc-rotary-post.md) | yes | | switched kinematics | | |
| [Haas NGC](haas-rotary-post.md) | yes | `G254` or `G268` | `G234` | `G107` | |
| [FANUC 30i/31i/32i-B](fanuc-rotary-post.md) | yes | `G68.2` | `G43.4` | `G7.1` | `G12.1` |
| [FANUC 0i-F](fanuc-rotary-post.md) | yes | `G68.2` | | `G7.1` | |
| [SINUMERIK 840D sl, ONE](siemens-rotary-post.md) | yes | `CYCLE800` | `TRAORI` | `TRACYL` | `TRANSMIT` |
| [SINUMERIK 828D](siemens-rotary-post.md) | yes | `CYCLE800` | `TRAORI`, four axes at most | `TRACYL` | `TRANSMIT` |
| [Centroid CNC12](centroid-rotary-post.md) | yes | | `G43.4` | | |

What a mode is for is in [Posts](posts.md#machines-with-rotary-axes).

## Every control

`rotary_words(...)` of each post takes these:

| Argument | What it is |
| --- | --- |
| `decimals` | Decimals of a rotary word the control reads |
| `axis_tolerance_deg` | How far the tool's axis may be from the plan inside a block. Yours to choose |
| `inverse_time_max`, `inverse_time_decimals` | The largest `F` of `G93` and its decimals (Haas fixes the largest at 45000; LinuxCNC's helper asks only the decimals) |

A rotary word is rounded too. At 0.001 degree a point 200 mm from a table's axis
is up to 0.0017 mm off, more than the rounding of a 0.001 mm linear word. A program
whose rounding exceeds the machine's tolerance is refused
([how it adds up](multi-axis.md#106-rounding)).

## LinuxCNC

| Argument | Read it in |
| --- | --- |
| `wrapped` | `[AXIS_L] WRAPPED_ROTARY` of each rotary axis |
| `tool_centre_words` | the machine's own remaps: the word that selects the tool centre point kinematics, and the one that selects the identity kinematics. The shipped configurations give `M428` and `M429` different meanings |
| `tool_length_wired` | the HAL: whether `motion.tooloffset.z` drives the kinematics' tool offset pin |

## Haas NGC

| Argument | Read it in |
| --- | --- |
| `plane_function` | `"G254"` for tables, `"G268"` for a head or a control that has it |
| `b_offset_is_zero` | the work offset used with `G254`: its B value must be 0 |
| `cylinder` | `sense` and `zero_deg`: which way a positive `G107` word turns the axis. The manual does not say: try it on the machine |

## FANUC

| Argument | Parameter |
| --- | --- |
| `control` | `"30i-B"` or `"0i-F"` |
| `linear_rapids` | LRP, 1401#1 |
| `roll_over` | ROA, 1008#0, for each rotary axis, with RAB (1008#1) and RAA (1007#3) at 0 |
| `rotary_feed_as_distance` | RFD, 1408#0 |
| `tool_centre["posture_control"]` | whether the posture control option is fitted |
| `tool_centre["deviation_mm"]` | 19752, with CRS (19746#6) at 1. At 0 the manual bounds nothing and the mode is refused |
| `tool_centre["wkp"]`, `["inz"]`, `["trc"]`, `["adx"]` | 19696#5, 19754#5, 11260#7, 11268#0 (which must be 0) |
| `tool_centre["tit"]` | 19605#7, for a rotary axis in the head with `G93`: it must be 0 |
| `tool_centre["high_speed_smooth"]` | whether that option is fitted |
| `plane["cfw"]` | 11221#4 |
| `cylinder["distance_words"]` | DTO, 3454#2 |
| `polar` | `x` and `second`, each `"radius"` or `"diameter"` inside `G12.1`, and `sense`. FANUC's manuals disagree: try it on the machine |

## SINUMERIK

| Argument | Machine data |
| --- | --- |
| `control` | `"840D"`, `"ONE"` or `"828D"` |
| `swivel` | `record`: the `CYCLE800` data record (`""` when there is one). `reference`: the rotary axis its direction refers to |
| `orientation["law"]` | `"great_circle"` or `"joints"`. An 828D has only `"joints"` |
| `orientation["md21104"]`, `["md21180"]` | MD21104; MD21180, which must be 0 |
| `orientation["pole_limit_deg"]` | `$MC_TRAFO5_POLE_LIMIT` |
| `orientation["oriaxesfr"]` | whether the software has `ORIAXESFR` |
| `cylinder` | `sense` (MD24810) and `zero_deg` (MD24800) |
| `face` | `sense` (MD24910) and `zero_deg` (MD24900) |

## Centroid CNC12

| Argument | Parameter |
| --- | --- |
| `inverse_time` | `"minutes"`, or `"seconds"` with bit 3 of parameter 56 set |
| `smoothing_off` | parameter 220 is not 1 |
| `short_move_merging_off` | parameter 86 is 0 |
| `twcs_off` | the work offset used says `TWCS=No` |
| `words_turn_with_table` | for `G43.4` with a rotary table: whether X Y Z turn with it. The manual does not say: try it on the machine |

Bevel heads (LinuxCNC, EDGE Connect, SINUMERIK) are declared as in
[Bevel heads](posts.md#bevel-heads).

## What no manual says

The manuals read are silent on these, and only the machine can show them:

- how the tool's axis moves between the ends of a block under Haas `G234` and
  Centroid `G43.4`;
- whether X inside FANUC `G12.1` is a radius or a diameter on 30i and 0i-F;
- arcs in `TRACYL` (camlib writes lines there);
- what Haas `G253` moves, and where Centroid's tilted work coordinate system has its
  origin (camlib writes neither).

The control's own list of settings that change what these words do, asked for by a
post or not, is in [Multi-axis controllers, 8](multi-axis-controllers.md#8-what-a-dialect-must-declare).

## What cannot be posted

| Case | Why |
| --- | --- |
| Cutter radius compensation (`G41`/`G42`) in a block where a rotary joint moves | The manuals read define it in a plane with the tool along that plane's normal. None defines it for a turning tool axis. Refused. Inside a setup held at an angle on a table it works as usual |
| A canned cycle with rotary motion, or in a plane that is not a principal plane of the mode in force | LinuxCNC forbids the first; the second has no word. Written as its moves instead |
| An arc or helix not in a principal plane of the mode in force | Written as checked lines |
| A `G93` block shorter than the largest `F` allows, that cannot join a neighbour | Written with the largest `F`, so it runs slower than planned |
| `G254` on a work offset with a B value, or rotary motion while it is active | The manual rules it out. Refused |
| A tilted head on a control with neither a plane nor a tool centre point mode | A length offset along machine Z is wrong for a tilted spindle. Refused, unless `length_in_program=True` puts the tool's length in the program |
| A word whose meaning was not read in its control's manual | An unread word is a guess |
