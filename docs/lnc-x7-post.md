# LNC milling post, shop layout (SYIL X7)

`examples/lnc_x7_post.py` builds on the [LNC milling reference](lnc-mill-post.md)
(`examples/lnc_mill_post.py`) and writes programs in the layout of programs that
run on a SYIL X7 with an LNC M5800 control (M5800_STD_03.08.18.00.00_S1), the
machine of the #20 hardware runs. The same shop layout and independent decoder
also run natively in Rust as `controller.name = "lnc_x7"`
(`src/gcode/lnc_x7.rs` and `src/gcode/decode/lnc_x7.rs`; see
[Named controller posts](posts.md#named-controller-posts)). Page numbers are the printed pages of the
A-LNC Milling Machine Series Programming Manual V01.02.000. Everything the reference post checks is still checked: the posted program is decoded again
(`X7Decoder` in Python and the `lnc_x7` branch of `camlib::gcode::decode::Decoder` in
`src/gcode/decode/lnc_x7.rs` in Rust) and compared with the plan, move by move.

Hardware evidence on that machine (#20, #886): G81/G82 drilling, M29/G84 rigid
tapping and an island lap posted by the reference post passed in material; a
program from this post ran in the air with the work offset raised (a G81 hole,
a chip-breaking pecked hole written as moves and two rigid taps); and a 65-line
air-cut program (`G61`, incremental `I`/`J`, 0.000 mm radius mismatch) ran 27
`G17` helical blocks of up to 180° — CCW `G03` and CW `G02` descending helices
with modal continuation, transitions to planar circle halves, quarter-turn and
3-4-5 oblique `I`/`J` helices, tight `R=1.588 mm` bore helices, and steep
descending and ascending helices — with simultaneous X/Y/Z motion and zero
alarms. `G18` and `G19` helices were not tested on the machine.

## What it writes

```
%
O1001
(T8 D=3.962 CR=0. TAPER=118DEG - ZMIN=-3. - DRILL)
(T12 D=3.962 CR=0. - ZMIN=0.8 - TAP)
G90 G94 G17 G49 G40 G80
G21
G61
M05
M09
G54
G53 G00 Z0.
(DRILL-G81)
T8 M06 (DRILL3.962)
S3000 M03
G00 X-7. Y0.
G00 G43 Z26.7 H8
G04 P3000
M08
G00 Z16.7
G98
G81 X-7. Y0. Z-3. R16.7 F225.
G80
...
G53 G00 Z0.
G49
G28 G91 X0. Y0.
G90
M30
%
```

| Block | Pages | Why |
| --- | --- | --- |
| `%`, `O1001` | 171 | Program number; the tool list follows as comments, with each tool's lowest Z (an arc in XZ or YZ counts down to its lowest point) |
| `G90 G94 G17 G49 G40 G80`, `G21` | 1–3, 18 | Startup modes in one block. No `G52`: no G52 local system survives a reset (p.48), so it is a fixed startup mode of this dialect |
| `G61` | 53 | Exact stop, as the reference post writes it. Under the default G64 the control rounds corners by an amount the manual does not give, and camlib checks every move as ending at its programmed point |
| `G53 G00 Z0.` then `G49` | 50, 38 | Spindle to machine Z0 before each tool change and at the end. G53 also cancels the length offset; `G49` states it |
| `M01` | 3 | Optional stop before every tool change after the first: the machine declares `optional_stop_enabled=True` |
| `T M06 (name)` | | Tool change in one block, the tool's name as a comment |
| `S M03` at the top | | The spindle starts before the tool leaves machine Z0 |
| `G00 X Y`, `G00 G43 Z H` | 5, 38 | Over the operation's start at machine Z0, then down to the approach height with the length offset. The tool table pose states the tip there; the control applies its measured length (H), so the program needs neither exact tool lengths nor where G54 is |
| `G04 P3000` | 9 | 3 s for the spindle to reach speed (P is whole milliseconds) |
| `G00/G01/G02/G03` | 5, 7 | Motion code, X/Y/Z and F are left out when already in effect, so a vertical move carries only Z |
| `G28 G91 X0. Y0.`, `G90` | 20 | X/Y to the machine reference with no midpoint, after Z is at machine Z0 |

## Premises you declare

- `helices=True` (optional, default `False`). The manual's circular section
  (p.7) documents planar arcs only, so `define_x7_machine` leaves `helices=False`
  by default and lowers helices to checked lines. Declare `helices=True` only
  for a control observed to execute `G17` (`XY`) helical `G02`/`G03 X Y Z I J`
  blocks of at most 180° (`max_sweep_rad <= pi`), as verified on the SYIL X7 /
  LNC M5800 (`M5800_STD_03.08.18.00.00_S1`). `G18` (`XZ`) and `G19` (`YZ`)
  helices remain unverified and are lowered to checked lines under
  `LoweringOptions(native_arcs=True)` (and refused by both post and decoder if
  emitted directly).
- `linear_xy_rapids=True`. Page 5 says only that G00 runs each axis at its own
  rate (parameters 60286–60317). This post writes level X/Y rapids as `G00 X Y`,
  which camlib checks as a straight line, so declare it only for a control whose
  G00 moves X and Y together in a straight line, as observed on the machine.
  Rapids that would move X/Y and Z together are refused, by the post and again
  by the decoder, so every other G00 is straight up/down. Otherwise use
  `lnc_mill_post.py`, which writes traverses as G01.
- The tool table pose (`position_after_mm`) of each tool is where the tip is
  after the `G43` block: over the start of the tool's first operation, at the
  approach height. Everything above it (the X/Y move at machine Z0 and the
  descent) is outside camlib's checks, as with the reference post's table
  poses: declare an approach height above every fixture and clamp.
- `M01` needs `optional_stop_enabled=True`; the rest is as for
  `lnc_mill_post.define_machine` (`m_codes`, parameter 50048, rigid tapping).

## Posting

In Python, `post_x7(job, setup, machine=..., path=..., accept=...)` posts
twice: the first pass goes to a private temporary file and finds each tool's
lowest Z, the operation each tool change starts and each tool's spindle start;
only the second, final program is written to `path`. `accept` is passed to
`Job.post_nc` unchanged and has no default: name the findings you accept.

In Rust, `camlib.post.post_job(post_job_input(..., machine=machine, lowering=LoweringOptions(native_arcs=True), accept=...))`
(or `camlib::post_job::run` / `camlib::gcode::post_program` / `cam-post`)
dispatches `"name": "lnc_x7"` from `X7Machine.to_dict()`. Rust pre-scans the
event stream once before `Engine::begin` to compute each tool's lowest Z,
operation name and early spindle start (`Engine::begin` alone has no events yet
and refuses an `lnc_x7` machine), then runs a single checked posting pass
that emits byte-for-byte the same program as `post_x7`. Calling Python
`Job.post_nc` directly on an `X7Machine` requires matching `post=X7Post` and
`decoder=X7Decoder` (`controller_name = 'lnc_x7'`); omitted or mismatched
classes are refused before emitting any blocks.

## Comments

Cutter display names (on `T M06 (...)`), operation names (before each tool
change and when the operation changes without a tool change) and the tool list
at the top are formatted as single-line ASCII uppercase `(...)` comments
without changing the underlying tool or operation identifiers or any executable
words:

- Embedded parentheses `(` and `)` are encoded deterministically as `[` and `]`
  so a name cannot end a comment early or create a nested comment.
- Common workshop symbols (`×` → `X`, `°` → `DEG`, `±` → `+/-`, `⌀` → `D`,
  en/em/minus dashes, smart quotes and Unicode fractions — with a space
  inserted next to adjacent digits so `1½"` becomes `1 1/2"`) and Latin accents
  (e.g. `Fräser` → `FRASER`) are folded to ASCII uppercase.
- Control characters and line breaks, remaining non-ASCII characters that have
  no ASCII equivalent, and comments that would push a block past the 1024-byte
  LNC physical block limit are refused, naming the offending tool number or
  operation field (cutter names are checked in `on_begin` before any tool
  change).
- `X7Decoder` stays strict: nested or unmatched parentheses, comment breakouts
  and malformed external blocks are still refused.

## Decoding

The decoder accepts the blocks at machine Z0 (`G53 G00 Z0.`, the X/Y move, `G28`)
only there, with the spindle and coolant stopped where the reference requires
it, and checks the X/Y move ends at the new tool's table pose. Any other
`G00 X Y` is an ordinary rapid for the motion decoder. The blocks this decoder reads itself get the reference decoder's word checks
(decimal points and at most 0.001 mm on dimensional words, whole milliseconds
on P), and only one spindle start may wait at the top.

camlib applies the tool change, M6 and the length offset as one event before
the spindle event. So the decoder applies the `S M03` written at the top (with
the machine's declared spindle codes) at the wait that must directly follow
the `G43` block, written as exactly `G04 P3000`. Once the spindle starts at
machine Z0, the next three executable blocks must be the X/Y rapid over the
declared tool position, the G43 descent to the approach height, and that wait.
An intervening retract, optional stop, or premature wait refuses export. An
in-place spindle start or speed change (such as between consecutive same-tool
operations) must likewise be immediately followed by `G04 P3000`; omitting or
shortening that wait, or placing a `G04 P3000` without a preceding spindle
start or speed change, is refused.

## Pecking

Parameter 160030 (G73 retract) and 160031 (G83 re-entry) read 0 on the X7, and
the manual does not say what 0 does, so no return amount is declared and
pecked holes are written as moves (`Drilling(peck_mm=...)` without
`canned_cycle`): every peck and back-up appears in the program and is checked.

## Not covered

- One `M29` for a row of tapped holes: each hole is still `M29 S`, `G84`,
  `M28`, `G80`, as the reference post writes it.
- A dwell (`G04`) inside an operation: the reference dialect declares no dwell.
- Cutter compensation was not run with this post.
