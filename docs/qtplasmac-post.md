# LinuxCNC QtPlasmaC post

[`examples/qtplasmac_post.py`](../examples/qtplasmac_post.py) writes
`ThermalCut` and `ThermalMark` programs for LinuxCNC 2.9 QtPlasmaC and reads its own output back
for checking. Reference: the LinuxCNC 2.9 QtPlasmaC documentation (G-code
conventions, THC codes, G-code filter).

```python
import math
import qtplasmac_post as q

torch = camlib.Torch("torch", kerf_width=1.5, nozzle_diameter=6, nozzle_length=20,
                     body_diameter=30, body_length=150)  # your torch's drawing
setting = ToolSetting.for_tool(torch, number=1, length_register=1, position_after_mm=start)
# camlib assumes nothing about the machine: declare it.
declared = dict(
    output_units="mm",
    decimals=3,
    max_feed_mm_min=15000,
    max_spindle_rpm=1,
    planes=("xy",),
    arcs=True,
    helices=False,
    max_sweep_rad=math.tau,
    max_tool_number=1,
    max_length_register=1,
    tool_changes=True,
    rapid_mm_min=15000,
)
machine = q.define_machine("Plasma table", setting, blend_mm=0.005, **declared)
program = job.post_nc("sheet", machine=machine, post=q.QtPlasmaCPost, decoder=q.QtPlasmaCDecoder,
                      lowering=camlib.LoweringOptions(native_arcs=True))
```

| Item | Output | Premise |
| --- | --- | --- |
| Preamble | `G21 G90 G17 G94 G40 G49 G80 G92.1`, `G64 P<blend_mm>`, `M52 P1` | The documentation requires `M52 P1` (paused motion). `G64 P` is written explicitly (the loader would insert `G64 P0.1`); `blend_mm` must be at most half the machine tolerance |
| Torch | `T0 M6`, then `G43 H0` on a torch-only table or `G49` on a table with a scribe | QtPlasmaC tool 0 is the torch. Its camlib entry is number 1, register 1. |
| Torch on / off | `M3 $0 S1` / `M5 $0` | |
| Height control | `M62 P2` off, `M63 P2` on (synchronized with motion) | `ThermalCut(height_control=True)`: on over each loop, off over leads, small holes and the slowed stretches of a `CornerSlowdown` |
| Z | One Z (the cut height) | QtPlasmaC removes Z motion and handles probing, pierce height, pierce delay and cut height from the material file: plan with `height_mode="fixed"`, `pierce_delay_s=0` |
| Feeds | `F` words | QtPlasmaC warns when they differ from the material's cut feed rate |

## Marking

QtPlasmaC documents no marking command for the torch. It documents materials
(the material file: cut amps, and a cut mode `3 = Gouge/Mark`, both acted on
with PowerMax communications) and automatic material changes: `M190 P<n>`,
then `M66 P3 L3 Q<seconds>` to wait for the change, then the feed and
`M3 $0 S1`, "in the order shown". So a `ThermalMark` is posted only on a
machine whose owner declares the two materials of its own material file:

```python
machine = q.define_machine("Plasma table", setting, blend_mm=0.005,
                           mark_material=7, cut_material=3, material_wait_s=2, **declared)
```

| Item | Output | Premise |
| --- | --- | --- |
| Before the first mark | `M190 P<mark_material>`, `M66 P3 L3 Q<material_wait_s>`, `M3 $0 S1` | The marking material holds this machine's marking current, cut mode, heights and feed; camlib only selects it |
| Before the first cut after marks, and before the first cut of any program | `M190 P<cut_material>`, `M66 P3 L3 Q<material_wait_s>`, `M3 $0 S1` | A material is selected once and stays until the other is needed |
| Feed | `F` on the first fed move after the change | QtPlasmaC warns when it differs from the material's cut feed rate |

Plan the mark with `power_percent=100` (the torch fires at the material's
current; the post refuses another value) and `height_mode="fixed"`. The
decoder reads the selected material from the `M190`/`M66` blocks alone
(only the two declared numbers, only with the torch off, each `M190` followed
by its `M66`): a torch-on under the marking material decodes as a marking
beam, under the cutting material as a cutting beam, and before any selection
is refused. A machine that declares no materials writes cut programs exactly
as before, and refuses a mark. Whether the mark is light enough is a property
of the material entry, not of the program: prove it on scrap.

### Mechanical scribe

Declare the measured displacement from the torch centre to the scribe tip in
work XY, with the carriage stationary. QtPlasmaC calibrates tool 1 by
moving the carriage until the scribe is over a mark made by the torch.
That jog is the negative of camlib's physical tip displacement. For example,
a scribe mounted 20 mm to the right of the torch has camlib offset
`(20, 0)` and needs a 20 mm jog to the left. Use QtPlasmaC's Set Offsets
procedure for its tool table. [QtPlasmaC calibration implementation](https://github.com/LinuxCNC/linuxcnc/blob/2.9/lib/python/qtvcp/lib/qtplasmac/set_offsets.py).

The setup initial position is the position of the first tool used in the program.
The torch and scribe share the controller's Z reference.

```python
declared = dict(declared, max_tool_number=2, max_length_register=2)
offset = (scribe_dx_mm, scribe_dy_mm)
change = ToolChangeInPlace(xy_offsets_mm={torch.id: (0, 0), scribe.id: offset})
machine = q.define_machine("Plasma table", torch_setting, scribe=scribe_setting,
                           scribe_offset_mm=offset, **declared)
```

Use the measured marking width and tool envelope, camlib tool/register 2 for
the scribe and 1 for the torch. Give the marking operation
`scribe_offset_mm=offset`, `height_mode="fixed"` and `power_percent=100`.
The controller deploys and retracts the scribe. The planner checks the full
mark width inside its part. The posted program selects the scribe with
`T1 M6` and `G43 H1`, marks with `M3 $1 S1` and retracts with `M5 $1`.
Returning to the torch selects `T0 M6` and cancels the scribe offset with
`G49` before any torch motion. The torch is the zero-offset reference. Naming
the scribe register and cancelling it explicitly avoids depending on how the
controller resolves register zero after unloading the scribe.
[LinuxCNC G43 and G49](https://linuxcnc.org/docs/2.9/html/gcode/g-code.html#gcode:g43).

The decoder
checks the spindle selector and tool change against the plan.
[LinuxCNC QtPlasmaC manual, Multiple Tools and Scribe](https://linuxcnc.org/docs/html/plasma/qtplasmac.html#_scribe).

## Not written

Spotting (`M3 $2 S1`), velocity percentages (`M67`), hole sensing and QtPlasmaC's own overcut
(camlib plans small-hole feeds and overburn itself), cutter compensation
`G41.1`/`G42.1` (QtPlasmaC disables THC and overcut with it), and material
selection other than for marking as above. Verify on the machine before
cutting.
