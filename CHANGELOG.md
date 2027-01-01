# Changelog

Releases of `cam-engine` (the `camlib` Python package and its Rust engine).
Each GitHub release lists the pull requests merged since the one before; this
file says what a release means for someone using the library.

Versions follow [semantic versioning](https://semver.org). Before 1.0 a minor
version (0.x) may change the Python API, the report fields or the toolpaths an
operation plans; a patch version (0.x.y) does not change the API.

## Unreleased

- A tool is what its caller says, all of it. `shank_diameter` and `center_cutting` are asked of every end mill, the angle of
  every drill and chamfer mill, a boring bar's insert, and a torch's or laser head's nozzle and body: camlib used to fill in a
  shank as wide as the cutter, an end that cuts at its centre, a 118 degree point, and a body of its own. A ball end mill and a
  drill still cut at their centre unless told otherwise.
- A five-axis operation on a setup whose `RotaryMachine` has a `crash_model` leans its tool only where the machine's bodies are
  clear of each other, or says which two would meet. It took a check of the finished program to find that out.
- The LNC X7 post runs in Rust (`"name": "lnc_x7"`), one pass, byte for byte the Python post's program. In both: the tool list's
  `ZMIN` counts an arc in XZ or YZ down to its lowest point, an operation has its name where it changes on one tool and where all
  its moves are in a canned cycle, any number of tools is listed (it was 20), and the decoder refuses a rapid that moves X/Y and Z
  together. `X7Machine.to_dict()` holds the controller's own fields under `controller`.
- A five-axis pass along the sharp edge between two finished faces keeps to one side of it. It took whichever face was nearer at
  every point, so the tool rolled over the edge and back all the way along: right in place, but minutes of needless motion.
- A torch's or laser head's body starts where its nozzle ends. It was checked a quarter of the nozzle lower.
- The machine check goes on past a full list of findings: what it has already is counted (`unlisted` in its report), and the first
  of anything else is still listed. One collision met on a thousand moves used to end the check and hide what came after it.
- `camlib.cadquery.SolidSurface(solid)` meshes a CAD solid once for all the operations that cut faces of it: `mesh` is its whole
  surface, `split(faces)` the faces and the rest. `export_face_surfaces` meshes the solid again at every call.
- `Frame.motion()` is the move a committed frame holds (`read_chunk`, `iter_chunks`, an update's `frame`), read without a stock.
- For applications that change or move a compiled job (#884): `CompiledSetup.with_config(config)` keeps the setup's place on the
  job's stock and its rotary joints, `CompiledSetup.to_dict()` and `from_dict()` take it whole to another process,
  `Job.rotary_places()` is the angles before anything is compiled, `Job.check_ids()` the ids of a job with empty setups,
  `RecordedRun.verification_config` the checks a run was given, and `camlib.jobs.dumps` and `loads` write and read JSON with
  large meshes as they are written. `PostProcessor.write_block` (it was `_call`) is the one call every block of a program comes
  from; a post that still defines `_call` is refused.
- With `LoweringOptions(native_arcs=True)` a full turn on a control limited to less is written as several arcs (#886), and an arc,
  helix or circle without exact words as one block is written in the fewest and longest arcs that have them (#888, #890) where it
  used to become lines. Programs get shorter, in inches above all; every block is checked as before.
- `define_x7_machine(helices=True)`: an LNC X7 whose control is seen to run helical G02/G03 in G17 gets them, at most half a turn a
  block (#886).

## 0.1.0

The first published release.

- A headless CAM engine for three-axis milling, turning and plasma/laser
  cutting, driven from Python: jobs, setups, tools, machines and
  postprocessors are plain objects.
- Every move is streamed with the stock it removes; runs can be played back,
  cancelled, saved and regenerated from a cache.
- Programs are checked before export: moves against stock, fixtures and
  machine limits, stock against the target part, and each posted program
  decoded again and compared with the plan. A program with findings that
  were not accepted is refused.
- Postprocessors for LinuxCNC, GRBL, FANUC, Haas, Siemens 808D, Centroid,
  LNC, Carvera, QtPlasmaC and WinCNC plasma (see `docs/posts.md`). None has
  been proven on a real machine yet: see the safety note in the README.
- Wheels for Linux x86_64 and aarch64 (manylinux_2_28) and Windows x64, for
  CPython 3.12 and later. Other platforms install from the source
  distribution and need a Rust toolchain.
