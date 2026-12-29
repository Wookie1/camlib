# camlib documentation

Start with the row that is you.

| You are | Start here |
| --- | --- |
| Deciding whether to use camlib | the [project page](../README.md), then [Capabilities and limits](library-capabilities.md) |
| Writing your first job | [Getting started](getting-started.md) |
| Looking up an operation | [Operations](operations.md): every one, a line each |
| Posting to a controller | [Postprocessors](posts.md): every controller, and how to write a post |
| Using rotary axes | [Multi-axis guide](multi-axis-guide.md) |
| Turning on a lathe | [Turning](operations/turning.md), or [Mill-turn](mill-turn.md) with live tools |
| Cutting sheet | [Plasma and laser cutting](operations/sheet-cutting.md) and [Nesting](nesting.md) |
| Embedding camlib in an application | [Python API map](python.md) and [Saving and reopening runs](persistence.md) |
| Changing camlib | [AGENTS.md](../AGENTS.md), then [Architecture](ARCHITECTURE.md) |

No post has been proven on a real machine. Read
[what a passing post proves](posts.md#what-a-passing-post-does-and-does-not-prove)
and [what the machine check covers](machine.md#limits-and-external-premises) before you
run a program.

## Using camlib

**Jobs**

- [Getting started](getting-started.md): the first job, to checked G-code.
- [Multi-axis guide](multi-axis-guide.md): declare a machine with rotary axes, check its
  signs, and run a job of each kind.
- [Geometry from CAD](cad-input.md): regions, meshes and profiles from CadQuery solids.
- [Python API map](python.md): what each module holds, runs and planning progress, work
  budgets, the travel rule.
- [Saving and reopening runs](persistence.md).

**Operations**

- [Operations](operations.md): the index, with the pages by family.
- [Mill-turn](mill-turn.md): live tools and a C axis on a lathe.
- [Indexable geometry](indexable-geometry.md): face mills and high-feed mills with inserts.
- [Insert ranges](insert-ranges.md): what a turned part can come out as with any insert of
  a stated range.
- [Nesting](nesting.md): parts on a sheet or a remnant, and DXF.

**Checking**

- [Capabilities and limits](library-capabilities.md): what camlib does not do, its
  tolerances and size limits.
- [Declared machine crash checking](machine.md): what a machine model holds, what is
  checked with it, and the program's second run.
- [Post validation](post-validation.md): a fixed job for trying a post on a control.

**Planning help** (optional)

- [Checked recipe planning](planning.md): compare tools and cutting data with the same checks.
- [Bounded preparation](preparation.md): reach queries and a declared blank.
- [Spot and pilot preparation](drilling-preparation.md) and
  [declared drilling recommendations](drilling-cutting-data.md).

## Controllers

[Postprocessors](posts.md) has what they share: the `Machine`, the dialect, arcs, probing,
beams, rotary axes, bevel heads. Setup notes, one page each:

| Controller | Pages |
| --- | --- |
| LinuxCNC | [rotary axes](linuxcnc-rotary-post.md), [QtPlasmaC](qtplasmac-post.md); milling and turning are the [default post](posts.md#controller-examples) |
| Haas NGC | [mill](haas-ngc-post.md), [rotary axes](haas-rotary-post.md), [lathe](haas-lathe-post.md) |
| FANUC | [0i-MB mill](fanuc-0imb-post.md), [rotary axes](fanuc-rotary-post.md), [lathe](fanuc-lathe-post.md) |
| SINUMERIK | [828D, 840D sl, ONE mill](siemens828d-post.md), [rotary axes](siemens-rotary-post.md), [808D native](siemens808d-post.md), [808D ISO](siemens808d-iso-post.md) |
| Centroid CNC12 | [mill](centroid-post.md), [rotary axes](centroid-rotary-post.md), [lathe](centroid-lathe-post.md), [plasma](centroid-plasma-post.md) |
| LNC | [LNC-M8000 mill](lnc-mill-post.md), [M5800 on a SYIL X7](lnc-x7-post.md) |
| Makera Carvera | [mill](carvera-post.md) |
| WinCNC | [plasma](wincnc-plasma-post.md) |
| GRBL, Hypertherm EDGE Connect, bevel lasers | [Postprocessors](posts.md#controller-examples), [bevel heads](posts.md#bevel-heads) |

What to read off a machine with rotary axes before you declare it:
[Rotary control settings](rotary-control-settings.md).

## Working on camlib

- [Architecture](ARCHITECTURE.md): how a run flows, the stock models, the traps, a glossary.
- [Decisions](DECISIONS.md): why it is built this way.
- [Contributing toolpaths](CONTRIBUTING-TOOLPATHS.md): the checklist for a new operation.
- [Benchmarks](benchmarks.md) and [tri-dexel benchmarks](benchmarks-dexel.md).
- [Windows setup](windows.md) and [releasing](release.md).

Design notes, not needed to use camlib:

- [Multi-axis machining](multi-axis.md): the mathematics, with every proof, and the plan it
  was built from.
- [Multi-axis controllers](multi-axis-controllers.md): what each control's rotary words mean,
  quoted from its manuals.
