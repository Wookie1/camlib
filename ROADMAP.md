# Roadmap

What is left, in order. [AGENTS.md](AGENTS.md) has the engineering and
contribution rules.

The planned features are built: milling on three to five axes, turning,
mill-turn, and plasma and laser cutting with bevels. What remains is to release
them. Two issues are open.

## 1. Release v0.1.0 ([#21](https://github.com/stevecad/camlib/issues/21))

The first release is everything on `main`: the Python `camlib` API, distributed
as `cam-engine`. It is not on PyPI yet.

1. **Qualify a candidate.** Select an exact commit on `main`. Check
   [capabilities and limits](docs/library-capabilities.md) and the setup premises.
   Pass required CI, engine verification, posted-program decoding and replay,
   interpreter tests, and benchmark expectations. Rehearse clean installation and
   the example export and refusal tests from the Linux x86_64 and aarch64 wheels,
   the Windows x64 wheel and the sdist, without publishing. Verify the
   publication configuration ([releasing](docs/release.md)).
2. **Publish.** Reconcile the changelog, capabilities and installation docs with
   the evidence. Then publish the commit the maintainer selects, and verify a clean
   installation of the public package.

A demonstrated correctness defect in the release scope blocks the release,
however it was found. No tolerance or check is weakened to meet a date.

## 2. Reports from real machines ([#20](https://github.com/stevecad/camlib/issues/20))

No post has been proven on a real machine. Reports are voluntary and can follow
the release. Record controller previews, air runs and measured cuts separately,
with the post, controller version and setup tested, and mark what was not covered
as untested. [Post validation](docs/post-validation.md) has a fixed job for it.

## Using this page

- Correctness defects come first. Respect claims, parked status and each issue's
  dependencies.
- Closed work is left out. Refresh this page in roadmap-only pull requests, never
  with toolpath work.
