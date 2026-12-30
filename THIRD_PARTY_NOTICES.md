# Third-party notices

camlib is released under the MIT license ([LICENSE](LICENSE)). It includes the
material below from other projects, under their own licences.

## Perfect Mondrian partition (data)

- **Source:** <https://github.com/skyho0526/perfect-mondrian-partition>,
  file `PerfectMondrian/Final.lean`, definition `exampleRects`, at commit
  `17e4caa35884f07043b6e4f767c47334f754e091`.
- **Licence:** Apache License, Version 2.0. A copy is in
  [licenses/Apache-2.0.txt](licenses/Apache-2.0.txt).
- **What is included:** the table of 42 rectangles (four whole numbers each),
  the side of the square and the common area, in
  `python/camlib/mondrian.py` (`RECTANGLES`, `SIDE`, `AREA`).
- **Changes:** the numbers are unchanged. They were rewritten from the source's
  syntax as Python tuples. No other part of the source (its proofs, text or
  build files) is included. Everything else in `python/camlib/mondrian.py`
  and its tests is camlib's own work under the MIT license.
- The source carries no `NOTICE` file and no copyright notice in the copied
  file.

## Unicode Character Database (data)

- **Source:** Unicode Character Database (UCD) 15.0.0 baseline
  (<https://www.unicode.org/Public/15.0.0/ucd/>; verified byte-identical
  across UCD 15.0.0–16.0.0 over the frozen LNC X7 comment repertoire and
  `Cc`/`Cf`/`Zl`/`Zp` control categories), extracted via Python's
  standard-library `unicodedata` module by `packaging/gen_lnc_x7_unicode.py`.
- **Licence:** Unicode License v3 (SPDX: `Unicode-3.0`). A copy is in
  [licenses/Unicode-3.0.txt](licenses/Unicode-3.0.txt).
- **What is included:** derived constant tables in
  `src/gcode/lnc_x7_unicode.rs` (`CONTROL_RANGES`, `REPERTOIRE_RANGES`,
  `EXTRA_DECOMPOSE`, `CCC_RANGES`, `NFC_COMPOSE`, `NFC_DECOMPOSE`,
  `SINGLE_FOLD`, `MULTI_FOLD`) for LNC X7 ASCII comment sanitization matching
  `examples/lnc_x7_post.py::_comment_text`.
- **Changes:** filtered to the frozen `COMMENT_REPERTOIRE` and packed into
  sorted Rust `const` arrays by `packaging/gen_lnc_x7_unicode.py`. Re-run
  `python packaging/gen_lnc_x7_unicode.py --check` to verify exact
  reproducibility. Everything else in `src/gcode/lnc_x7_unicode.rs` and
  `src/gcode/lnc_x7.rs` is camlib's own work under the MIT license.
