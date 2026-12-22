"""docs/multi-axis-guide.md is a script: its blocks run in order, its machine turns the way the guide says, and every
job in it is planned and cut with nothing found."""

from dataclasses import replace
import math
import os
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest import mock

import camlib
from camlib.motion import Motion
from camlib.post import post_setups

ROOT = Path(__file__).resolve().parents[2]


def turned(axis, degrees, v):
    """``v`` turned about one of the machine's own axes by the right-hand rule."""
    k = next(i for i, a in enumerate(axis) if a)
    angle = math.radians(degrees) * axis[k]
    i, j = (k + 1) % 3, (k + 2) % 3
    out = list(v)
    out[i] = v[i] * math.cos(angle) - v[j] * math.sin(angle)
    out[j] = v[i] * math.sin(angle) + v[j] * math.cos(angle)
    return out


class GuideTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        text = (ROOT / "docs/multi-axis-guide.md").read_text(encoding="utf-8")
        cls.text, cls.guide = text, {}
        with mock.patch.object(sys, "path", [str(ROOT / "examples"), *sys.path]):
            for block in re.findall(r"^```python\n(.*?)^```$", text, re.M | re.S):
                exec(compile(block, "multi-axis-guide.md", "exec"), cls.guide)

    def test_the_table_of_signs_is_the_right_hand_rule(self):
        toward = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0)}
        rows = re.findall(r'^\| `"(work|head)"`, `\((.*?)\)` \| (.*?) \|$', self.text, re.M)
        self.assertEqual(len(rows), 8)
        for side, axis, said in rows:
            axis = tuple(int(v) for v in axis.split(","))
            with self.subTest(side=side, axis=axis):
                if side == "head":
                    # The tip hangs below the joint, the spindle's upper end stands above it.
                    tip, upper = re.search(r"tip swings toward (..), .*upper end toward (..)", said).groups()
                    for name, z in ((tip, -1), (upper, 1)):
                        swung = turned(axis, 10, (0, 0, z))
                        self.assertGreater(sum(a * b for a, b in zip(swung, toward[name])), 0.1)
                elif axis[2]:
                    # Clockwise seen from above, +X goes toward -Y.
                    self.assertEqual(turned(axis, 10, (1, 0, 0))[1] < 0, " clockwise" in said)
                else:
                    edge = toward[re.search(r"toward (..) rises", said).group(1)]
                    self.assertGreater(turned(axis, 10, edge)[2], 0.1)

    def test_every_job_is_cut_with_nothing_found(self):
        for name in ("bar", "flat", "shaft", "swarf", "dome"):
            with self.subTest(name):
                job = self.guide[name]
                with job.regenerate(executable=os.environ.get("CAMLIB_TEST_ENGINE")) as run:
                    for _ in run:
                        pass
                self.assertEqual(run.status, "clear", {k: r.findings for k, r in run.results.items()})
                if name == "bar":
                    # Each pocket: 20 by 12, its corners rounded by the 3 mm cutter, 3 deep.
                    cut = 4 * 3 * (20 * 12 - (4 - math.pi) * 9)
                    left = run.results["side3"].state.volume()
                    self.assertLessEqual(left["remaining_lower_mm3"], 12000 - cut + 1e-6)
                    self.assertGreaterEqual(left["remaining_upper_mm3"], 12000 - cut - 1e-6)
                elif name == "flat":
                    # A wedge 20 long: half a square corner, 3 high on a flat 6 wide.
                    cut = 20 * 3 * 6 / 2
                    left = run.results["flat"].state.volume()
                    self.assertLessEqual(left["remaining_lower_mm3"], 16000 - cut + 1e-6)
                    self.assertGreaterEqual(left["remaining_upper_mm3"], 16000 - cut - 1e-6)

    def test_the_program_is_written(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "bar.ngc"
            program = self.guide["write"](self.guide["bar"], path)
            text = path.read_text(encoding="ascii")
        self.assertIsInstance(program, camlib.PostedProgram)
        self.assertEqual(program.findings, ())
        angles = [float(a) for a in re.findall(r"\bA(-?[\d.]+)", text)]
        self.assertEqual(list(dict.fromkeys(a for a in angles if a)), [90, 180, 270])

    def test_work_round_the_bar_is_left_at_rapid_in_the_program_too(self):
        # Rapids run 25 mm from the bar's axis, and its corners are 17 out. So with rapid_retracts no way out is fed
        # as far as that, and without it every one is.
        engine = os.environ.get("CAMLIB_TEST_ENGINE")
        fed = {}
        for rapid in (False, True):
            job = self.guide["shaft"]
            job = replace(job, setups=tuple(replace(s, rapid_retracts=rapid) for s in job.setups))
            posted = post_setups(job.programs(executable=engine), self.guide["linuxcnc"](job))
            read = [e for e in posted.setups[0]["events"] if isinstance(e, Motion) and e.kind != "rapid"]
            radii = [[math.hypot(*tip[1:]) for tip in (e.curve.start, e.curve.end)] for e in read]
            fed[rapid] = sum(start < 24 and end > 24.9 for start, end in radii)
        # Out of the roughing's four levels, the finishing and the slot's two levels at the least.
        self.assertGreaterEqual(fed[False], 7)
        self.assertEqual(fed[True], 0)
        # Its moves as they are read back are clear of the same stock.
        with TemporaryDirectory() as directory:
            program = self.guide["write"](self.guide["shaft"], Path(directory) / "shaft.ngc")
        self.assertEqual(program.findings, ())


if __name__ == "__main__":
    unittest.main()
