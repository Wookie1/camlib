"""Meshes in what a job is compiled to are read once, however often and by however many setups."""

import json
import unittest

from camlib._geometry import loads


def grid(n, lift=0.0):
    vertices = [[float(i), float(j), lift + i * j / 7] for i in range(n) for j in range(n)]
    indices = [[i * n + j, i * n + j + 1, (i + 1) * n + j] for i in range(n - 1) for j in range(n - 1)]
    return vertices, indices


class SharedReadingTest(unittest.TestCase):
    def test_it_reads_what_json_reads(self):
        vertices, indices = grid(30)
        triangles = [[vertices[i] for i in t] for t in indices]
        value = {
            "id": 'a "vertices": [[1, 2]] in words',
            "part": {"vertices": vertices, "indices": indices, "surface_error_mm": 0.01},
            "surface": {"triangles": triangles, "source": {"vertices": [[1, 2], [3, 4]], "indices": []}},
            "outline": {"vertices": [{"point": [1, 2]}] * 900},
            "empty": {"triangles": []},
        }
        for separators in (None, (",", ":")):
            text = json.dumps(value, separators=separators)
            self.assertEqual(loads(text), json.loads(text))
            self.assertEqual(loads(text.encode()), value)
            self.assertEqual(json.dumps(loads(text), separators=separators), text)

    def test_equal_meshes_are_one_and_others_are_not(self):
        (vertices, indices), (higher, _) = grid(30), grid(30, 1.0)
        one, two = (json.dumps({"id": k, "part": {"vertices": vertices, "indices": indices}}) for k in "ab")
        three = json.dumps({"part": {"vertices": higher, "indices": indices}})
        a, b, c = loads(one), loads(two), loads(three)
        self.assertIs(a["part"]["vertices"], b["part"]["vertices"])
        self.assertIs(a["part"]["indices"], c["part"]["indices"])
        self.assertIsNot(a["part"]["vertices"], c["part"]["vertices"])
        # What holds them is the reader's own.
        self.assertIsNot(a["part"], b["part"])
        a["part"]["source"] = 1
        self.assertNotIn("source", loads(one)["part"])


if __name__ == "__main__":
    unittest.main()
