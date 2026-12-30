"""Meshes in what a job is compiled to stay as they are written, however often and by however many setups it is read."""

import copy
import json
import pickle
import unittest

from camlib._geometry import _Array, dumps, loads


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

            self.assertEqual(dumps(loads(text), separators=(",", ":")), json.dumps(value, separators=(",", ":")))
            self.assertEqual(json.loads(dumps(loads(text), sort_keys=True)), value)
            self.assertEqual(dumps(value, separators=separators), text)

    def test_a_mesh_is_its_text_until_it_is_looked_at_and_then_the_list_it_is(self):
        vertices, indices = grid(30)
        text = json.dumps({"part": {"vertices": vertices, "indices": indices}, "outline": {"vertices": vertices}})
        read = loads(text)
        mesh = read["part"]["vertices"]
        self.assertIs(type(mesh), _Array)
        self.assertIsInstance(mesh, list)
        # The list's own store stays empty: its numbers are the text's.
        self.assertEqual(list.__len__(mesh), 0)
        self.assertEqual((len(mesh), bool(mesh), mesh[3], mesh[-2:]), (900, True, vertices[3], vertices[-2:]))
        self.assertEqual((list(mesh), sorted(mesh), list(reversed(mesh))), (vertices, sorted(vertices), vertices[::-1]))
        self.assertTrue(mesh == vertices and vertices == mesh and vertices[5] in mesh and mesh != vertices[1:])
        self.assertEqual(
            (repr(mesh), json.dumps(mesh), str({"a": mesh})),
            (repr(vertices), json.dumps(vertices), str({"a": vertices})),
        )
        self.assertEqual(
            (tuple(mesh), [*mesh], mesh + [1], mesh.copy()), (tuple(vertices), vertices, vertices + [1], vertices)
        )
        self.assertEqual((mesh.index(vertices[4]), mesh.count(vertices[4])), (4, 1))
        self.assertEqual((copy.deepcopy(read), pickle.loads(pickle.dumps(read))), (json.loads(text), json.loads(text)))
        for change in (
            lambda: mesh.append(1),
            lambda: mesh.__setitem__(0, 1),
            lambda: mesh.sort(),
            lambda: mesh.clear(),
        ):
            self.assertRaises(TypeError, change)
        # An outline is worked with: it is an ordinary list, the reader's own.
        self.assertIs(type(read["outline"]["vertices"]), list)
        # The same numbers written with and without spaces are the same mesh.
        tight = loads(json.dumps(json.loads(text), separators=(",", ":")))
        self.assertEqual(tight["part"]["vertices"], mesh)
        self.assertEqual(tight["part"]["vertices"].written(), mesh.written())


if __name__ == "__main__":
    unittest.main()
