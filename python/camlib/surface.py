"""Authoritative faceted target, with a separate asserted smooth-target error."""

from dataclasses import dataclass
import itertools
import math

from ._resources import bounded_tuple


@dataclass(frozen=True)
class SurfaceMesh:
    """Triangle target with a finite asserted error in the inclusive range 0–0.1 mm."""

    triangles: object
    surface_error_mm: float = 0
    source: object = None

    def __post_init__(self):
        if not math.isfinite(self.surface_error_mm) or not 0 <= self.surface_error_mm <= 0.1:
            raise ValueError(
                f"surface_error_mm {self.surface_error_mm} must be finite and in 0..=0.1 mm; "
                "supply a mesh within that error limit"
            )
        # Any finite iterable; refused before it outgrows memory (~512 B/triangle).
        triangles = bounded_tuple(self.triangles, 512, "surface mesh triangles")
        if not triangles:
            raise ValueError("surface needs at least one triangle")
        frozen = []
        for triangle in triangles:
            if (
                type(triangle) is tuple
                and len(triangle) == 3
                and all(type(p) is tuple and len(p) == 3 for p in triangle)
            ):
                # Already frozen (as the CAD exporter makes them, its points
                # shared between facets): kept as it is, not copied (#556).
                frozen.append(triangle)
                continue
            points = tuple(itertools.islice(iter(triangle), 4))
            if len(points) != 3:
                raise ValueError("triangle needs exactly three points")
            points = tuple(tuple(itertools.islice(iter(p), 4)) for p in points)
            if any(len(p) != 3 for p in points):
                raise ValueError("surface point needs exactly three coordinates")
            frozen.append(points)
        object.__setattr__(self, "triangles", tuple(frozen))

    def to_dict(self):
        result = dict(version=1, units="mm", surface_error_mm=self.surface_error_mm, source=self.source)
        if len(self.triangles) < 1024:
            result["triangles"] = self.triangles
        else:
            # Indexed once per (immutable) mesh; shared read-only tuples.
            indexed = self.__dict__.get("_indexed")
            if indexed is None:
                import struct

                lookup = {}
                vertices = []
                indices = []
                for triangle in self.triangles:
                    row = []
                    for point in triangle:
                        key = struct.pack("<3d", *point)
                        if key not in lookup:
                            lookup[key] = len(vertices)
                            vertices.append(point)
                        row.append(lookup[key])
                    indices.append(tuple(row))
                indexed = (tuple(vertices), tuple(indices))
                object.__setattr__(self, "_indexed", indexed)
            result.update(vertices=indexed[0], indices=indexed[1])
        return result

    def transformed(self, frame):
        """Return a copy rigidly placed by ``frame`` (a right-handed orthonormal ``WorkFrame``).

        Rigid isometries preserve triangle distances and outward winding, so
        ``surface_error_mm`` carries over without re-tessellating the CAD solid.
        """
        from .motion import WorkFrame

        if not isinstance(frame, WorkFrame):
            raise TypeError("frame must be a camlib.motion.WorkFrame")
        o = tuple(float(v) for v in frame.origin_mm)
        x = tuple(float(v) for v in frame.x)
        y = tuple(float(v) for v in frame.y)
        z = tuple(float(v) for v in frame.z)
        if any(not math.isfinite(v) for vec in (o, x, y, z) for v in vec):
            raise ValueError("work frame must be finite")

        def dot(a, b):
            return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]

        cross = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0])
        if (
            any(abs(dot(v, v) - 1.0) > 1e-12 for v in (x, y, z))
            or abs(dot(x, y)) > 1e-12
            or math.dist(cross, z) > 1e-12
        ):
            raise ValueError("work frame axes must be orthonormal and right-handed")
        ox, oy, oz = o
        xx, xy, xz = x
        yx, yy, yz = y
        zx, zy, zz = z
        cache = {}
        out = []
        for tri in self.triangles:
            pts = []
            for p in tri:
                q = cache.get(p)
                if q is None:
                    px, py, pz = p
                    q = (
                        ox + px * xx + py * yx + pz * zx,
                        oy + px * xy + py * yy + pz * zy,
                        oz + px * xz + py * yz + pz * zz,
                    )
                    cache[p] = q
                pts.append(q)
            out.append((pts[0], pts[1], pts[2]))
        return SurfaceMesh(tuple(out), self.surface_error_mm, self.source)
