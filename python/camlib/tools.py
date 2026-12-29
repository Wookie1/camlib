"""Immutable Python tool definitions, validated/prepared by the Rust engine.

All profile heights are millimetres above the tool tip toward the spindle.
Feeds/speeds belong to the program, not this geometry definition.
"""

from dataclasses import dataclass, asdict, replace
from copy import deepcopy
import math


@dataclass(frozen=True)
class Neck:
    diameter_mm: float
    length_mm: float


@dataclass(frozen=True)
class Cutter:
    id: str
    name: str
    shape: tuple
    diameter_mm: float
    cutting_length_mm: float
    overall_length_mm: float
    shank_diameter_mm: float
    flutes: int
    center_cutting: bool
    material: str
    neck: Neck | None = None

    def __post_init__(self):
        # The kind and then the sizes by name, so that one cutter equals itself read back from a file or the engine.
        shape = sorted(self.shape, key=lambda field: (field[0] != "kind", field[0]))
        object.__setattr__(self, "shape", tuple(shape))

    def to_dict(self):
        result = asdict(self)
        result["shape"] = dict(result["shape"])
        return result

    @classmethod
    def from_dict(cls, data):
        data = deepcopy(dict(data))
        data["shape"] = tuple(data["shape"].items())
        if data.get("neck") is not None:
            data["neck"] = Neck(**data["neck"])
        return cls(**data)


def _cutter(
    id,
    shape,
    *,
    diameter,
    flute_length,
    overall_length,
    shank_diameter=None,
    flutes=3,
    center_cutting=None,
    material="carbide",
    name=None,
    neck=None,
):
    # What a wrong guess would let pass: a shank wider than the cutter that meets the work, a plunge on an end that does not cut there.
    unsaid = [w for w, v in (("shank_diameter", shank_diameter), ("center_cutting", center_cutting)) if v is None]
    if unsaid:
        raise TypeError(f"cutter {id!r}: state its {' and '.join(unsaid)}; camlib assumes nothing of a tool")
    return Cutter(
        id,
        name or id,
        tuple(shape.items()),
        diameter,
        flute_length,
        overall_length,
        shank_diameter,
        flutes,
        center_cutting,
        material,
        neck,
    )


def EndMill(id, **dimensions):
    return _cutter(id, {"kind": "flat"}, **dimensions)


def BallEndMill(id, **dimensions):
    """A ball end mill cuts at its centre, unless ``center_cutting=False`` says otherwise."""
    dimensions.setdefault("center_cutting", True)
    return _cutter(id, {"kind": "ball"}, **dimensions)


def BullEndMill(id, *, corner_radius, **dimensions):
    return _cutter(id, {"kind": "bull", "corner_radius_mm": corner_radius}, **dimensions)


def BarrelMill(id, *, diameter, flank_radius, corner_radius, flute_length, widest_height=None, **dimensions):
    """Barrel (circle-segment) end mill: a corner of ``corner_radius`` at the
    tip, then a flank that is an arc of the large radius ``flank_radius``,
    ``diameter`` wide where it is widest, ``widest_height`` above the tip.
    The corner is tangent to the tip plane and to the flank.

    Without ``widest_height`` the cutter is the makers' tangential barrel:
    ``corner_radius`` is its ball tip, tangent to the flank, and the widest
    height follows from the three numbers. A ``flute_length`` beyond the
    widest height narrows again (the general barrel): it cuts under material
    above it, which needs tri-dexel stock. Cuts with its flank, so with a
    tilted tool axis."""
    if widest_height is None:
        between, out = flank_radius - corner_radius, flank_radius - diameter / 2
        if not (corner_radius > 0 and 0 <= out <= between):
            raise ValueError(
                "a tangential barrel mill needs corner_radius (its ball tip) at most half the diameter, "
                "and that at most flank_radius; give widest_height for a barrel with a flat tip"
            )
        widest_height = corner_radius + math.sqrt(between * between - out * out)
    return _cutter(
        id,
        {
            "kind": "barrel",
            "flank_radius_mm": flank_radius,
            "corner_radius_mm": corner_radius,
            "widest_height_mm": widest_height,
        },
        diameter=diameter,
        flute_length=flute_length,
        **dimensions,
    )


def TaperedBallEndMill(
    id, *, ball_diameter, taper_angle, flute_length, diameter=None, shank_diameter=None, **dimensions
):
    """Tapered ball end mill: a ball tip of ``ball_diameter``, tangent to a
    flank that widens by ``taper_angle`` degrees per side (half the included
    angle some makers give).

    ``diameter``: its widest cut. Without it, where the taper is at
    ``flute_length``, or the shank's diameter where the taper reaches that
    first."""
    if not (ball_diameter > 0 and 0 < taper_angle < 90):
        raise ValueError("a tapered ball end mill needs a positive ball_diameter and a taper_angle in (0, 90) degrees")
    radius, taper = ball_diameter / 2, math.radians(taper_angle)
    if diameter is None:
        above = flute_length - radius * (1 - math.sin(taper))
        diameter = 2 * (radius * math.cos(taper) + above * math.tan(taper))
        if shank_diameter is not None:
            diameter = min(diameter, shank_diameter)
    return _cutter(
        id,
        {"kind": "tapered_ball", "ball_radius_mm": radius, "taper_angle_rad": taper},
        diameter=diameter,
        flute_length=flute_length,
        shank_diameter=shank_diameter,
        **dimensions,
    )


@dataclass(frozen=True)
class AnnularFrustum:
    """Mounted meridian trapezoid: inner/outer radii at the two Z planes."""

    z_mm: tuple[float, float]
    inner_radius_mm: tuple[float, float]
    outer_radius_mm: tuple[float, float]

    def to_dict(self):
        return {"kind": "annular_frustum", **asdict(self)}


@dataclass(frozen=True)
class CircularRing:
    """Circular mounted meridian region, clipped axially. This radius must
    describe the actual assembled profile, not a CAM programming radius."""

    center_rz_mm: tuple[float, float]
    radius_mm: float
    z_mm: tuple[float, float]

    def to_dict(self):
        return {"kind": "circular_ring", **asdict(self)}


@dataclass(frozen=True)
class RotationalProfile:
    """Union of actual mounted meridian regions; holes remain uncut."""

    regions: tuple[AnnularFrustum | CircularRing, ...]

    def to_dict(self):
        return {"regions": [r.to_dict() for r in self.regions]}


@dataclass(frozen=True)
class MountedInsertGroup:
    """Identically set inserts, with their assembled rotational cutting profile."""

    id: str
    count: int
    cutting: RotationalProfile

    def to_dict(self):
        return {"id": self.id, "count": self.count, "cutting": self.cutting.to_dict()}


@dataclass(frozen=True)
class IndexableGeometry:
    """Cutting inserts and the separate noncutting body/insert-back envelope.

    All coordinates are mounted radius/height in mm, relative to the cutter
    tip. Body sections are filled cylindrical/conical AnnularFrustum regions.
    Shank and holder geometry is supplied by Cutter and ToolAssembly.
    """

    inserts: tuple[MountedInsertGroup, ...]
    noncutting: RotationalProfile

    def to_dict(self):
        return {"inserts": [i.to_dict() for i in self.inserts], "noncutting": self.noncutting.to_dict()}


def _indexable_mill(
    id,
    family,
    *,
    geometry,
    diameter,
    cutting_height,
    overall_length,
    shank_diameter,
    max_depth_of_cut_mm,
    max_ramp_angle_deg,
    helical_hole_diameter_mm,
    material,
    name=None,
):
    if not isinstance(geometry, IndexableGeometry):
        raise TypeError("geometry must be an IndexableGeometry with mounted insert and body profiles")
    return _cutter(
        id,
        {
            "kind": "indexable",
            "milling": {
                "family": family,
                "geometry": geometry.to_dict(),
                "max_depth_of_cut_mm": max_depth_of_cut_mm,
                "max_ramp_angle_deg": max_ramp_angle_deg,
                "helical_hole_diameter_mm": helical_hole_diameter_mm,
            },
        },
        diameter=diameter,
        flute_length=cutting_height,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=sum(i.count for i in geometry.inserts),
        center_cutting=False,
        material=material,
        name=name,
    )


def FaceMill(id, **declarations):
    """Indexable face mill. Declare mounted profiles and assembly cutting limits;
    see docs/indexable-geometry.md. No tool or cutting-data defaults."""
    return _indexable_mill(id, "face", **declarations)


def HighFeedMill(id, **declarations):
    """Indexable high-feed mill using its real mounted cutting profile."""
    return _indexable_mill(id, "high_feed", **declarations)


def Drill(id, *, point_angle, **dimensions):
    """A drill of ``point_angle`` degrees (its maker's: 118, 130, 135, 140 are all common). It cuts at its centre."""
    dimensions.setdefault("flutes", 2)
    dimensions.setdefault("center_cutting", True)
    return _cutter(id, {"kind": "drill", "point_angle_rad": math.radians(point_angle)}, **dimensions)


def ChamferMill(id, *, angle, tip_diameter, **dimensions):
    """A chamfer mill of included ``angle`` degrees with a flat tip ``tip_diameter`` wide (0: a point)."""
    return _cutter(
        id,
        {"kind": "chamfer", "included_angle_rad": math.radians(angle), "tip_diameter_mm": tip_diameter},
        **dimensions,
    )


def ThreadMill(
    id,
    *,
    diameter,
    tooth_height,
    neck_diameter,
    neck_length,
    overall_length,
    shank_diameter=None,
    flutes=3,
    material="carbide",
    name=None,
):
    """Thread mill: a tooth of ``diameter`` and ``tooth_height`` on a neck.
    Modeled as a flat, non-center-cutting cutter with a neck, so the stock
    shows the swept tooth envelope (not the thread form). A full-profile
    (multi-tooth) mill is the same with ``tooth_height`` the length its teeth
    cover: ``ThreadMilling(full_profile=True)`` then cuts the thread in one
    turn."""
    return _cutter(
        id,
        {"kind": "flat"},
        diameter=diameter,
        flute_length=tooth_height,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=flutes,
        center_cutting=False,
        material=material,
        name=name,
        neck=Neck(neck_diameter, neck_length),
    )


def TSlotCutter(
    id,
    *,
    diameter,
    width,
    neck_diameter,
    neck_length,
    overall_length,
    shank_diameter=None,
    flutes=6,
    material="carbide",
    name=None,
):
    """T-slot cutter: a cutting disk of ``diameter`` and ``width`` (its
    height) on a narrower neck. It cuts the wide bottom of a T-slot under a
    slot milled first (``camlib.operations.Undercut``, tri-dexel stock)."""
    return _cutter(
        id,
        {"kind": "flat"},
        diameter=diameter,
        flute_length=width,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=flutes,
        center_cutting=False,
        material=material,
        name=name,
        neck=Neck(neck_diameter, neck_length),
    )


def KeyseatCutter(id, **dimensions):
    """Keyseat (Woodruff) cutter: a thin cutting disk on a neck, cutting a
    keyseat into a wall from the side. Dimensions as for ``TSlotCutter``."""
    return TSlotCutter(id, **dimensions)


def LollipopCutter(
    id,
    *,
    diameter,
    neck_diameter,
    neck_length,
    overall_length,
    cutting_length=None,
    shank_diameter=None,
    flutes=4,
    material="carbide",
    name=None,
):
    """Lollipop (ball-shank undercut) cutter: a sphere of ``diameter`` on a
    neck. ``cutting_length``: the sphere's height up to where it meets the
    neck (default: where the sphere's radius equals the neck's)."""
    if cutting_length is None:
        r, n = diameter / 2, neck_diameter / 2
        cutting_length = r + math.sqrt(max(r * r - n * n, 0))
    return _cutter(
        id,
        {"kind": "lollipop"},
        diameter=diameter,
        flute_length=cutting_length,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=flutes,
        center_cutting=False,
        material=material,
        name=name,
        neck=Neck(neck_diameter, neck_length),
    )


def DovetailCutter(
    id,
    *,
    diameter,
    angle,
    cutting_length,
    overall_length,
    neck_diameter=None,
    neck_length=None,
    shank_diameter=None,
    flutes=6,
    material="carbide",
    name=None,
):
    """Dovetail cutter: widest at its flat tip (``diameter``), the flank
    tapering toward the spindle at ``angle`` degrees from the tip face (a 60
    degree cutter cuts a 60 degree dovetail)."""
    neck = None if neck_diameter is None else Neck(neck_diameter, neck_length)
    return _cutter(
        id,
        {"kind": "dovetail", "flank_angle_rad": math.radians(angle)},
        diameter=diameter,
        flute_length=cutting_length,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=flutes,
        center_cutting=False,
        material=material,
        name=name,
        neck=neck,
    )


def BoringBar(
    id,
    *,
    diameter,
    bar_diameter,
    reach,
    overall_length,
    insert_length,
    shank_diameter=None,
    material="carbide",
    name=None,
):
    """Single-point boring bar: the insert cuts ``diameter`` at the end of a
    bar of ``bar_diameter`` reaching ``reach`` below the shank. Modeled as a
    flat, non-center-cutting cutter of the bore diameter (``insert_length``
    long) on a neck of the bar, so fine boring can prove its shift stays in
    the bore. The stopped bar lies within its diameter except the cutting
    edge."""
    if not 0 < insert_length < reach:
        raise ValueError("insert_length must be positive and shorter than reach")
    return _cutter(
        id,
        {"kind": "flat"},
        diameter=diameter,
        flute_length=insert_length,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=1,
        center_cutting=False,
        material=material,
        name=name,
        neck=Neck(bar_diameter, reach - insert_length),
    )


def _leaning(kerfs, nozzle_diameter):
    """The kerfs of a leaning beam as the engine takes them: by angle, rising."""
    pairs = sorted(kerfs.items() if hasattr(kerfs, "items") else (tuple(k) for k in kerfs))
    under = 0
    for angle, width in pairs:
        # The engine's own rule (src/tool.rs, KERF_STEP_DEG): an angle means one of them and no other.
        if not under + 1 <= angle < 90 or not 0 < width < nozzle_diameter:
            raise ValueError(
                "leaning_kerfs maps an angle from the vertical (1 to under 90 degrees, each a degree or more from the "
                f"others) to the kerf there, narrower than the nozzle, not {angle!r}: {width!r}"
            )
        under = angle
    return [{"angle_deg": float(angle), "kerf_width_mm": float(width)} for angle, width in pairs]


def _beam(id, kerf_width, nozzle_diameter, nozzle_length, body_diameter, body_length, name, leaning_kerfs=()):
    if not 0 < kerf_width < nozzle_diameter <= body_diameter:
        raise ValueError("kerf_width < nozzle_diameter <= body_diameter")
    leaning = _leaning(leaning_kerfs, nozzle_diameter)
    # The nozzle stands its whole length out of the body, and is held in it up to the mount.
    gauge = nozzle_length + body_length
    cutter = _cutter(
        id,
        {"kind": "beam", "leaning": leaning} if leaning else {"kind": "beam"},
        diameter=kerf_width,
        flute_length=nozzle_length / 2,
        overall_length=gauge,
        shank_diameter=nozzle_diameter,
        flutes=1,
        center_cutting=True,
        material="",
        name=name,
    )
    # The body (torch or laser head) above the nozzle, for collision checks.
    holder = (HolderSection(nozzle_length, gauge, body_diameter / 2, body_diameter / 2),)
    return ToolAssembly(id, cutter, nozzle_length, gauge, holder)


def Torch(
    id,
    *,
    kerf_width,
    nozzle_diameter,
    nozzle_length,
    body_diameter,
    body_length,
    name=None,
    leaning_kerfs=(),
):
    """Plasma torch: the arc cuts a kerf of ``kerf_width`` through the whole
    sheet below the nozzle tip. The nozzle and torch body are collision
    geometry, from the torch's own drawing: ``nozzle_length`` is from the tip up to where the body starts,
    ``body_length`` from there to the mount (the gauge line). Returns a
    ToolAssembly ready for ThermalCut.

    ``leaning_kerfs``, for a ``BevelCut``: as :func:`LaserHead`'s."""
    return _beam(id, kerf_width, nozzle_diameter, nozzle_length, body_diameter, body_length, name, leaning_kerfs)


def LaserHead(
    id,
    *,
    kerf_width,
    nozzle_diameter,
    nozzle_length,
    body_diameter,
    body_length,
    name=None,
    power_range_percent=None,
    feed_range_mm_min=None,
    leaning_kerfs=(),
):
    """Laser cutting head: the beam cuts a kerf of ``kerf_width`` through the
    sheet below the nozzle (focus) tip. ``nozzle_length`` and ``body_length``
    as :func:`Torch`'s. Returns a ToolAssembly.

    ``leaning_kerfs``, for a ``BevelCut``: the kerf of a beam that leans,
    square to itself, by its angle from the vertical in degrees
    (``{30: 0.32, 45: 0.41}``), from the head's cutting data for the plate
    the beam then goes through (``Bevel.beam_through_mm``). Each pass is
    offset by its own, and the simulated sheet cut by it; with any given, the
    kerf at the angle of every tilted pass is needed, and one at or beyond the
    angle the beam leans to in an inside corner between two bevels. Where the
    tilt changes, the kerf goes evenly from one given angle to the next, and
    the widest of a move counts for clearance. None given: ``kerf_width`` at
    every angle.

    ``power_range_percent`` and ``feed_range_mm_min`` are what this head is
    run at, (least, most), as its owner declares them (the least power its
    source stays lit at, the feed its table follows): give both or neither;
    camlib knows no value for them. Every power and feed of a ``ThermalCut``,
    ``BevelCut`` or ``ThermalMark`` with this head is then held to them, and a cut that
    sets power per feature, ramps it at corners or cuts on the fly needs them
    declared."""
    head = _beam(id, kerf_width, nozzle_diameter, nozzle_length, body_diameter, body_length, name, leaning_kerfs)
    if power_range_percent is None and feed_range_mm_min is None:
        return head
    if power_range_percent is None or feed_range_mm_min is None:
        raise ValueError("a LaserHead's limits are both ranges: power_range_percent and feed_range_mm_min")
    return replace(head, beam_limits=BeamLimits(power_range_percent, feed_range_mm_min))


def ProbeTool(id, *, ball_diameter, stem_diameter, stylus_length, body_diameter, body_length, name=None):
    """A touch probe as a tool assembly: the stylus ball (``ball_diameter``,
    the calibrated effective diameter the controller's probe calibration
    holds), its stem (``stem_diameter``, thinner than the ball) reaching
    ``stylus_length`` from the ball's bottom (the controlled point) to the
    probe body, and the body (``body_diameter``) up ``body_length`` to the
    gauge line. Stylus, stem and body are checked against stock and fixtures
    on every probing move. A probe never cuts: only the probing operations
    (ProbeSurface, ProbeBore, ...) use it. Every dimension is the caller's:
    there are no defaults."""
    if not 0 < stem_diameter < ball_diameter < stylus_length:
        raise ValueError("a probe needs 0 < stem_diameter < ball_diameter < stylus_length")
    if not (body_diameter >= stem_diameter and body_length > 0):
        raise ValueError("the probe body must be at least as wide as the stem, with a positive length")
    gauge = stylus_length + body_length
    cutter = _cutter(
        id,
        {"kind": "probe"},
        diameter=ball_diameter,
        flute_length=ball_diameter,
        overall_length=gauge,
        shank_diameter=stem_diameter,
        flutes=1,
        center_cutting=False,
        material="",
        name=name,
    )
    holder = (HolderSection(stylus_length, gauge, body_diameter / 2, body_diameter / 2),)
    return ToolAssembly(id, cutter, stylus_length, gauge, holder)


def Tap(id, *, drill_diameter, thread_length, overall_length, shank_diameter, flutes=3, material="hss", name=None):
    """Tap modeled by its drill (minor) diameter: a flat, non-center-cutting
    cutter whose cutting length is the thread length. The stock then keeps
    the thread flanks (conservative). The pitch belongs to the operation."""
    return _cutter(
        id,
        {"kind": "flat"},
        diameter=drill_diameter,
        flute_length=thread_length,
        overall_length=overall_length,
        shank_diameter=shank_diameter,
        flutes=flutes,
        center_cutting=False,
        material=material,
        name=name,
    )


@dataclass(frozen=True)
class HolderSection:
    z_min_mm: float
    z_max_mm: float
    radius_min_mm: float
    radius_max_mm: float


def holder_sections_from_mesh(mesh, *, tip_mm, axis, stickout_mm, gauge_length_mm, axial_resolution_mm):
    """A milling holder's envelope from its model (#110): the
    ``HolderSection`` cylinders of a ``ToolAssembly`` from ``stickout_mm``
    up to ``gauge_length_mm``.

    A holder turns with the spindle, so what is checked is the solid its
    model sweeps about the tool axis. ``mesh``: a ``SurfaceMesh`` of the
    holder (a closed surface in the model's own coordinates; e.g.
    ``camlib.cadquery.step_mesh``). Its placement is declared: ``tip_mm``,
    the model point of the tool tip on the axis, and ``axis``, the model's
    unit direction from the tip toward the spindle. Each slice of
    ``axial_resolution_mm`` along the axis becomes a cylinder of the largest
    radius the model reaches in it, the mesh's ``surface_error_mm`` added
    (along the axis too), so the envelope contains the turning holder and
    over-estimates it along the axis by less than one slice.

    Refused: a model that starts below ``stickout_mm`` (the declared
    stickout is then wrong), one that does not span the range, an open
    mesh. The model above the gauge plane (the taper in the spindle) is not
    part of the assembly."""
    import json

    from ._buffers import native

    rows = native.holder_envelope_from_mesh(
        json.dumps(mesh.to_dict()),
        [float(v) for v in tip_mm],
        [float(v) for v in axis],
        [float(stickout_mm), float(gauge_length_mm)],
        float(axial_resolution_mm),
    )
    return tuple(HolderSection(z0, z1, radius, radius) for z0, z1, radius in rows)


@dataclass(frozen=True)
class BeamLimits:
    """What a laser head is run at, as its owner declares it: the (least,
    most) power in percent and feed in mm/min."""

    power_percent: tuple[float, float]
    feed_mm_min: tuple[float, float]

    def __post_init__(self):
        for name, most in (("power_percent", 100), ("feed_mm_min", math.inf)):
            values = tuple(getattr(self, name))
            if (
                len(values) != 2
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in values)
                or not all(math.isfinite(v) for v in values)
                or not 0 < values[0] <= values[1] <= most
            ):
                raise ValueError(
                    f"a laser head's {name} range is (least, most), 0 < least <= most"
                    f"{' <= 100' if most == 100 else ''}, not {values!r}"
                )
            object.__setattr__(self, name, values)

    def to_dict(self):
        return {"power_percent": list(self.power_percent), "feed_mm_min": list(self.feed_mm_min)}


@dataclass(frozen=True)
class ToolAssembly:
    id: str
    cutter: Cutter
    stickout_mm: float
    gauge_length_mm: float
    holders: tuple[HolderSection, ...]
    # A laser head's declared limits (LaserHead). They are not geometry: the
    # operations that use the head carry them (their ``head_limits``).
    beam_limits: BeamLimits | None = None

    def to_dict(self):
        return {
            "id": self.id,
            "cutter": self.cutter.to_dict(),
            "stickout_mm": self.stickout_mm,
            "gauge_length_mm": self.gauge_length_mm,
            "holders": [asdict(s) for s in self.holders],
        }

    @classmethod
    def from_dict(cls, data):
        data = dict(data)
        data["cutter"] = Cutter.from_dict(data["cutter"])
        data["holders"] = tuple(HolderSection(**s) for s in data["holders"])
        return cls(**data)
