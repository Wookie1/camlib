"""Declared physical machine crash model (#116).

All dimensions, poses, calibration ranges, component absences and controller
routes are caller supplied, in mm. Boxes and closed outward convex meshes
form rigid unions. Mounts: fixed, head, table, or workpiece, or RotaryMount
for a body that turns with a rotary joint of the model's Kinematics. Axis
drives: head, table, or fixed. No connection to a controller is made.
"""

from dataclasses import asdict, dataclass, field
import math

from .kinematics import Kinematics
from .motion import WorkFrame
from .verification import StockContactOptions


@dataclass(frozen=True)
class Box:
    min_mm: tuple
    max_mm: tuple
    kind: str = field(default='box', init=False)


@dataclass(frozen=True)
class ConvexMesh:
    vertices_mm: tuple
    triangles: tuple
    kind: str = field(default='convex_mesh', init=False)


@dataclass(frozen=True)
class Axis:
    drive: str
    min_mm: float
    max_mm: float


@dataclass(frozen=True)
class RotaryMount:
    """A body that turns with a rotary joint, named by its word (``RotaryMount("A")``), and with every joint that
    carries that one: a trunnion's cradle, a rotary table's platter or chuck, a swivelling head. Its solids are in
    machine coordinates with every joint at zero."""

    word: str


@dataclass(frozen=True)
class MachineBody:
    id: str
    component: str
    mount: str | RotaryMount
    solids: tuple
    indexed_solids: dict


@dataclass(frozen=True)
class ToolCalibration:
    tool: str
    length_register: int
    body_solids: tuple
    gauge_offset_min_mm: tuple
    gauge_offset_max_mm: tuple


@dataclass(frozen=True)
class AllowedContact:
    bodies: tuple
    reason: str
    # A body allowed to touch @stock: the least area (mm²) of one of its faces that must meet the stock as the setup
    # starts, the shop's number for how much grip the part needs (#561). None: any contact will do.
    min_contact_mm2: float | None = None


@dataclass(frozen=True)
class ToolChangeRoute:
    reference: str
    before_index_mm: tuple
    index_envelopes: tuple
    replaces: tuple
    after_index_mm: tuple


@dataclass(frozen=True)
class MachineCheckOptions:
    tolerance_mm: float
    spatial_resolution_mm: float
    max_axis_tests: int
    max_findings: int
    stock_contact: StockContactOptions


@dataclass(frozen=True)
class MachineModel:
    version: int
    units: str
    id: str
    revision: str
    process: str
    axes: tuple
    work_offset: int
    work_to_machine: WorkFrame
    work_error_min_mm: tuple
    work_error_max_mm: tuple
    initial_axes_mm: tuple
    initial_tool: str | None
    rapid_mode: str
    controller_reference: str
    tools: tuple
    bodies: tuple
    absent_components: dict
    allowed_contacts: tuple
    tool_change_routes: dict
    program_end_route_mm: tuple
    options: MachineCheckOptions
    # The rotary joints (camlib.Kinematics). With them the work's coordinates are the part's: 'workpiece' bodies and
    # shared stock are placed by Kinematics.part_to_machine and turn with the last work side joint.
    kinematics: Kinematics | None = None
    # Where the rotary joints stand at the start, in their declared order; None: every one at its zero.
    initial_rotary_deg: tuple | None = None

    def __post_init__(self):
        words = [] if self.kinematics is None else [j.word for j in self.kinematics.joints]
        for body in self.bodies:
            if isinstance(body.mount, RotaryMount) and body.mount.word not in words:
                raise ValueError(
                    f'machine body {body.id} is mounted on rotary joint {body.mount.word!r}, and the model\'s kinematics '
                    + (f'declare {", ".join(words)}' if words else 'declare none: give MachineModel.kinematics')
                )
        if self.initial_rotary_deg is not None and len(self.initial_rotary_deg) != len(words):
            raise ValueError(f'initial_rotary_deg needs {len(words)} angles, one for each rotary joint in order')

    def to_dict(self):
        result = asdict(self)
        # Written only when declared: a model without rotary joints is the model it was.
        kinematics = result.pop('kinematics')
        start = result.pop('initial_rotary_deg')
        if kinematics is not None:
            result['kinematics'] = self.kinematics.to_dict()
            words = [j.word for j in self.kinematics.joints]
            for body, out in zip(self.bodies, result['bodies']):
                if isinstance(body.mount, RotaryMount):
                    out['mount'] = {'rotary': {'joint': words.index(body.mount.word)}}
        if start is not None:
            angles = [math.radians(v) for v in start]
            result['initial_rotary_rad'] = angles + [0.0] * (2 - len(angles))
        # Written only when set: a model without it is the model it was.
        for contact in result['allowed_contacts']:
            if contact.get('min_contact_mm2') is None:
                contact.pop('min_contact_mm2', None)
        return result
