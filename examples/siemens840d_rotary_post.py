"""SINUMERIK 840D sl, 828D and ONE with rotary axes: explicit positions, CYCLE800, TRAORI, TRACYL and TRANSMIT. See
docs/siemens-rotary-post.md.

Every word is from Siemens' programming, cycles and transformation manuals, as quoted with pages in
docs/multi-axis-controllers.md, section 2 (its marks SPG, SPGA, S840, SONE, S828, STRF, SCYC and SBHF are used here).
Machine data the control needs are declared, never assumed; no controller connection or machine qualification.
"""

import math
import re

from camlib.kinematics import _unit
from camlib.multiaxis_post import RotaryDecoder, RotaryPost, _between, _components
from camlib.post import GCodeDialect, GCodePost, Machine, NativeGCodeDecoder, RotaryWords

_NUMBER = r'[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)'
_CYCLE800 = re.compile(r'CYCLE800\((.*)\)')
# _MODE 57 = 00111001: axis by axis, the first turn about X, the second about
# the new Y, the third about the new Z (S828, p. 997).
_MODE_XYZ = 57
# TRACYL's Y, the way round the cylinder, apart from the machine's own Y.
_ROUND = 'round'


def rotary_words(
    kinematics,
    *,
    control,
    decimals,
    axis_tolerance_deg,
    modes,
    inverse_time_max,
    inverse_time_decimals,
    swivel=None,
    orientation=None,
    cylinder=None,
    face=None,
):
    """What a program needs from the control's version and machine data.

    ``control``: ``'840D'``, ``'ONE'`` or ``'828D'`` (which moves four axes at most in a block and has no great circle).
    ``swivel`` = dict(record, reference): ``CYCLE800``'s data record (``''`` when there is one only) and the letter of
    the rotary axis set as its direction reference. ``orientation`` = dict(law, md21104, md21180, pole_limit_deg,
    oriaxesfr): ``'joints'`` or ``'great_circle'``; MD21104 $MC_ORI_IPO_WITH_G_CODE; MD21180, which must be 0;
    $MC_TRAFO5_POLE_LIMIT; whether the software has ORIAXESFR. ``cylinder`` = dict(sense, zero_deg): MD24810 and
    MD24800, for TRACYL without groove side offset (type 512, or 514 with k = 0). ``face`` = dict(sense, zero_deg):
    MD24910 and MD24900, for TRANSMIT.
    """
    if control not in ('840D', 'ONE', '828D'):
        raise ValueError("control must be '840D', 'ONE' or '828D'")
    settings = dict(control=control)
    law, pole = None, None
    if 'plane' in modes:
        s = swivel or {}
        if 'record' not in s or s.get('reference') not in [j.word for j in kinematics.joints]:
            raise ValueError(
                'the plane mode needs swivel = dict(record=..., reference=...): the CYCLE800 data record and the '
                'rotary axis its direction refers to'
            )
        settings.update(swivel_record=str(s['record']), swivel_reference=s['reference'])
    if 'tool_centre_point' in modes:
        o = orientation or {}
        missing = {'law', 'md21104', 'md21180', 'pole_limit_deg', 'oriaxesfr'} - set(o)
        if missing:
            raise ValueError(f'the tool centre point mode needs orientation settings for {", ".join(sorted(missing))}')
        if o['md21180'] != 0:
            raise ValueError('with MD21180 other than 0 the control changes the end angles itself: set it to 0')
        law = o['law']
        if law == 'great_circle' and control == '828D':
            raise ValueError('828D has no ORIVECT or ORIPLANE (S828, pp. 1162, 1189): use law="joints"')
        if law == 'great_circle' and o['md21104'] is not True:
            raise ValueError(
                'with MD21104 = FALSE a great circle needs the tool axis as a vector (A3= B3= C3=), and the program '
                'would no longer say which angles the axes take: set MD21104 = TRUE, or use law="joints"'
            )
        pole = o['pole_limit_deg']
        settings.update(oriaxesfr=bool(o['oriaxesfr']))
    if 'cylindrical' in modes:
        c = cylinder or {}
        if c.get('sense') not in (1, -1) or 'zero_deg' not in c:
            raise ValueError('cylinder needs sense (MD24810: 1 or -1) and zero_deg (MD24800)')
        settings.update(cylinder_sense=c['sense'], cylinder_zero_deg=float(c['zero_deg']), cylinder_feed='surface')
    if 'polar' in modes:
        f = face or {}
        if f.get('sense') not in (1, -1) or 'zero_deg' not in f:
            raise ValueError('face needs sense (MD24910: 1 or -1) and zero_deg (MD24900)')
        settings.update(
            polar_sense=f['sense'], polar_zero_deg=float(f['zero_deg']), polar_x='radius', polar_second='radius'
        )
    return RotaryWords(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        # ACP and ACN belong to modulo axes; an axis between limits takes its
        # position as it is (SPG, 8.3.4).
        reading=tuple('modulo' if j.wraps else 'linear' for j in kinematics.joints),
        modes=modes,
        rapids='linear',
        tool_centre_law=law,
        tool_centre_per_minute=law is not None,
        pole_limit_deg=pole,
        inverse_time='minutes',
        inverse_time_max=inverse_time_max,
        inverse_time_decimals=inverse_time_decimals,
        # "the maximum number of axes interpolating with each other (4) is not
        # exceeded" (S828, p. 672).
        max_axes=4 if control == '828D' else None,
        control=settings,
    )


def define_machine(name, tools, kinematics, words, *, coolant_codes, tool_change='m6', **settings):
    """A SINUMERIK mill with rotary axes. ``coolant_codes`` are the builder's, ``{'off': 'M9', 'flood': 'M8'}``."""
    dialect = GCodeDialect(
        length_word='D',
        tool_change=tool_change,
        length_activation='tool_edge',
        parentheses_comments=False,
        radius_tolerance_mm=0,
        fixed_modes=('center_incremental', 'rpm_mode'),
        rotary_words=words,
    ).with_commands(
        units_mm='G710',
        units_inch='G700',
        center_incremental=None,
        rpm_mode=None,
        length_off='D0',
        length_on=None,
        cycles_off='MCALL',
        frame_reset='TRANS',
        exact_stop='G60',
        compression_off='COMPOF',
        end='M30',
        tap_synchronized=None,
        dwell=None,
        radius_left=None,
        radius_right=None,
        drill_cycle=None,
        drill_dwell_cycle=None,
        peck_cycle=None,
        chip_break_cycle=None,
        cycle_return_initial=None,
        bore_cycle=None,
        bore_dwell_cycle=None,
        bore_stop_cycle=None,
        coolant_off=coolant_codes['off'],
        flood=coolant_codes.get('flood'),
        mist=coolant_codes.get('mist'),
    )
    return Machine(name, tools, dialect=dialect, kinematics=kinematics, **settings)


def _swivel_angles(columns):
    """_A, _B, _C of Rx(_A) Ry(_B) Rz(_C), each from the last (SBHF, p. 419)."""
    x, y, z = columns
    b = math.asin(max(-1.0, min(1.0, z[0])))
    if abs(z[0]) > 1 - 1e-12:
        # A and C turn about one line: C takes none of it.
        return math.atan2(y[2], y[1]), b, 0.0
    return math.atan2(-z[1], z[2]), b, math.atan2(-y[0], x[0])


def _swivel_columns(a, b, c):
    """The directions of Rx(a) Ry(b) Rz(c), radians."""
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return (
        (cb * cc, sa * sb * cc + ca * sc, -ca * sb * cc + sa * sc),
        (-cb * sc, -sa * sb * sc + ca * cc, ca * sb * sc + sa * cc),
        (sb, -sa * cb, ca * cb),
    )


def _wrapped(kinematics):
    """(axial, radial) machine axes of a table along machine X or Y under a vertical spindle, for TRACYL."""
    j = kinematics.joints[0]
    u = _unit(j.axis)
    k = max(range(3), key=lambda i: abs(u[i]))
    if len(kinematics.joints) != 1 or j.side != 'work' or k == 2 or abs(abs(u[k]) - 1) > 1e-9:
        raise ValueError('TRACYL is posted for one rotary table along machine X or Y')
    offset = [a - b for a, b in zip(kinematics.part_to_machine.origin_mm, j.point_mm)]
    if any(abs(offset[i]) > 1e-6 for i in range(3) if i != k):
        raise ValueError("TRACYL measures X from the table's axis: put the work offset on it")
    return k, 2


class Siemens840DRotaryPost(RotaryPost, GCodePost):
    version = 'sinumerik-840d-rotary-1'
    switches_law = True
    # Whether SUPA also suppresses CYCLE800's system frames is not stated: the
    # swivel is cancelled first, and the retract is along machine Z.
    leaves_before_retract = True

    def on_begin(self, program):
        super().on_begin(program)
        # Without rounding between blocks and with F at the cutter's centre.
        self.emit('G601')
        self.emit('CFTCP')

    def on_tool_change(self, event):
        d = self.machine.dialect
        if d.tool_change == 'm6':
            self.emit(f'T{event.number}')
            self.emit('M6', f'D{event.length_register}')
        else:
            self.emit(f'T{event.number}', f'D{event.length_register}')
        self._edge = event.length_register

    def rotary_word(self, letter, target, now):
        joint = self.letters.index(letter)
        text = super().rotary_word(letter, target, now)
        return text if self.rw.reading_of(joint) == 'modulo' else f'{letter}={text[1:]}'

    def on_machine_move(self, axes, values):
        # The maker's own form: "G0 ... SUPA X450 Y300 Z300 D0" (SPGA). SUPA
        # suppresses every frame for the block; D0 ends the tool length.
        self.emit('G0', 'SUPA', *self.words([self.machine.dialect.axes[i] for i in axes], values), 'D0')
        self._edge = None

    def on_straight(self, rapid, axes, values, rotary, feed):
        if self.cylinder is not None:
            # TRACYL's own axes: X from the table's axis, Z along it.
            k, up = _wrapped(self.machine.kinematics)
            letters = {up: 'X', k: 'Z'}
            words = [
                letter + self.fixed(v / (25.4 if self.machine.output_units == 'inch' else 1), self.machine.decimals)[0]
                for letter, v in ((letters[i], v) for i, v in zip(axes, values))
            ]
            self.emit('G0' if rapid else 'G1', *words, *rotary, feed)
            return
        super().on_straight(rapid, axes, values, rotary, feed)

    def _length(self, register):
        if getattr(self, '_edge', None) != register:
            self.emit(f'D{register}')
            self._edge = register

    def _offset(self):
        self.emit(self.machine.dialect.work_offsets[self.machine.work_offset - 1])

    def enter_mode(self, e):
        self._length(e.register)
        if e.mode == 'joints':
            return
        if e.mode == 'plane':
            a, b, c = (self.fixed(math.degrees(v), self.rw.decimals)[0] for v in _swivel_angles(e.columns))
            unit = 25.4 if self.machine.output_units == 'inch' else 1
            origin = [self.fixed(v / unit, self.machine.decimals)[0] for v in e.origin]
            direction = self._direction(e)
            fields = ['0', f'"{self.rw.option("swivel_record")}"', '0', str(_MODE_XYZ), *origin, a, b, c]
            fields += ['0', '0', '0', str(direction), '0', '1']
            self.emit('CYCLE800(' + ','.join(fields) + ')')
            return
        if e.mode == 'tool_centre_point':
            # Selecting a transformation drops the work offset (SPGA, pp.
            # 370-371): it is stated again.
            self.emit('TRAORI')
            self._offset()
            self.on_law('tip_line' if self.rw.tool_centre_law == 'joints' else 'great_circle')
            return
        unit = 25.4 if self.machine.output_units == 'inch' else 1
        if e.mode == 'cylindrical':
            k, up = _wrapped(self.machine.kinematics)
            # d is "Reference or working diameter".
            self.emit(f'TRACYL({self.fixed(2 * e.cylinder_radius_mm / unit, self.machine.decimals)[0]})')
            self._offset()
            self.cylinder = dict(letter='Y', radius=e.cylinder_radius_mm, degrees=False, axes=(k, up))
            return
        self.emit('TRANSMIT')
        self._offset()
        self.face_letter = 'Y'

    def _direction(self, e):
        """_DIR: -1 for the lower value of the reference axis, +1 for the higher (SBHF, p. 420)."""
        kin = self.machine.kinematics
        i = self.letters.index(self.rw.option('swivel_reference'))
        axis = _components(_part_axes(kin), e.columns[2])
        now, others = _reference_values(kin, i, axis, e.rotary_deg)
        return 1 if any(v < now - 1e-6 for v in others) else -1

    def on_law(self, law):
        # Both words every time: the pair says the same with MD21104 set
        # either way (docs/multi-axis-controllers.md, 2.2).
        if law == 'great_circle':
            self.emit('ORIWKS')
            self.emit('ORIVECT')
        else:
            self.emit('ORIMKS')
            self.emit('ORIAXESFR' if self.rw.option('oriaxesfr') else 'ORIAXES')

    def leave_mode(self, mode, control_words):
        if mode == 'plane':
            self.emit('CYCLE800()')
            return
        self.cylinder = None
        self.emit('TRAFOOF')
        self._offset()


def _reference_values(kin, i, axis, rotary_deg):
    """The reference axis's present value and those of the pairs of angles that point the tool along ``axis``, a
    modulo axis within one turn."""

    def shown(v):
        return round(v, 9) % 360 if kin.joints[i].wraps else v

    return shown(rotary_deg[i]), [shown(s.rotary_deg[i]) for s in kin.reach(tuple(_unit(axis)), tuple(rotary_deg))]


def _part_axes(kin):
    f = kin.part_to_machine
    return (f.x, f.y, f.z)


class Siemens840DRotaryDecoder(RotaryDecoder, NativeGCodeDecoder):
    """Reads the program back from its blocks alone, by the manuals' rules."""

    version = 'sinumerik-840d-rotary-nominal-1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        self._window = self._centre_feed = False
        # The two orientation words last read: (ORIWKS or ORIMKS, the other).
        self._reference = self._path = None

    def validate_initialized(self):
        super().validate_initialized()
        if not self._window or not self._centre_feed:
            raise ValueError('G601 and CFTCP must be explicit')

    def tip_law(self):
        if self._reference == 'ORIWKS' and self._path == 'ORIVECT':
            return 'great_circle'
        if self._reference == 'ORIMKS' and self._path in ('ORIAXES', 'ORIAXESFR'):
            return 'tip_line'
        if self._reference is None and self._path is None:
            return super().tip_law()
        raise ValueError(
            f'{self._reference} with {self._path}: which of them governs the tool axis is machine data (MD21104); '
            'write ORIWKS with ORIVECT, or ORIMKS with ORIAXES'
        )

    def rotary_in(self, body):
        angles = {}

        def take(m):
            letter, direction, inside, plain = m[1], m[2], m[3], m[4]
            if letter in angles:
                raise ValueError('duplicate NC word')
            angles[letter] = (self._angle(inside if direction else plain), direction)
            return ' '

        pattern = rf'\b([{"".join(self.letters)}])\s*=\s*(?:(ACP|ACN|DC)\(({_NUMBER})\)|({_NUMBER}))'
        rest = re.sub(pattern, take, body)
        if re.search(rf'(?<![A-Z])[{"".join(self.letters)}]\s*[0-9.+-]', rest):
            raise ValueError('a rotary position is written with "=" on this control')
        return rest, angles

    def mode_block(self, body, context):
        if body == 'G601':
            self._window = True
            return []
        if body == 'CFTCP':
            self._centre_feed = True
            return []
        if body in ('ORIWKS', 'ORIMKS'):
            self._reference = body
            return []
        if body in ('ORIVECT', 'ORIAXES', 'ORIAXESFR'):
            if body == 'ORIAXESFR' and not self.rw.option('oriaxesfr'):
                raise ValueError('ORIAXESFR is not declared for this software')
            self._path = body
            return []
        if body.startswith('CYCLE800'):
            return self._swivel(body)
        if body == 'TRAORI':
            self._needs_length()
            self.enter_mode('tool_centre_point', comp='tool')
            return []
        match = re.fullmatch(rf'TRACYL\(({_NUMBER})\)', body)
        if match:
            self._needs_length()
            _wrapped(self.kin)
            radius = float(match[1]) * self.units / 2
            self.enter_mode('cylindrical', comp='z', unstated='')
            self.start_cylinder(0, radius, 'Y', degrees=False)
            return []
        if body == 'TRANSMIT':
            self._needs_length()
            self.enter_mode('polar', comp='z', unstated='')
            self.start_face(
                'Y',
                sense=self.rw.declared('polar_sense', 'MD24910'),
                x_radius=True,
                second_radius=True,
                zero_deg=self.rw.declared('polar_zero_deg', 'MD24900'),
            )
            return []
        if body == 'TRAFOOF':
            if self.mode not in ('tool_centre_point', 'cylindrical', 'polar'):
                raise ValueError('TRAFOOF ends a transformation, and none is active')
            self._reference = self._path = None
            # "deactivates all active transformations and frames".
            self.leave_mode(comp='z', keep_offset=False)
            return []
        match = re.fullmatch(r'G0 SUPA (.+) D0', body)
        if match:
            if self.mode in ('tool_centre_point', 'cylindrical', 'polar'):
                raise ValueError('SUPA is read here only with no transformation active')
            tokens = re.findall(rf'([XYZ])({_NUMBER})', match[1])
            if ' '.join(a + v for a, v in tokens) != match[1]:
                raise ValueError('unsupported NC syntax')
            out = self.straight(True, True, self._values(tokens), {}, context)
            self.comp, self.length = 'off', None
            self._place()
            return out
        if 'SUPA' in body:
            raise ValueError('SUPA is read here as G0 SUPA with X, Y, Z and D0')
        return None

    def _needs_length(self):
        self.validate_initialized()
        if self.comp == 'off':
            raise ValueError('a tool edge D must be active before a transformation or a swivel')

    def straight(self, rapid, machine, values, angles, context):
        if self.mode == 'cylindrical' and not machine:
            # X is the distance from the table's axis, Z the place along it.
            k, up = _wrapped(self.kin)
            names = self.machine.dialect.axes
            renamed = {'X': names[up], 'Z': names[k], 'Y': _ROUND}
            values = {renamed.get(w, w): v for w, v in values.items()}
        before = tuple(self.rot)
        out = super().straight(rapid, machine, values, angles, context)
        if self.mode == 'tool_centre_point' and angles and self._path == 'ORIAXES' and None not in before:
            self._shorter_way(before)
        return out

    def unwrap(self, given, values, angles):
        if angles:
            raise ValueError('NC rotary word inside the cylinder mode, which writes the axis as a length')
        w = self.wrap
        value = values.pop(_ROUND, None)
        if value is None:
            return given, {}
        turned = math.degrees(value * self.units / w['radius'])
        return given, {self.letters[w['joint']]: (w['zero'] + w['sign'] * turned, None)}

    def _shorter_way(self, before):
        """ORIAXES runs "via the shortest path" (SONE, p. 672), even to the other pair of angles that points the tool
        the same way: only a block whose own angles are the nearest is what it says."""
        _, axis = self.kin.pose((0.0, 0.0, 0.0), self.rot, 0.0)

        def way(rotary):
            return max(
                abs((a - b + 180) % 360 - 180) if j.wraps else abs(a - b)
                for j, a, b in zip(self.kin.joints, rotary, before)
            )

        own = max(abs(a - b) for a, b in zip(self.rot, before))
        if any(way(s.rotary_deg) < own - 1e-6 for s in self.kin.reach(axis, before)):
            raise ValueError(
                'ORIAXES takes the shortest way, and another pair of angles is nearer than the programmed one: this '
                'pass needs ORIAXESFR'
            )

    def _swivel(self, body):
        match = _CYCLE800.fullmatch(body)
        if match is None:
            raise ValueError('CYCLE800 stands alone in its block')
        if not match[1].strip():
            if self.mode == 'plane':
                self.leave_mode(comp=self.comp if self.comp == 'off' else 'z')
            elif self.mode != 'joints':
                raise ValueError('CYCLE800() inside a transformation')
            return []
        fields = [f.strip() for f in match[1].split(',')]
        if len(fields) != 16 or fields[1] != f'"{self.rw.option("swivel_record")}"'.upper():
            raise ValueError('CYCLE800 needs its 16 parameters and the declared data record')
        numbers = [0.0 if k == 1 else float(f) for k, f in enumerate(fields)]
        retract, _, state, order, *rest = numbers
        origin, angles, after = rest[0:3], rest[3:6], rest[6:9]
        direction, step, display = rest[9:12]
        if (retract, state, order, step, display) != (0, 0, _MODE_XYZ, 0, 1) or any(after):
            raise ValueError(
                'CYCLE800 is read here as a new swivel without retraction, axis by axis X Y Z (_MODE 57), turning '
                'about the reference point before rotation'
            )
        if direction not in (-1, 1):
            raise ValueError('CYCLE800 _DIR is -1 or 1')
        a, b, c = angles
        if abs(a) > 180 or abs(b) > 90 or abs(c) > 180:
            raise ValueError('CYCLE800 angles are within 180, 90 and 180 degrees')
        self._needs_length()
        if self.offset is None:
            raise ValueError('CYCLE800 needs an active work offset')
        columns = _swivel_columns(*(math.radians(v) for v in angles))
        normal = _components(_part_axes(self.kin), columns[2])
        _, axis = self.kin.pose((0.0, 0.0, 0.0), self.rot, 0.0)
        if math.degrees(_between(axis, normal)) > self.rw.axis_tolerance_deg:
            raise ValueError(
                'CYCLE800 would turn the rotary axes here: they are positioned before it, with the spindle clear'
            )
        # The control computes both pairs of angles and takes the lower or the
        # higher value of its reference axis; that must be where the axes
        # stand.
        i = self.letters.index(self.rw.option('swivel_reference'))
        now, found = _reference_values(self.kin, i, normal, tuple(self.rot))
        wanted = min(found) if direction == -1 else max(found)
        if abs(wanted - now) > self.rw.axis_tolerance_deg:
            raise ValueError(
                f'CYCLE800 with _DIR {direction:g} takes {self.letters[i]} {wanted:g}, and the axis stands at '
                f'{now:g}: it would turn there'
            )
        self.plane_frame = (tuple(v * self.units for v in origin), columns)
        self.enter_mode('plane', comp='tool', keep_offset=True)
        return []
