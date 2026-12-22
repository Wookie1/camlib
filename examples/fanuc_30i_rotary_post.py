"""FANUC 30i/31i/32i-MODEL B (and the tilted plane of 0i-MODEL F) with rotary axes. See docs/fanuc-rotary-post.md.

Every word is from FANUC's operator's manuals B-64484EN/03 ("F30" below) and B-64604EN-2/01 ("F0F-M"), as quoted with
pages in docs/multi-axis-controllers.md, section 1. The parameters a control needs are declared, never assumed; no
controller connection or machine qualification.
"""

import math
import re

from camlib.kinematics import _apply, _dot, _matrix, _unit
from camlib.motion import WorkFrame
from camlib.multiaxis_post import RotaryDecoder, RotaryPost, _between, _components
from camlib.post import GCodeDialect, GCodePost, Machine, NativeGCodeDecoder, RotaryWords

_WORD = re.compile(r'([A-Z])\s*([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))')
# The direction words of G68.2 P3 are lengths of any size: written this long,
# their last decimal turns the plane by less than a millionth of a radian.
_VECTOR = 1000.0


def rotary_words(
    kinematics,
    *,
    control,
    decimals,
    axis_tolerance_deg,
    modes,
    linear_rapids,
    roll_over,
    inverse_time_max=None,
    inverse_time_decimals=None,
    rotary_feed_as_distance=False,
    tool_centre=None,
    plane=None,
    cylinder=None,
    polar=None,
):
    """What a program needs from the control's parameters.

    ``control``: ``'30i-B'`` or ``'0i-F'`` (whose manual, edition /01, lists no G43.4, G43.5 or G12.1 for a machining
    centre). ``linear_rapids``: LRP, bit 1 of parameter 1401 = 1. ``roll_over``: for each rotary joint, ``False`` for
    ROA (1008#0) = 0, ``True`` for ROA = 1 with RAB (1008#1) = 0 and RAA (1007#3) = 0, "the direction in which the
    distance to the target is shorter"; what a signed word means with RAB = 1 is not stated in full, so such an axis
    is not posted. ``rotary_feed_as_distance``: RFD, 1408#0 = 1.

    ``tool_centre`` = dict(posture_control, deviation_mm, wkp, inz, trc, adx, tit, high_speed_smooth): the posture
    control option (P1); parameter 19752 with CRS (19746#6) = 1; WKP 19696#5; INZ 19754#5; TRC 11260#7; ADX 11268#0;
    TIT 19605#7, asked of a machine with a rotary axis in the head; whether the high-speed smooth option is fitted (L0
    is then written). ``plane`` = dict(cfw): CFW 11221#4. ``cylinder`` = dict(distance_words): DTO 3454#2.
    ``polar`` = dict(x, second, sense): X and C each ``'radius'`` or ``'diameter'`` inside G12.1, where FANUC's manuals
    disagree (docs/multi-axis-controllers.md, 1.13), and which way a positive C word points on the face.
    """
    if control not in ('30i-B', '0i-F'):
        raise ValueError("control must be '30i-B' or '0i-F'")
    if control == '0i-F' and {'tool_centre_point', 'polar'} & set(modes):
        raise ValueError(
            'the 0i-MODEL F machining centre manual (B-64604EN-2/01) has no G43.4, G43.5 or G12.1: post in the plane, '
            'the cylinder or explicit rotary positions'
        )
    if len(roll_over) != len(kinematics.joints) or any(type(v) is not bool for v in roll_over):
        raise ValueError('roll_over needs True or False for each rotary joint (parameter 1008 bit 0, ROA)')
    head = any(j.side == 'head' for j in kinematics.joints)
    table = any(j.side == 'work' for j in kinematics.joints)
    settings = dict(control=control)
    law, deviation, rapids_on_line, per_tip = None, 0.0, False, False
    if 'tool_centre_point' in modes:
        t = tool_centre or {}
        missing = {'posture_control', 'deviation_mm', 'wkp', 'inz', 'trc', 'adx', 'high_speed_smooth'} - set(t)
        if missing:
            raise ValueError(f'tool_centre needs the control\'s settings for {", ".join(sorted(missing))}')
        if t['deviation_mm'] is None:
            raise ValueError(
                'with CRS (parameter 19746#6) = 0 the manual bounds nothing: the tool "possibly" travels "on an '
                'inadequate path" (F30, p. 703). Set CRS = 1 and declare parameter 19752 as deviation_mm'
            )
        if t['adx']:
            raise ValueError('with ADX (11268#0) = 1 F counts degrees as millimetres (F30, p. 720): set it to 0')
        if head and inverse_time_max is not None and t.get('tit') != 0:
            raise ValueError(
                'on a machine with a rotary axis in the head, G93 inside G43.4 needs TIT (parameter 19605#7) = 0: '
                'with 1 the control leaves tool centre point control without an alarm (F30, pp. 706, 2101). Declare '
                'tit=0 when it is set so, or leave inverse_time_max out'
            )
        law = 'great_circle' if t['posture_control'] else 'joints'
        deviation = float(t['deviation_mm'])
        # "Linear rapid traverse ... must be set" (F30, p. 702); with TRC = 1
        # the rapid's control point, not its tip, runs straight (p. 709).
        rapids_on_line = bool(linear_rapids) and not t['trc']
        per_tip = True
        settings.update(
            wkp=int(t['wkp']), inz=int(t['inz']), high_speed_smooth=bool(t['high_speed_smooth']), tit=t.get('tit')
        )
    if 'plane' in modes:
        if plane is None or 'cfw' not in plane:
            raise ValueError('plane needs the control\'s setting for cfw (parameter 11221#4)')
        settings['cfw'] = int(plane['cfw'])
    if 'cylindrical' in modes:
        if cylinder is None or 'distance_words' not in cylinder:
            raise ValueError('cylinder needs distance_words (DTO, parameter 3454#2)')
        # "A feedrate specified in the cylindrical interpolation mode is the
        # feedrate on the circumference" (F30, p. 66).
        settings.update(cylinder_distance=bool(cylinder['distance_words']), cylinder_feed='surface')
        settings.update(cylinder_sense=1, cylinder_zero_deg=0.0)
    if 'polar' in modes:
        p = polar or {}
        if p.get('x') not in ('radius', 'diameter') or p.get('second') not in ('radius', 'diameter'):
            raise ValueError(
                "polar needs x and second, each 'radius' or 'diameter': FANUC's manuals disagree on what X is inside "
                'G12.1, and a wrong one halves or doubles the figure. Prove it on the machine'
            )
        if p.get('sense') not in (1, -1):
            raise ValueError('polar needs sense, 1 or -1: which way a positive C word points is not stated')
        settings.update(polar_x=p['x'], polar_second=p['second'], polar_sense=p['sense'])
    if inverse_time_max is not None and inverse_time_max > 9999.999:
        raise ValueError('inverse time is F0.001 to F9999.999 on this control (F30, p. 132)')
    return RotaryWords(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        reading=tuple('shortest' if v else 'linear' for v in roll_over),
        modes=modes,
        rapids='linear' if linear_rapids else 'independent',
        tool_centre_law=law,
        tool_centre_deviation_mm=deviation,
        # With INZ = 0 the frame is tied to the table where it stands at the
        # start: "the position of the table rotation axis must be set to 0 at
        # the start" (F30, p. 696).
        tool_centre_at_zero=law is not None and not settings['inz'] and table,
        tool_centre_rapids=rapids_on_line,
        tool_centre_per_minute=per_tip,
        inverse_time=None if inverse_time_max is None else 'minutes',
        inverse_time_max=inverse_time_max,
        inverse_time_decimals=inverse_time_decimals,
        per_minute=None if rotary_feed_as_distance else 'root_sum',
        control=settings,
    )


def define_machine(name, tools, kinematics, words, *, m_codes=(), dwell_max_s=None, **settings):
    """A FANUC mill with rotary axes. ``m_codes`` replaces the usual M codes where the builder's differ
    (``{'flood': 'M50'}``); the rest are ``camlib.post.Machine`` settings."""
    commands = dict(
        center_incremental=None,
        rpm_mode=None,
        frame_reset='G52',
        exact_stop='G61',
        end='M30',
        tap_synchronized=None,
        dwell=None,
        bore_stop_cycle=None,
        peck_cycle=None,
        chip_break_cycle=None,
    )
    commands.update(dict(m_codes))
    dialect = GCodeDialect(
        fixed_modes=('center_incremental', 'rpm_mode'),
        # The tolerated difference of an arc's two radii is a parameter the
        # manual gives no value for: exact words only.
        radius_tolerance_mm=0,
        cycle_dwell_unit='ms',
        dwell_max_s=dwell_max_s,
        compensation_with_move=True,
        rotary_words=words,
    ).with_commands(**commands)
    return Machine(name, tools, dialect=dialect, kinematics=kinematics, work_to_machine=WorkFrame(), **settings)


class FanucRotaryPost(RotaryPost, GCodePost):
    version = 'fanuc-30i-rotary-1'
    decimal_point = True
    # "it is recommended to cancel tool length compensation mode before
    # executing the G53 ... commands" (F30, p. 300); G53 is an alarm inside
    # G43.4 (p. 736).
    leaves_before_retract = True
    cancels_length = True
    ends_without_length = True
    program_number = 1000

    def words(self, addresses, values, *, dimensional=True):
        words = super().words(addresses, values, dimensional=dimensional)
        return [w if '.' in w else w + '.' for w in words] if dimensional else words

    def on_begin(self, program):
        self.emit('%')
        self.emit(f'O{self.program_number:04d}')
        super().on_begin(program)
        self._lines = [('G52 X0. Y0. Z0.' if line == 'G52' else line) for line in self._lines]

    def on_length_off(self, control_words):
        # A bare G49 moves the machine by the offset unless TOS (parameter
        # 5006#6) = 1: with the control point's own position it stands still.
        self.still_block(('G49',), control_words)

    def tip_words(self, part, rotary_deg, gauge_length_mm):
        if not self.rw.option('wkp'):
            return super().tip_words(part, rotary_deg, gauge_length_mm)
        # WKP = 1: "the programming coordinate system does not rotate with
        # the rotation of the table" (F30, p. 695).
        kin = self.machine.kinematics
        q = kin.linear(part, tuple(rotary_deg), 0.0)
        o, g = kin.part_to_machine.origin_mm, _head_point(kin, rotary_deg)
        return tuple(a + b - c for a, b, c in zip(q, g, o))

    def enter_mode(self, e):
        length = f'H{e.register}'
        if e.mode == 'joints':
            # With the first position: a bare G43 is a move by the offset
            # (F0F-M, p. 187).
            self.prefix = ('G43', length)
            return
        if e.mode == 'plane':
            # Two vectors (F30, pp. 799-800): no angle, so none is rounded.
            x, _, z = e.columns
            self.emit(
                'G68.2 P3 Q1',
                *self.words(('X', 'Y', 'Z'), list(e.origin)),
                *self._vector(x),
            )
            self.emit('G68.2 P3 Q2', *self._vector(z))
            # Alone in its block. The joints already stand at the setup's
            # angles, so the control finds nothing to turn.
            self.emit('G53.1')
            self.prefix = ('G43', length)
            return
        if e.mode == 'tool_centre_point':
            posture = 'P1' if self.rw.tool_centre_law == 'great_circle' else 'P0'
            smooth = ('L0',) if self.rw.option('high_speed_smooth') else ()
            self.prefix = ('G43.4', length, posture, *smooth)
            return
        joint = self.letters[0]
        if e.mode == 'cylindrical':
            k = _axis_index(self.machine.kinematics.joints[0])
            self.cylinder = dict(
                letter=joint,
                radius=e.cylinder_radius_mm,
                degrees=not self.rw.option('cylinder_distance'),
                axes=(k, 2),
            )
            # It may not start in G00, and holds none.
            self.emit('G1', self.feed_word(self._mode_feed()))
            unit = 25.4 if self.machine.output_units == 'inch' else 1
            self.emit(f'G7.1 {joint}{self.fixed(e.cylinder_radius_mm / unit, self.machine.decimals)[0]}')
            return
        self.face_letter = joint
        self.emit('G1', self.feed_word(self._mode_feed()))
        self.emit('G12.1')

    def _mode_feed(self):
        m = self.machine
        return m.traverse_feed_mm_min or min(m.rapid_mm_min, m.max_feed_mm_min)

    def _vector(self, v):
        return [
            letter + self.fixed(_VECTOR * c, self.machine.decimals)[0] for letter, c in zip(('I', 'J', 'K'), v)
        ]

    def leave_mode(self, mode, control_words):
        if mode in ('plane', 'tool_centre_point'):
            self.on_length_off(control_words)
            if mode == 'plane':
                self.emit('G69')
        elif mode == 'cylindrical':
            self.emit(f'G7.1 {self.letters[0]}0.')
        else:
            self.emit('G13.1')

    def on_finish(self):
        # The length offset was cancelled with a position.
        d = self.machine.dialect
        if getattr(self, '_spindle_on', True) is not False:
            self.emit(d.code('spindle_off'))
        if getattr(self, '_coolant_mode', None) != 'off':
            self.emit(d.code('coolant_off'))
        self.emit(d.code('end'))
        self.emit('%')


def _axis_index(joint):
    """The machine axis a rotary joint turns about."""
    u = _unit(joint.axis)
    k = max(range(3), key=lambda i: abs(u[i]))
    if abs(abs(u[k]) - 1) > 1e-9 or k == 2:
        raise ValueError('cylindrical interpolation is posted for a rotary axis along machine X or Y')
    return k


def _head_point(kin, rotary_deg):
    """The gauge point with the head joints turned, the linear joints at zero."""
    p = list(kin.gauge_mm)
    for j, a in reversed([(j, a) for j, a in zip(kin.joints, rotary_deg) if j.side == 'head']):
        m = _matrix(_unit(j.axis), math.radians(a))
        p = [c + v for c, v in zip(j.point_mm, _apply(m, [x - c for x, c in zip(p, j.point_mm)]))]
    return p


class FanucRotaryDecoder(RotaryDecoder, NativeGCodeDecoder):
    """Reads the program back from its blocks alone, by the manual's rules."""

    version = 'fanuc-30i-rotary-nominal-1'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        self.opened = self.numbered = self.ending = False
        # Vectors of an unfinished G68.2 P3, and whether G53.1 has been read.
        self._first_vector = None
        self._aimed = False
        self._law = None
        self._rapid_modal = None

    def tip_law(self):
        return self._law or super().tip_law()

    def validate_initialized(self):
        super().validate_initialized()
        if not self.opened or not self.numbered:
            raise ValueError('the program starts with % and its O number')

    def check_number(self, word, text):
        # Without a decimal point the control may read least increments.
        if '.' not in text and float(text) != 0:
            raise ValueError(f'write {word}{text} with its decimal point')

    def _angle(self, text):
        self.check_number('rotary', text)
        return super()._angle(text)

    def read_line(self, line, context=None):
        body = line.partition(';')[0].strip().upper()
        if self.ending or not self.opened or body == '%' or not self.numbered:
            if body == '%' and not self.opened:
                self.opened = True
                return []
            if body == '%' and self.ending:
                self.ending, self.ended = False, True
                return []
            if self.opened and not self.numbered and re.fullmatch(r'O[0-9]{4,8}', body):
                self.numbered = True
                return []
            raise ValueError('a program is %, O number, blocks, M30, %')
        if body == 'G52 X0. Y0. Z0.':
            self.ready.add('frame_reset')
            self.hold_axes()
            return []
        out = super().read_line(line, context)
        if self.ended:
            self.ended, self.ending = False, True
        return out

    def straight(self, rapid, machine, values, angles, context):
        if machine:
            if self.mode != 'joints':
                raise ValueError('G53 is read here only outside the plane, tool centre point, cylinder and polar modes')
            if self.comp != 'off':
                raise ValueError('G53 cancels the length offset until H is read again: cancel it first (G49)')
        if rapid and self.mode in ('cylindrical', 'polar'):
            raise ValueError('G00 cannot be specified in the cylindrical or polar interpolation mode')
        out = super().straight(rapid, machine, values, angles, context)
        self._rapid_modal = rapid
        return out

    def _word_point(self, words):
        if self.mode == 'tool_centre_point' and self.rw.option('wkp'):
            # The words are the tip on the machine, from the work offset.
            o = self.kin.part_to_machine.origin_mm
            g = _head_point(self.kin, self.rot)
            q = tuple(w + a - b for w, a, b in zip(words, o, g))
            return self.kin.pose(q, self.rot, 0.0)[0]
        return super()._word_point(words)

    def words_at(self, q):
        if self.mode == 'tool_centre_point' and self.rw.option('wkp'):
            point, _ = self.kin.pose(q, self.rot, self._length_in_words())
            at_zero, _ = self.kin.pose((0.0, 0.0, 0.0), self.rot, 0.0)
            o, g = self.kin.part_to_machine.origin_mm, _head_point(self.kin, self.rot)
            q0 = _components(self._columns(), tuple(a - b for a, b in zip(point, at_zero)))
            return tuple(a + b - c for a, b, c in zip(q0, g, o))
        return super().words_at(q)

    def mode_block(self, body, context):
        tokens = _WORD.findall(body)
        gs = [float(v) for w, v in tokens if w == 'G']
        if _WORD.sub('', body).strip() or not gs:
            return None
        if self._first_vector is not None and gs != [68.2]:
            raise ValueError('G68.2 P3 Q1 and Q2 are consecutive blocks')
        values = {}
        for w, v in tokens:
            if w == 'G':
                continue
            if w in values:
                raise ValueError('duplicate NC word')
            values[w] = v
        alone = len(tokens) == 1
        number = {w: float(v) for w, v in values.items()}
        if 43.0 in gs or 43.4 in gs:
            return self._start_length(43.4 in gs, gs, values, context)
        if gs == [1.0] and set(values) == {'F'}:
            self._rapid_modal = False
            return []
        if 49.0 in gs and (len(gs) > 1 or self.comp != 'off'):
            position = {w: v for w, v in values.items() if w in 'XYZF'}
            if len(gs) != 2 or gs[0] not in (0.0, 1.0) or not {'X', 'Y', 'Z'} <= set(position) or values != position:
                raise ValueError(
                    'G49 moves the machine by the offset unless the block says where the control point goes: write it '
                    'with G0 or G1 and X Y Z'
                )
            if self.mode == 'tool_centre_point':
                self.leave_mode(comp='off')
            else:
                self.comp, self.length = 'off', None
                self.unstated = frozenset()
                self._place()
            self._law = None
            return self.straight(gs[0] == 0, False, self._values(position.items()), {}, context)
        if gs == [68.2]:
            return self._plane_block(values, number)
        if gs == [53.1]:
            if not alone or self.mode != 'plane' or self._aimed:
                raise ValueError('G53.1 stands alone in the block after G68.2')
            normal = _components(
                (self.kin.part_to_machine.x, self.kin.part_to_machine.y, self.kin.part_to_machine.z),
                self.plane_frame[1][2],
            )
            _, axis = self.kin.pose((0.0, 0.0, 0.0), self.rot, 0.0)
            gap = math.degrees(_between(axis, normal))
            if gap > self.rw.axis_tolerance_deg:
                raise ValueError(
                    f'G53.1 would turn the tool {gap:.4f} degrees here, with the spindle at the work: position the '
                    'rotary axes before G68.2'
                )
            if self.rw.option('cfw') and any(self.kin.reach(axis, tuple(self.rot))[0].free):
                raise ValueError(
                    'with CFW (parameter 11221#4) = 1 G53.1 turns the second rotary axis to line the plane up where '
                    'the tool axis leaves it free (F30, pp. 835-836): post this setup in explicit rotary positions'
                )
            self._aimed = True
            return []
        if gs == [69.0]:
            if not alone or self.mode != 'plane' or self.comp != 'off':
                raise ValueError('G69 cancels the tilted plane after G49')
            self._aimed = False
            self.leave_mode(comp='off')
            return []
        if gs in ([7.1], [107.0]):
            return self._cylinder_block(values, number)
        if gs in ([12.1], [112.0]):
            if not alone or self._rapid_modal is not False:
                raise ValueError('G12.1 stands alone, in G01')
            self.enter_mode('polar', comp=self.comp, keep_offset=True, unstated='')
            self.start_face(
                self.letters[0],
                sense=self.rw.declared('polar_sense', 'which way a positive C word points on the face'),
                x_radius=self.rw.option('polar_x') == 'radius',
                second_radius=self.rw.option('polar_second') == 'radius',
            )
            return []
        if gs in ([13.1], [113.0]):
            if not alone or self.mode != 'polar':
                raise ValueError('G13.1 stands alone and ends G12.1')
            self.leave_mode(comp='z')
            return []
        return None

    def rotary_in(self, body):
        if self.mode == 'polar' or self.mode == 'cylindrical' and self.rw.option('cylinder_distance'):
            # The rotary address names a length here: the face's second axis,
            # or (DTO = 1) a distance on the developed surface.
            return body, {}
        return super().rotary_in(body)

    def _start_length(self, tip, gs, values, context):
        if len(gs) != 2 or gs[0] not in (0.0, 1.0):
            raise ValueError('G43 is written in a block that says where the tool goes, with G0 or G1')
        allowed = {'X', 'Y', 'Z', 'F', 'H'} | ({'P', 'L'} if tip else set())
        if set(values) - allowed or not {'X', 'Y', 'Z', 'H'} <= set(values):
            raise ValueError('G43 needs H and X Y Z: without them it moves the machine by the offset')
        h = float(values['H'])
        if h != int(h) or self.active is None:
            raise ValueError('NC tool length without a tool, or H not a whole number')
        if tip:
            posture = float(values.get('P', 'nan'))
            if posture not in (0.0, 1.0):
                raise ValueError(
                    'G43.4 without P0 or P1: a parameter then decides how the tool axis moves (19604#0); P3 lets the '
                    'control move it within a tolerance of its own'
                )
            if 'L' in values and float(values['L']) != 0 or self.rw.option('high_speed_smooth') and 'L' not in values:
                raise ValueError('G43.4 needs L0 where the high-speed smooth option is fitted, and takes no other L')
            if posture == 1 and self.rw.tool_centre_law != 'great_circle':
                raise ValueError('G43.4 P1 needs the tool posture control option, which is not declared')
            self.enter_mode('tool_centre_point', keep_offset=True)
            self._law = 'great_circle' if posture == 1 else 'tip_line'
        elif self.mode == 'plane':
            if not self._aimed:
                raise ValueError('G43 in the tilted plane is read after G53.1')
        elif self.mode != 'joints':
            raise ValueError(f'G43 inside the {self.mode} mode')
        self._length(int(h))
        position = [(w, v) for w, v in values.items() if w in 'XYZF']
        return self.straight(gs[0] == 0, False, self._values(position), {}, context)

    def _plane_block(self, values, number):
        q = number.get('Q')
        if number.get('P') != 3 or q not in (1.0, 2.0):
            raise ValueError('G68.2 is read here in its two-vector form, P3 Q1 and P3 Q2')
        vector = tuple(number.get(w, 0.0) for w in 'IJK')
        size = math.sqrt(_dot(vector, vector))
        if size == 0:
            raise ValueError('G68.2 P3 with a zero vector')
        vector = tuple(c / size for c in vector)
        if q == 1:
            if self._first_vector is not None or self.mode != 'joints' or self.comp != 'off':
                raise ValueError('G68.2 starts with the length offset, cycles and other modes cancelled')
            if set(values) != {'P', 'Q', 'X', 'Y', 'Z', 'I', 'J', 'K'}:
                raise ValueError('G68.2 P3 Q1 needs the origin X Y Z and the direction I J K')
            if self.offset is None:
                raise ValueError('G68.2 before the work offset is selected')
            origin = tuple(number[w] * self.units for w in 'XYZ')
            self._first_vector = (origin, vector)
            return []
        if self._first_vector is None or set(values) != {'P', 'Q', 'I', 'J', 'K'}:
            raise ValueError('G68.2 P3 Q2 follows Q1 with the direction I J K alone')
        (origin, x), self._first_vector = self._first_vector, None
        # "more than 5 degrees off square ... is PS5457"; X is kept, Z is the
        # part of the second vector normal to it (F30, pp. 799-800).
        off = _dot(x, vector)
        if abs(math.degrees(math.asin(max(-1.0, min(1.0, off))))) > 5:
            raise ValueError('G68.2 P3 vectors are more than 5 degrees off square')
        z = tuple(_unit([a - off * b for a, b in zip(vector, x)]))
        y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
        self.plane_frame = (origin, (x, y, z))
        self._aimed = False
        self.enter_mode('plane', keep_offset=True)
        return []

    def _cylinder_block(self, values, number):
        letter = self.letters[0]
        if set(values) != {letter}:
            raise ValueError('G7.1 stands alone with the rotary address and the radius')
        if number[letter] == 0:
            if self.mode != 'cylindrical':
                raise ValueError('G7.1 cancels a mode that is not active')
            self.leave_mode(comp='z')
            return []
        if self._rapid_modal is not False:
            raise ValueError('G7.1 cannot be specified in the positioning mode (G00)')
        self.enter_mode('cylindrical', comp=self.comp, keep_offset=True, unstated='')
        self.start_cylinder(
            0, number[letter] * self.units, letter, degrees=not self.rw.option('cylinder_distance')
        )
        return []
