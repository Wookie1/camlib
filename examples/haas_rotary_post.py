"""Haas NGC mills with rotary axes: explicit positions, G254, G268, G234 and G107. See docs/haas-rotary-post.md.

The three-axis language, its settings and its checks are examples/haas_ngc_post.py. The rotary words are from the Mill
Operator's Manual 2020 and 96-8210 rev. T (March 2023) and the UMC supplement (2020), as quoted with pages in
docs/multi-axis-controllers.md, section 3. No controller connection or machine qualification.
"""

from dataclasses import replace
import math
import re

from haas_ngc_post import HaasNGCDecoder, HaasNGCPost
import haas_ngc_post
from camlib.kinematics import _apply, _matrix, _unit
from camlib.motion import WorkFrame
from camlib.multiaxis_post import RotaryDecoder, RotaryPost
from camlib.post import RotaryWords

_WORD = re.compile(r'([A-Z])\s*([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))')
# "maximum G93 F value of 45000" (Mill Operator's Manual 2020, p. 244).
_LARGEST_INVERSE_F = 45000


def rotary_words(
    kinematics,
    *,
    decimals,
    axis_tolerance_deg,
    modes,
    inverse_time_decimals,
    plane_function=None,
    b_offset_is_zero=False,
    cylinder=None,
):
    """What a program needs to know of the machine.

    ``plane_function``: ``'G254'`` (dynamic work offset: tables only) or ``'G268'`` (tilted plane with its angles).
    ``b_offset_is_zero``: "The B-Axis value of the work offset you use with G254 MUST be zero". ``cylinder`` =
    dict(sense, zero_deg): which way a positive word turns the axis under G107, and its angle at zero, which the manual
    does not say.
    """
    head = [j.word for j in kinematics.joints if j.side == 'head']
    settings = {}
    if 'plane' in modes:
        if plane_function not in ('G254', 'G268'):
            raise ValueError("the plane mode needs plane_function 'G254' or 'G268'")
        if plane_function == 'G254' and head:
            raise ValueError(f'G254 follows the table; {head[0]} turns the head: use G268')
        if plane_function == 'G254' and b_offset_is_zero is not True:
            raise ValueError(
                'the B value of the work offset used with G254 must be zero (UMC supplement 2020, p. 21): set it '
                'so and declare b_offset_is_zero=True'
            )
        settings['plane_function'] = plane_function
    if 'cylindrical' in modes:
        c = cylinder or {}
        if c.get('sense') not in (1, -1) or 'zero_deg' not in c:
            raise ValueError(
                'cylinder needs sense (1 or -1) and zero_deg: the manual does not say which way a positive G107 word '
                'turns the axis. Prove it on the machine'
            )
        settings.update(cylinder_sense=c['sense'], cylinder_zero_deg=float(c['zero_deg']))
    if 'polar' in modes:
        raise ValueError('G112 is a lathe code: a Haas mill has no polar mode')
    tip = 'tool_centre_point' in modes
    return RotaryWords(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        # The manual's own C960. turns 960 degrees.
        reading='linear',
        modes=modes,
        # "the axes arrive at the programmed position at different times"
        # (Mill Operator's Manual 2020, p. 244).
        rapids='independent',
        # How the tool axis runs inside a G234 block is not stated; the
        # program gives rotary angles, and linear joints are the law with the
        # larger deviation (docs/multi-axis.md, 13, Q2).
        tool_centre_law='joints' if tip else None,
        # "The rotary axes must be at 0 before commanding G234" (96-8210 rev.
        # T, p. 395; not in the UMC section): it holds on every machine.
        tool_centre_at_zero=tip,
        # "G93 inverse time feed mode must be in effect for simultaneous 4- or
        # 5-axis motion"; what F in G94 means under G234 is not stated.
        inverse_time='minutes',
        inverse_time_max=_LARGEST_INVERSE_F,
        inverse_time_decimals=inverse_time_decimals,
        control=settings,
    )


def define_machine(name, tools, kinematics, words, **settings):
    """``haas_ngc_post.define_machine`` for a machine with rotary axes."""
    machine = haas_ngc_post.define_machine(name, tools, work_to_machine=WorkFrame(), **settings)
    return replace(machine, kinematics=kinematics, dialect=replace(machine.dialect, rotary_words=words))


def _table_axis(kinematics):
    """The machine axis (0 or 1) the wrapped joint turns about, for G107."""
    j = kinematics.joints[0]
    u = _unit(j.axis)
    k = max(range(3), key=lambda i: abs(u[i]))
    if len(kinematics.joints) != 1 or j.side != 'work' or k == 2 or abs(abs(u[k]) - 1) > 1e-9:
        raise ValueError('G107 is posted for one rotary table along machine X or Y')
    return k


class HaasRotaryPost(RotaryPost, HaasNGCPost):
    version = 'haas-ngc-rotary-1'
    decimal_point = True
    # "The program should specify the X- and Y-Axis position in one block and
    # the Z-Axis position in a separate block" (UMC supplement, p. 21).
    states_xy_then_z = True

    def enter_mode(self, e):
        if e.mode == 'tool_centre_point':
            # It "cancels G43"; the H is on its own block (96-8210 rev. T, pp.
            # 399-400).
            self.emit('G234', f'H{e.register}')
            return
        if e.mode == 'cylindrical':
            k = _table_axis(self.machine.kinematics)
            letter = 'XY'[1 - k]
            self.cylinder = dict(letter=letter, radius=e.cylinder_radius_mm, degrees=False, axes=(k, 2))
            unit = 25.4 if self.machine.output_units == 'inch' else 1
            radius = self.fixed(e.cylinder_radius_mm / unit, self.machine.decimals)[0]
            self.emit(f'G107 {self.letters[0]}0. {letter}0. R{radius}')
            return
        if not getattr(self, '_length_in_force', False):
            self.length_on(e.register)
            self._length_in_force = True
        if e.mode == 'plane':
            # "All rotary motion must be complete before G254 is commanded";
            # "Before activating G268, G43 ... must be activated".
            if self.rw.option('plane_function') == 'G254':
                self.emit('G254')
            else:
                self.emit('G268', *self.words(('X', 'Y', 'Z'), list(e.origin)), *self._angles(e.columns), 'Q123')

    def on_tool_change(self, event):
        self._length_in_force = False
        super().on_tool_change(event)

    def _angles(self, columns):
        """I, J, K of Q123: X first, then Y, then Z, each about the work offset's own axis: Rz(K) Ry(J) Rx(I)."""
        x, y, z = columns
        j = math.asin(max(-1.0, min(1.0, -x[2])))
        if abs(x[2]) > 1 - 1e-12:
            i, k = math.atan2(-z[1], y[1]), 0.0
        else:
            i, k = math.atan2(y[2], z[2]), math.atan2(x[1], x[0])
        return [
            letter + self.fixed(math.degrees(v), self.rw.decimals)[0] for letter, v in zip(('I', 'J', 'K'), (i, j, k))
        ]

    def leave_mode(self, mode, control_words):
        if mode == 'plane':
            self.emit('G255' if self.rw.option('plane_function') == 'G254' else 'G269')
        elif mode == 'tool_centre_point':
            self.emit('G49')
            self._length_in_force = False
        else:
            self.emit('G107')


class HaasRotaryDecoder(RotaryDecoder, HaasNGCDecoder):
    version = 'haas-ngc-rotary-nominal-1'

    def check_number(self, word, text):
        if '.' not in text and float(text) != 0:
            raise ValueError('Haas nonzero dimensional words need explicit decimal points (Settings77/162)')

    def _angle(self, text):
        self.check_number('rotary', text)
        return super()._angle(text)

    def _other(self, line, context, codes=()):
        out = super()._other(line, context, codes)
        if self.end_seen:
            # M30 here; the program is closed by its last percent sign.
            self.check_end()
        return out

    def _length(self, number):
        if self.machine.h_t_agreement and (self.active is None or number != self.active.number):
            raise ValueError('Haas Setting15 T/H disagreement')
        return super()._length(number)

    def mode_block(self, body, context):
        tokens = _WORD.findall(body)
        if _WORD.sub('', body).strip() or not tokens or tokens[0][0] != 'G':
            return None
        g = float(tokens[0][1])
        rest = tokens[1:]
        if g not in (17, 18, 19, 43, 49, 107, 234, 253, 254, 255, 268, 269):
            return None
        if g in (234, 254, 255, 268, 269, 107):
            self.validate_initialized()
        values = {}
        for w, v in rest:
            if w in values:
                raise ValueError('unsupported/duplicate Haas words')
            values[w] = v
        if g in (17, 18, 19):
            if self.mode == 'plane' and not self.table_plane:
                raise ValueError('G17 to G19 share G268\'s group: what they do inside it is not stated')
            return None
        if g == 43:
            if self.mode == 'tool_centre_point':
                raise ValueError('G43 cancels G234: leave the tool centre point mode with G49')
            return None
        if g == 49:
            if self.mode != 'tool_centre_point':
                return None
            if rest:
                raise ValueError('G49 stands alone')
            self.leave_mode(comp='off')
            self.ready.add('length')
            return []
        if g == 234:
            if set(values) != {'H'} or float(values['H']) != int(float(values['H'])):
                raise ValueError('G234 needs its H, alone in the block')
            if self.offset is None:
                raise ValueError('G234 needs an active work offset')
            if self.table_plane or self.mode != 'joints':
                raise ValueError('G234 cannot be used at the same time as G254 or another mode')
            self.enter_mode('tool_centre_point', keep_offset=True)
            self._length(int(float(values['H'])))
            return []
        if g == 253:
            raise ValueError('G253 does not say which way it turns the axes: position them before G268')
        if g == 254:
            if rest or self.offset is None or self.comp != 'z':
                raise ValueError('G254 stands alone, after the work offset and the length offset')
            if self.rw.option('plane_function') != 'G254' or any(j.side == 'head' for j in self.kin.joints):
                raise ValueError('G254 is not declared for this machine')
            self.table_plane = True
            self.enter_mode('plane', comp='z', keep_offset=True)
            return []
        if g == 255:
            if rest or not self.table_plane:
                raise ValueError('G255 cancels G254, which is not active')
            self.leave_mode(comp='z')
            return []
        if g == 268:
            return self._feature(values)
        if g == 269:
            if rest or self.mode != 'plane' or self.table_plane:
                raise ValueError('G269 cancels G268, which is not active')
            self.leave_mode(comp='z')
            return []
        return self._cylinder(values)

    def _feature(self, values):
        if set(values) != {'X', 'Y', 'Z', 'I', 'J', 'K', 'Q'}:
            raise ValueError('G268 is read here with X Y Z, I J K and its order Q')
        if self.comp != 'z' or self.offset is None:
            raise ValueError('G268 needs G43 and a work offset before it')
        if self.rw.option('plane_function') != 'G268':
            raise ValueError('G268 is not declared for this machine')
        for w, v in values.items():
            if w != 'Q':
                self.check_number(w, v)
        order = values['Q'].partition('.')[0]
        if sorted(order) != ['1', '2', '3']:
            raise ValueError('G268 Q names each of the axes 1, 2 and 3 once')
        turns = {str(k + 1): math.radians(float(values[w])) for k, w in enumerate('IJK')}
        columns = []
        for i in range(3):
            v = [float(i == k) for k in range(3)]
            # "Q123 rotates about X, then Y, then Z", each about the working
            # coordinate system's own axis.
            for axis in order:
                u = tuple(float(k == int(axis) - 1) for k in range(3))
                v = _apply(_matrix(u, turns[axis]), v)
            columns.append(tuple(v))
        self.plane_frame = (tuple(float(values[w]) * self.units for w in 'XYZ'), tuple(columns))
        # G268 turns no axis: the tool must already stand along the plane.
        axes = (self.kin.part_to_machine.x, self.kin.part_to_machine.y, self.kin.part_to_machine.z)
        normal = tuple(sum(a * b for a, b in zip(e, columns[2])) for e in axes)
        _, axis = self.kin.pose((0.0, 0.0, 0.0), self.rot, 0.0)
        if math.degrees(math.dist(axis, normal)) > self.rw.axis_tolerance_deg:
            raise ValueError('G268 names a plane the tool does not stand square to: position the rotary axes first')
        self.enter_mode('plane', comp='tool', keep_offset=True)
        return []

    def _cylinder(self, values):
        if not values:
            if self.mode != 'cylindrical':
                raise ValueError('G107 cancels a mode that is not active')
            self.leave_mode(comp='z')
            return []
        letter = 'XY'[1 - _table_axis(self.kin)]
        joint = self.letters[0]
        if set(values) != {joint, letter, 'R'} or float(values[joint]) != 0 or float(values[letter]) != 0:
            raise ValueError(f'G107 is read here as G107 {joint}0. {letter}0. R')
        self.enter_mode('cylindrical', comp=self.comp, keep_offset=True, unstated='')
        self.start_cylinder(0, float(values['R']) * self.units, letter, degrees=False)
        return []
