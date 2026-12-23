"""Centroid CNC12 mills with rotary axes: explicit positions and G43.4. See docs/centroid-rotary-post.md.

The three-axis language is examples/centroid_post.py. The rotary words are from the Milling Machine Operators Manual,
CNC12 v5.42+, as quoted with pages in docs/multi-axis-controllers.md, section 5. No controller connection or machine
qualification.
"""

from dataclasses import replace
import re

import centroid_post
from centroid_post import CentroidDecoder, CentroidPost
from camlib.motion import WorkFrame
from camlib.multiaxis_post import RotaryDecoder, RotaryPost
from camlib.post import RotaryWords

_WORD = re.compile(r'([A-Z])\s*([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))')


def rotary_words(
    kinematics,
    *,
    decimals,
    axis_tolerance_deg,
    modes,
    inverse_time,
    inverse_time_max,
    inverse_time_decimals,
    smoothing_off,
    short_move_merging_off,
    twcs_off,
    words_turn_with_table=None,
):
    """What a program needs to know of the machine.

    ``inverse_time``: ``'minutes'``, or ``'seconds'`` with bit 3 of parameter 56 set. ``smoothing_off``: parameter 220
    is not 1, so G93.1 does not replace the program's times. ``short_move_merging_off``: parameter 86 is 0.
    ``twcs_off``: the work offset used says TWCS=No. ``words_turn_with_table``: with G43.4 and a rotary table, that
    X Y Z turn with it; the manual does not say, so prove it on the machine.
    """
    if not (smoothing_off is True and short_move_merging_off is True and twcs_off is True):
        raise ValueError(
            'declare smoothing_off (parameter 220), short_move_merging_off (parameter 86 = 0) and twcs_off (TWCS=No '
            'for the work offset): each changes what the program\'s blocks do'
        )
    if set(modes) - {'joints', 'tool_centre_point'}:
        raise ValueError(
            'CNC12 has no cylinder or polar mode on a mill, and where G68.1 puts the plane\'s origin is not stated: '
            'post in the joints or the tool_centre_point mode'
        )
    tip = 'tool_centre_point' in modes
    if tip and any(j.side == 'work' for j in kinematics.joints) and words_turn_with_table is not True:
        raise ValueError(
            'the manual does not say whether G43.4 positions turn with a rotary table: prove it on the machine and '
            'declare words_turn_with_table=True, or post in the joints mode'
        )
    return RotaryWords(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        # Only the display has a wrap-around setting; no rule for a shorter
        # way is given (docs/multi-axis-controllers.md, section 5).
        reading='linear',
        modes=modes,
        rapids='independent',
        # "the tip of the tool moves in a straight line" (p. 250); how the
        # tool axis runs is not stated. Linear joints is the law with the
        # larger deviation (docs/multi-axis.md, 13, Q2).
        tool_centre_law='joints' if tip else None,
        inverse_time=inverse_time,
        inverse_time_max=inverse_time_max,
        inverse_time_decimals=inverse_time_decimals,
    )


def define_machine(name, tools, kinematics, words, **settings):
    """``centroid_post.define_machine`` for a machine with rotary axes."""
    machine = centroid_post.define_machine(name, tools, work_to_machine=WorkFrame(), **settings)
    return replace(machine, kinematics=kinematics, dialect=replace(machine.dialect, rotary_words=words))


class CentroidRotaryPost(RotaryPost, CentroidPost):
    version = 'centroid-cnc12-rotary-1'
    # Whether G53 leaves a length offset out is not stated: it is cancelled
    # first.
    cancels_length = True

    def on_machine_move(self, axes, values):
        # "a one shot code that performs a rapid traverse using machine
        # coordinates" (p. 251).
        self.emit('G53', *self.words([self.machine.dialect.axes[i] for i in axes], values))

    def enter_mode(self, e):
        self.emit('G43' if e.mode == 'joints' else 'G43.4', f'H{e.register}')

    def leave_mode(self, mode, control_words):
        self.emit('G49')


class CentroidRotaryDecoder(RotaryDecoder, CentroidDecoder):
    version = 'centroid-cnc12-rotary-nominal-1'

    def mode_block(self, body, context):
        tokens = _WORD.findall(body)
        if _WORD.sub('', body).strip() or not tokens or tokens[0][0] != 'G':
            return None
        g = float(tokens[0][1])
        if g == 53:
            rest = tokens[1:]
            if self.mode != 'joints' or any(w == 'G' for w, _ in rest):
                raise ValueError('G53 is written alone with its axes, outside G43.4')
            if self.comp != 'off':
                raise ValueError('cancel the length offset (G49) before G53')
            return self.straight(True, True, self._values(rest), {}, context)
        if g == 43.4:
            values = {w: v for w, v in tokens[1:]}
            if len(tokens) != 2 or 'H' not in values or float(values['H']) != int(float(values['H'])):
                raise ValueError('G43.4 is written alone with its H')
            self.validate_initialized()
            self.enter_mode('tool_centre_point', keep_offset=True)
            self._length(int(float(values['H'])))
            return []
        if g == 49 and self.mode == 'tool_centre_point':
            if len(tokens) != 1:
                raise ValueError('G49 stands alone')
            self.leave_mode(comp='off')
            self.ready.add('length')
            return []
        return None

    def straight(self, rapid, machine, values, angles, context):
        if rapid and self.mode == 'tool_centre_point' and not machine:
            # "any feed move (G1)": rapids are not described (p. 250).
            raise ValueError('G43.4 is described for G1 only: write traverses as feed moves')
        return super().straight(rapid, machine, values, angles, context)
