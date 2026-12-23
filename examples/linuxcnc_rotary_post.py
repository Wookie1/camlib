"""LinuxCNC 2.9 with rotary axes: explicit positions, and the tool centre point through its switchable kinematics. See
docs/linuxcnc-rotary-post.md.

The post and decoder are camlib's own (``camlib.multiaxis_post.RotaryGCodePost``); this file declares the machine. What
the words mean was read in LinuxCNC's source and documentation at commit 401819e, as quoted in
docs/multi-axis-controllers.md, section 4. No controller connection or machine qualification.

The interpreter has no M10 or M11 (src/emc/rs274ngc/interp_array.cc, _ems): a rotary axis's brake is a digital output,
``RotaryJoint(clamp_codes=('M64 P0', 'M65 P0'))``, or an M code the configuration defines or remaps.
"""

from camlib.multiaxis_post import RotaryGCodeDecoder, RotaryGCodePost, post_setups
from camlib.post import GCodeDialect, Machine, RotaryWords

# F is a number the interpreter does not bound; this keeps the word an exact
# decimal (numeric safety only).
_LARGEST_INVERSE_F = 1e6


def rotary_words(
    *, decimals, axis_tolerance_deg, wrapped, inverse_time_decimals, tool_centre_words=None, tool_length_wired=False
):
    """What a program needs from the configuration.

    ``wrapped``: for each rotary joint, whether its ``[AXIS_L] WRAPPED_ROTARY`` is 1. ``tool_centre_words``: the words
    that select the tool centre point kinematics and the identity kinematics, for example ``('M428', 'M429')``. Shipped
    configurations give those two codes different meanings, so they are read from the machine's own remaps.
    ``tool_length_wired``: ``motion.tooloffset.z`` drives the kinematics' tool-offset pin (as in ``xyzac-trt.ini``).
    """
    control = {}
    modes = ('joints',)
    if tool_centre_words is not None:
        on, off = tool_centre_words
        if tool_length_wired is not True:
            raise ValueError(
                'the kinematics module takes the tool length from a pin: wire motion.tooloffset.z to it and declare '
                'tool_length_wired=True, or its tool is of length 0'
            )
        control = dict(tool_centre_on=on, tool_centre_off=off)
        modes = ('joints', 'tool_centre_point')
    return RotaryWords(
        decimals=decimals,
        axis_tolerance_deg=axis_tolerance_deg,
        reading=tuple('wrapped_signed' if w else 'linear' for w in wrapped),
        modes=modes,
        # G0 and G1 are one coordinated line of X Y Z and A B C
        # (src/emc/task/emccanon.cc, src/emc/tp/tc.c).
        rapids='linear',
        tool_centre_law='joints' if tool_centre_words else None,
        # "coordinate system offsets ... are generally applicable only for the
        # type 0 default startup kinematics": the two agree with the rotary
        # joints at 0, where the mode is switched.
        tool_centre_at_zero=tool_centre_words is not None,
        tool_centre_rapids=True,
        tool_centre_per_minute=True,
        inverse_time='minutes',
        inverse_time_max=_LARGEST_INVERSE_F,
        inverse_time_decimals=inverse_time_decimals,
        per_minute='linear_axes',
        control=control,
    )


def define_machine(name, tools, kinematics, words, *, dwell_max_s=None, **settings):
    """A LinuxCNC mill with rotary axes; ``settings`` are ``camlib.post.Machine``'s."""
    dialect = GCodeDialect.linuxcnc(rotary_words=words, dwell_max_s=dwell_max_s)
    return Machine(name, tools, dialect=dialect, kinematics=kinematics, **settings)


def post_linuxcnc(setups, machine, **options):
    """One program from ``(program, RotarySetup)`` pairs."""
    return post_setups(setups, machine, post=RotaryGCodePost, decoder=RotaryGCodeDecoder, **options)
