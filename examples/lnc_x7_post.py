"""LNC milling post in a shop layout, run on a SYIL X7 with an LNC M5800 control.

Built on examples/lnc_mill_post.py (A-LNC Milling Machine Series Programming
Manual V01.02.000; page numbers are the manual's printed pages), with the
block layout of programs that run on that machine (#20 hardware runs). See
docs/lnc-x7-post.md.

- % and an O program number at the top, % at the end.
- A tool list: one comment per tool with its number, diameter, corner radius,
  point angle, lowest Z and type. The lowest Z, the operation names and each
  tool's spindle start come from a first posting (post_x7 posts twice).
- Start: G90 G94 G17 G49 G40 G80, G21, G61 (exact stop), M05, M09. No G52 (x7_dialect).
- Each tool: G53 G00 Z0 (machine Z0, p.50), G49, the operation name, M01 from
  the second tool on, "T M06 (tool name)", S M03 at the top, G00 X Y over the
  operation's start, G00 G43 Z H down to the approach height (p.38), then
  G04 P3000 (3 s for the spindle to reach speed, p.9) and M08.
- G00/G01/G02/G03 and two-digit M codes. A block leaves out the motion code,
  X/Y/Z and F already in effect, so straight up/down moves carry only Z.
- Rapids are only straight up/down or level X/Y: G00 moves each axis at its
  own rate (p.5), so a combined X/Y and Z rapid is refused.
- End: M05, M09, G53 G00 Z0, G49, G28 G91 X0 Y0 (X/Y to the machine reference
  without a midpoint, p.20), G90, M30, %.

X7Decoder reads the written program back for camlib's checks, which compare
every move with the plan. The blocks at machine Z0 (G53, the X/Y move up
there, G28) run with no length offset above the work, as the reference post's
tool table premise already assumes: the decoder accepts them without modelling
them, and checks that the X/Y move ends at the tool table pose. The spindle
start written at the top takes effect in the decoded program at the G04 wait
after the G43 block, because camlib applies the tool change, M6 and length
offset as one event before the spindle event.
"""

import dataclasses
import math
from pathlib import Path
import re
import tempfile
import unicodedata

from camlib.motion import Arc, Helix, Motion, Spindle
from camlib.postprocessor import Machine
from camlib.post import LoweringOptions

import lnc_mill_post as lnc
from lnc_mill_post import LNCMillDecoder, LNCMillPost, ReferenceMachine

SPINDLE_WAIT_MS = 3000
# Feed on the zero-length G43/G49 blocks (they move nothing).
LENGTH_BLOCK_FEED = 3000


def x7_dialect(
    m_codes,
    arc_radius_tolerance_mm,
    peck_return_mm=None,
    chip_break_return_mm=None,
    fine_bore_edge_deg=None,
    rigid_tapping_m29=False,
    dwell_max_s=None,
):
    """The LNC reference subset with G0 rapids.

    G52 is not written at the start: a power-up or reset leaves no G52 local
    system (p.48), so it is a fixed startup mode, as on the shop's programs.
    G61 (exact stop, p.53) is still written: under the default G64 the control
    rounds corners by an amount the manual does not give, and camlib checks
    every move as ending at its programmed point."""
    d = lnc._dialect(
        m_codes,
        arc_radius_tolerance_mm,
        peck_return_mm,
        chip_break_return_mm,
        fine_bore_edge_deg,
        rigid_tapping_m29,
        dwell_max_s,
    )
    return dataclasses.replace(
        d,
        commands=d.with_commands(rapid='G0').commands,
        fixed_modes=tuple(d.fixed_modes) + ('frame_reset',),
    )


@dataclasses.dataclass(frozen=True, kw_only=True)
class X7Machine(ReferenceMachine):
    """The LNC reference machine with G0 rapids instead of G01 traverses."""

    reference: str = 'A-LNC Milling Programming Manual V01.02.000 (4408230009); shop layout with G0 rapids'
    # p.5 says only that G00 runs each axis at its own rate (parameters
    # 60286-60317), not whether X and Y arrive together. A level X/Y G00 is
    # checked as a straight line, so the machine must be one whose G00 moves
    # X and Y together in a straight line: observe it on the machine and
    # declare it. Straight up/down G00 moves are straight on any setting.
    linear_xy_rapids: bool = False

    # The O number at the top of the program, 1 to 9999.
    program_number: int = 1001

    def to_dict(self):
        data = super().to_dict()
        names = {f.name for f in dataclasses.fields(X7Machine)} - {f.name for f in dataclasses.fields(Machine)}
        data['controller'] = dict(name='lnc_x7', **{k: data.pop(k) for k in sorted(names)})
        return data

    def __post_init__(self):
        # ReferenceMachine's checks, except that rapids are G0 here (no
        # traverse feed) and the dialect is x7_dialect.
        Machine.__post_init__(self)
        object.__setattr__(self, 'g92_shift_mm', tuple(self.g92_shift_mm))
        if self.output_units != 'mm' or self.decimals > 3:
            raise ValueError('the LNC manual documents metric input at 0.001 mm (G21, p.18): mm, at most 3 decimals')
        if self.startup_standard_modes is not True or self.g92_shift_mm != (0, 0, 0):
            raise ValueError('declare standard startup (G49, G40, G15, G50, G50.1, G69, G67, G64) and a zero G92 shift')
        if type(self.optional_stop_enabled) is not bool or type(self.rigid_tapping_m29) is not bool:
            raise ValueError('declare the optional-stop switch and rigid tapping as booleans')
        if self.optional_stop_enabled is not True:
            raise ValueError('this post writes M01 between tools: declare optional_stop_enabled=True')
        if self.linear_xy_rapids is not True:
            raise ValueError(
                'declare linear_xy_rapids=True only for a control whose G00 moves X and Y together in a straight '
                'line (observed on the machine); otherwise use lnc_mill_post.py, which writes traverses as G01'
            )
        if type(self.program_number) is not int or not 1 <= self.program_number <= 9999:
            raise ValueError('program_number must be an integer in 1..9999')
        if self.traverse_feed_mm_min is not None:
            raise ValueError('this post writes rapids as G0 (no traverse feed)')
        if self.helices and not self.arcs:
            raise ValueError('LNC X7 native helices require arcs=True')
        if (self.arcs or self.helices) and self.max_sweep_rad > math.pi:
            raise ValueError('LNC native arcs and helices are limited to 180 degrees per block (max_sweep_rad <= pi)')
        if self.tool_change_position_mode != 'table':
            raise ValueError('declare physical post-M6 tip poses in the tool table')
        if self.max_length_register > 400:
            raise ValueError('H registers are 1..400 (p.38)')
        if (
            self.work_to_machine.x != (1, 0, 0)
            or self.work_to_machine.y != (0, 1, 0)
            or self.work_to_machine.z != (0, 0, 1)
        ):
            raise ValueError('stored work offset requires Cartesian translation')
        expected = x7_dialect(
            dict(self.oem_m_codes),
            self.arc_radius_tolerance_mm,
            self.peck_return_mm,
            self.chip_break_return_mm,
            self.fine_bore_edge_deg,
            self.rigid_tapping_m29,
            self.dialect.dwell_max_s,
        )
        if self.dialect != expected or self.mist:
            raise ValueError('dialect differs from the LNC subset with G0 rapids (x7_dialect)')
        for tool in self.tools:
            for value in tool.position_after_mm:
                if abs(round(value, self.decimals) - value) > 1e-9:
                    raise ValueError('tool table poses must be representable at output precision')


def define_x7_machine(
    name,
    tools,
    *,
    m_codes,
    arc_radius_tolerance_mm,
    work_to_machine,
    linear_xy_rapids,
    helices=False,
    rigid_tapping_m29=False,
    peck_return_mm=None,
    chip_break_return_mm=None,
    dwell_max_s=None,
    **settings,
):
    """As lnc_mill_post.define_machine, with G0 rapids and M01 between tools.

    The tool table poses state where the tip is after M6 and the G43 block:
    over the operation's start, at the approach height. The control applies
    the measured tool length from its own table (H), so the program needs
    neither exact tool lengths nor where G54 is on the machine.

    Set ``helices=True`` only for a control observed to execute G17 (XY)
    helical G02/G03 blocks of at most 180 degrees (verified on a SYIL X7 with
    LNC M5800 M5800_STD_03.08.18.00.00_S1); G18/G19 helices remain lowered."""
    dialect = x7_dialect(
        m_codes, arc_radius_tolerance_mm, peck_return_mm, chip_break_return_mm, None, rigid_tapping_m29, dwell_max_s
    )
    return X7Machine(
        name,
        tools,
        dialect=dialect,
        arc_radius_tolerance_mm=arc_radius_tolerance_mm,
        rigid_tapping_m29=rigid_tapping_m29,
        planes=('xy', 'xz', 'yz'),
        peck_return_mm=peck_return_mm,
        chip_break_return_mm=chip_break_return_mm,
        arcs=True,
        helices=helices,
        mist=False,
        max_length_register=400,
        startup_standard_modes=True,
        g92_shift_mm=(0, 0, 0),
        oem_m_codes=tuple(sorted(m_codes.items())),
        traverse_feed_mm_min=None,
        work_to_machine=work_to_machine,
        optional_stop_enabled=True,
        linear_xy_rapids=linear_xy_rapids,
        **settings,
    )


def _dotted(text):
    return text if '.' in text else text + '.'


# Embedded parentheses cannot appear inside an LNC (...) comment; encode them
# as brackets and fold common machining symbols and Latin diacritics to ASCII.
_COMMENT_MAP = str.maketrans(
    {
        '(': '[',
        ')': ']',
        '×': 'X',
        '°': 'DEG',
        '±': '+/-',
        '–': '-',
        '—': '-',
        '−': '-',
        '‘': "'",
        '’': "'",
        '“': '"',
        '”': '"',
        '\u2044': '/',
        '⌀': 'D',
    }
)
_MAX_BLOCK_CHARS = 1024

# Explicit, version-invariant Unicode 15.0.0 repertoire supported for LNC ASCII
# comment folding: preserves every ASCII-foldable character and NFC combining
# sequence accepted on Python 3.12 (UCD 15.0.0, e.g. Latin accents, vulgar
# fractions, machining symbols, CJK unit symbols like ㎜, circled digits like
# ①) with zero unassigned UCD 15.0.0 code points, so newer Unicode additions
# (such as Unicode 16.0 U+1CCD6..U+1CCF9) cannot drift between Python 3.12,
# Python 3.14, and Rust.
_COMMENT_REPERTOIRE = (
    (0x0020, 0x0344),
    (0x037A, 0x037E),
    (0x0384, 0x0385),
    (0x1D2C, 0x1EF9),
    (0x1FBD, 0x1FC1),
    (0x1FCD, 0x1FCF),
    (0x1FDD, 0x1FEF),
    (0x1FFD, 0x1FFE),
    (0x2000, 0x205F),
    (0x2070, 0x2071),
    (0x2074, 0x208E),
    (0x2090, 0x209C),
    (0x20A8, 0x20A8),
    (0x2100, 0x2189),
    (0x2212, 0x2300),
    (0x2460, 0x2A76),
    (0x2C7C, 0x2C7D),
    (0x3000, 0x3000),
    (0x309B, 0x309C),
    (0x3250, 0x33FF),
    (0xA7F2, 0xA7F4),
    (0xFB00, 0xFB06),
    (0xFB29, 0xFB29),
    (0xFC5E, 0xFC63),
    (0xFE10, 0xFE19),
    (0xFE30, 0xFE52),
    (0xFE54, 0xFE66),
    (0xFE68, 0xFE6B),
    (0xFE70, 0xFE74),
    (0xFE76, 0xFE7E),
    (0xFF01, 0xFF5E),
    (0xFFE3, 0xFFE3),
    (0x107A5, 0x107A5),
    (0x1D400, 0x1D454),
    (0x1D456, 0x1D49C),
    (0x1D49E, 0x1D49F),
    (0x1D4A2, 0x1D4A2),
    (0x1D4A5, 0x1D4A6),
    (0x1D4A9, 0x1D4AC),
    (0x1D4AE, 0x1D4B9),
    (0x1D4BB, 0x1D4BB),
    (0x1D4BD, 0x1D4C3),
    (0x1D4C5, 0x1D505),
    (0x1D507, 0x1D50A),
    (0x1D50D, 0x1D514),
    (0x1D516, 0x1D51C),
    (0x1D51E, 0x1D539),
    (0x1D53B, 0x1D53E),
    (0x1D540, 0x1D544),
    (0x1D546, 0x1D546),
    (0x1D54A, 0x1D550),
    (0x1D552, 0x1D6A4),
    (0x1D7CE, 0x1D7FF),
    (0x1F100, 0x1F190),
    (0x1FBF0, 0x1FBF9),
)


def _in_comment_repertoire(ch):
    cp = ord(ch)
    return any(lo <= cp <= hi for lo, hi in _COMMENT_REPERTOIRE)


def _comment_text(raw, *, field, max_len=_MAX_BLOCK_CHARS - 2):
    """Format display text for an LNC parenthesized comment.

    Embedded parentheses are encoded as brackets so a name cannot end a comment
    early or nest one, and common machining symbols and Latin accents within
    ``_COMMENT_REPERTOIRE`` fold to ASCII uppercase identically across Python
    and Rust regardless of interpreter Unicode version. Control characters,
    line breaks, characters outside the supported repertoire, uncomposed
    combining marks, and comments exceeding the 1024-character physical block
    limit are refused with the offending field.
    """
    text = str(raw)
    for ch in text:
        if ord(ch) < 0x20 or ord(ch) == 0x7F or unicodedata.category(ch) in ('Cc', 'Cf', 'Zl', 'Zp'):
            raise ValueError(
                f'{field} {text!r} contains control or line-break character {ch!r} (U+{ord(ch):04X}), '
                'which is not allowed in an LNC comment'
            )
    for ch in text:
        if not _in_comment_repertoire(ch):
            raise ValueError(
                f'{field} {text!r} contains character {ch!r} (U+{ord(ch):04X}) '
                'that cannot be represented in an ASCII LNC comment'
            )
    parts = []
    prev_fraction = False
    for ch in unicodedata.normalize('NFC', text):
        folded = ''.join(c for c in unicodedata.normalize('NFKD', ch) if not unicodedata.combining(c))
        is_fraction = '\u2044' in folded and ch != '\u2044'
        piece = folded.translate(_COMMENT_MAP).upper()
        if not piece or any(not (' ' <= c <= '~') for c in piece):
            raise ValueError(
                f'{field} {text!r} contains character {ch!r} (U+{ord(ch):04X}) '
                'that cannot be represented in an ASCII LNC comment'
            )
        if is_fraction and parts and parts[-1][-1].isdigit():
            parts.append(' ')
        elif prev_fraction and piece[0].isdigit():
            parts.append(' ')
        parts.append(piece)
        prev_fraction = is_fraction
    out = ''.join(parts)
    if '(' in out or ')' in out:
        raise ValueError(f'{field} {text!r} cannot be safely encoded in an LNC comment')
    if len(out) > max_len:
        raise ValueError(
            f'{field} exceeds the {_MAX_BLOCK_CHARS}-character LNC physical block limit '
            f'({len(out)} > {max_len} comment characters)'
        )
    return out


def _describe(tool, number):
    """(list text after D=, tool type, description) for the tool list and M6."""
    c = tool.cutter
    shape = dict(c.shape)
    kind = shape.get('kind', '')
    d = _dotted(number(c.diameter_mm))
    cr = _dotted(number(shape.get('corner_radius_mm', 0) or 0))
    extra = f' CR={cr}'
    if kind == 'drill' and 'point_angle_rad' in shape:
        extra += f' TAPER={round(math.degrees(shape["point_angle_rad"]))}DEG'
    names = {'flat': 'FLAT END MILL', 'ball': 'BALL END MILL', 'bull': 'BULLNOSE END MILL', 'drill': 'DRILL'}
    label = 'TAP' if c.name.lower().startswith('tap') else names.get(kind, kind.upper())
    return d + extra, label, c.name


# Two-digit G and M codes, as in the shop's programs (G00, M03).
_SHORT_CODE = re.compile(r'\b([GM])([0-9])\b(?!\.)')
_AXES = ('X', 'Y', 'Z')


class X7Post(LNCMillPost):
    version = 'x7-shop-3'
    controller_name = 'lnc_x7'
    program_number = None
    tool_zmin = {}  # tool number -> lowest Z written for it (filled by post_x7)
    tool_ops = ()  # the operation each tool change starts, in order (filled by post_x7)
    record_ops = None  # a list the first pass puts them in, one slot for each tool change
    tool_spindles = ()  # (rpm, direction) started after each tool change (filled by post_x7)
    record_spindles = None  # a list the first pass appends those spindle starts to

    # -- output style -------------------------------------------------------
    def _reset_modal(self, *, axes=True):
        self._last_motion = None
        self._last_feed = None
        if axes:
            self._last_words = {}

    def emit(self, *words):
        line = ' '.join(str(w) for w in words if w is not None and w != '')
        code, paren, comment = line.partition('(')
        code = _SHORT_CODE.sub(lambda m: f'{m.group(1)}0{m.group(2)}', code)
        line = code + paren + comment
        if not hasattr(self, '_last_words'):
            self._reset_modal()
        line = self._modal_line(line)
        return super().emit(line)

    def _modal_line(self, line):
        """Leave out words that repeat what is already in effect, as in the
        shop's programs: the motion code, unchanged X/Y/Z on straight moves,
        and an unchanged F. Blocks that are not plain G00-G03 moves keep all
        their words and reset what is known."""
        code, paren, comment = line.partition('(')
        tokens = code.split()
        if not tokens:
            return line
        gs = [t for t in tokens if t.startswith('G')]
        motion = gs[0] if gs and gs[0] in ('G00', 'G01', 'G02', 'G03') else None
        if motion is None or 'G43' in gs or 'G49' in gs or 'G53' in gs or 'G28' in gs:
            if 'G80' in gs:
                self._reset_modal(axes=False)
            elif any(g in ('G81', 'G82', 'G83', 'G73', 'G74', 'G76', 'G84', 'G85', 'G86', 'G89') for g in gs):
                # With G98 a canned cycle ends over its hole at the level it
                # started from: X/Y from the block, Z as before it.
                z = self._last_words.get('Z')
                self._reset_modal()
                self._last_words = {t[0]: t for t in tokens if t[0] in 'XY'}
                if z is not None:
                    self._last_words['Z'] = z
            elif 'G43' in gs:
                # Down to the approach height over the X/Y already written.
                xy = {k: v for k, v in self._last_words.items() if k in 'XY'}
                self._reset_modal()
                self._last_words = {**xy, **{t[0]: t for t in tokens if t[0] == 'Z'}}
            elif gs or tokens[0].startswith(('M', 'T')):
                if any(g in ('G49', 'G53', 'G28') for g in gs):
                    self._reset_modal()
            return line
        arc = motion in ('G02', 'G03')
        out = []
        if not (motion == self._last_motion and len(gs) == 1):
            out.append(motion)
        for t in tokens:
            if t == motion:
                continue
            a = t[0]
            if a in _AXES:
                if not arc and self._last_words.get(a) == t:
                    continue
                self._last_words[a] = t
            elif a == 'F':
                if self._last_feed == t:
                    continue
                self._last_feed = t
            out.append(t)
        if not any(t[0] in _AXES for t in out):
            # Nothing moves: keep the block whole rather than write a bare F.
            out = tokens
        self._last_motion = motion
        body = ' '.join(out)
        return f'{body} {paren}{comment}' if paren else body

    @staticmethod
    def _operation_comment(operation):
        return '(' + _comment_text(operation, field='operation name') + ')'

    # -- program ------------------------------------------------------------
    def on_begin(self, program):
        self._first_tool = True
        self._operation = None
        # The operation whose name was written last. (`_operation` is the
        # engine's: it is the coming motion's before the hook is called.)
        self._written_operation = None
        self._reset_modal()
        self._changes = 0
        self._awaiting_op = False
        self._awaiting_spindle = False
        self._early_spindle = None
        self._tool_names = {}
        self.emit('%')
        number = self.machine.program_number if self.program_number is None else self.program_number
        self.emit(f'O{number:04d}')
        m_code = _SHORT_CODE.sub(lambda m: f'{m.group(1)}0{m.group(2)}', self.machine.dialect.code('tool_change'))
        for setting in sorted(self.machine.tools, key=lambda s: s.number):
            tool = next((t for t in program.tools if t.id == setting.tool), None)
            if tool is None:
                continue
            text, label, name = _describe(tool, self.number)
            prefix = f'T{setting.number} {m_code} '
            self._tool_names[setting.number] = _comment_text(
                name,
                field=f'tool T{setting.number} cutter name',
                max_len=_MAX_BLOCK_CHARS - len(prefix) - 2,
            )
            z = self.tool_zmin.get(setting.number)
            zmin = f' - ZMIN={_dotted(self.number(z))}' if z is not None else ''
            list_body = _comment_text(
                f'T{setting.number} D={text}{zmin} - {label}',
                field=f'tool T{setting.number} list comment',
            )
            self.emit(f'({list_body})')
        start = len(self._lines)
        super().on_begin(program)
        written = self._lines[start:]
        # The shop's header: one block for the modes, then G21. The spindle and
        # coolant stops stay as their own blocks.
        modes = [b for b in written if b in ('G90', 'G94', 'G17', 'G49', 'G40', 'G80')]
        rest = [b for b in written if b not in modes and b != 'G21']
        if 'G21' not in written or len(modes) != 6:
            raise ValueError(f'unexpected LNC start blocks {written}')
        self._lines[start:] = ['G90 G94 G17 G49 G40 G80', 'G21', *rest]

    def _name_operation(self, operation):
        """The operation's name, written where it changes."""
        if operation is not None and operation != self._written_operation:
            self._written_operation = operation
            self.emit(self._operation_comment(operation))

    def _begin_operation(self, operation):
        if self._awaiting_op and operation is not None:
            self._awaiting_op = False
            if self.record_ops is not None:
                self.record_ops[-1] = operation
        self._name_operation(operation)

    def _to_top(self):
        # p.50: G53 G00 Z0 sends the spindle to machine Z0 (the top); then G49
        # cancels the length offset, as in the shop's own programs.
        self.emit('G53 G0 Z0.')
        if self.active_tool is not None:
            self.emit('G49')
            self.active_tool = None

    def on_spindle(self, event):
        d = self.machine.dialect
        if self._awaiting_spindle:
            self._awaiting_spindle = False
            if self.record_spindles is not None:
                self.record_spindles.append((event.rpm, event.direction) if event.rpm else None)
        early, self._early_spindle = self._early_spindle, None
        if early is not None:
            if early != (event.rpm, event.direction):
                raise ValueError('the spindle start written at the tool change differs from the plan')
            # Started at the top after M6: here only the 3 s wait.
            self.emit('G4', f'P{SPINDLE_WAIT_MS}')
            self._spindle_direction = event.direction
        elif event.rpm == 0:
            self.emit(d.code('spindle_off'))
        else:
            # S before M03, as in the shop's programs, then a 3 s wait for the
            # spindle to reach speed (p.9: P is whole milliseconds).
            self.emit(self.word(d.speed_word, event.rpm, dimensional=False), d.code('spindle_' + event.direction))
            self.emit('G4', f'P{SPINDLE_WAIT_MS}')
            self._spindle_direction = event.direction
        self._spindle_on = event.rpm != 0
        self._rpm = event.rpm

    def on_tool_change(self, event):
        self._to_top()
        setting = next(
            t for t in self.machine.tools if t.number == event.number and t.length_register == event.length_register
        )
        x, y, z = setting.position_after_mm
        self._written_operation = None
        if self._changes < len(self.tool_ops):
            # The operation's name before its tool change, as in the shop's
            # programs (known from the first posting). None: the tool is
            # loaded and does nothing.
            self._name_operation(self.tool_ops[self._changes])
        if self.record_ops is not None:
            self.record_ops.append(None)
        spindle = self.tool_spindles[self._changes] if self._changes < len(self.tool_spindles) else None
        self._changes += 1
        self._awaiting_op = True
        self._awaiting_spindle = True
        if not self._first_tool:
            self.emit('M1')
        self._first_tool = False
        self.active_tool = setting
        # The tool name rides on the M06 block: a hook writes at most 8 blocks.
        name = self._tool_names.get(event.number)
        self.emit('T' + str(event.number), self.machine.dialect.code('tool_change'), f'({name})' if name else None)
        if spindle is not None:
            # As in the shop's programs: the spindle starts at the top right
            # after the change (known from the first posting); the 3 s wait
            # follows at the approach height.
            rpm, direction = spindle
            d = self.machine.dialect
            self.emit(self.word(d.speed_word, rpm, dimensional=False), d.code('spindle_' + direction))
            self._early_spindle = spindle
        # After the change, still at the top with no length offset: over to
        # where the operation starts, then down to the approach height with
        # G43 H (p.38). The control applies the measured tool length from its
        # own table, so the program needs neither the tool length nor where
        # G54 is on the machine.
        self.emit('G0', *self.words(('X', 'Y'), (x, y)))
        self.emit('G0 G43', *self.words(('Z',), (z,)), 'H' + str(event.length_register))

    def on_cycle(self, event):
        # A canned cycle carries its hole's moves, so on_motion never sees
        # them; the engine has the operation from the first of them.
        self._begin_operation(self._operation)
        return super().on_cycle(event)

    def accepts_native_curve(self, curve):
        if isinstance(curve, Helix) and curve.plane != 'xy':
            return False
        return super().accepts_native_curve(curve)

    def on_motion(self, motion):
        self._begin_operation(motion.operation)
        c = motion.curve
        if isinstance(c, Helix):
            if not self.machine.helices:
                raise ValueError('LNC X7 native helices require helices=True')
            if c.plane != 'xy':
                raise ValueError(
                    'LNC X7 native helices are verified in G17 (XY) only; '
                    'lower G18/G19 helices to lines with LoweringOptions(native_arcs=True)'
                )
        if motion.feed_mm_min is None and motion.kind in ('rapid', 'shift'):
            level = c.start[2] == c.end[2]
            vertical = c.start[0] == c.end[0] and c.start[1] == c.end[1]
            if not (level or vertical):
                raise ValueError(
                    'G0 moves each axis at its own rate (p.5): a rapid must be level or straight up/down, '
                    f'not {c.start} -> {c.end}'
                )
        return super().on_motion(motion)

    def on_finish(self):
        if getattr(self, '_spindle_on', True) is not False:
            self.emit(self.machine.dialect.code('spindle_off'))
        if getattr(self, '_coolant_mode', None) != 'off':
            self.emit(self.machine.dialect.code('coolant_off'))
        self._to_top()
        self.emit('G28 G91 X0. Y0.')
        self.emit('G90')
        self.emit('M30')
        self.emit('%')


_TOP_XY = re.compile(r'G0 X(-?[0-9.]+) Y(-?[0-9.]+)')
_APPLY_LENGTH = re.compile(r'G0 G43 Z(-?[0-9]+\.[0-9]*) H([0-9]+)')
_LONG_CODE = re.compile(r'\b([GM])0([0-9])\b(?!\.)')
_BAD_CHAR = re.compile(r'[\x00-\x08\x0a-\x1f\x7f]')
_TRAIL_COMMENT = re.compile(r'\s*\([^()]*\)$')
_FULL_COMMENT = re.compile(r'\([^()]*\)')
_O_NUM = re.compile(r'O[0-9]{1,4}')
_G4_P = re.compile(r'G4 P([0-9]+)')
_TOOL_M = re.compile(r'(T[0-9]+) (M[0-9]+)')
_G03 = re.compile(r'G([0-3])\b')
_G123 = re.compile(r'G[123]\b')
_G_NUM = re.compile(r'G([0-9]+)')
_FEED_WORD = re.compile(r'\bF[0-9.]+')
_WHITESPACE = re.compile(r'\s+')
_HEADER = 'G90 G94 G17 G49 G40 G80'


class X7Decoder(LNCMillDecoder):
    version = 'x7-shop-5'
    controller_name = 'lnc_x7'

    def __init__(self, machine, program):
        super().__init__(machine, program)
        self.opened = False
        self.numbered = False
        self.closed = False
        self.at_top = False
        self.top_xy = None
        self.early_spindle = None
        self.pending_spindle = None
        self.homed = False
        self.g90_restored = False
        self.g49_due = False
        self.changed = False
        self.motion = None  # the motion code in effect for blocks that leave it out
        self.feed = None  # the F word in effect for feed moves that leave it out

    def validate_initialized(self):
        super().validate_initialized()
        if not self.opened or not self.numbered:
            raise ValueError('LNC X7 percent/O framing is missing')

    @staticmethod
    def _check_words(body):
        """The reference decoder's word checks, for the blocks this decoder
        reads itself: only whole LNC words, no duplicates, a decimal point and
        at most 0.001 mm on dimensional words (p.18), whole milliseconds on P
        (p.9), whole numbers on S, T, H and M."""
        compact = _WHITESPACE.sub('', body)
        pieces = lnc._WORD.findall(compact)
        if ''.join(a + b for a, b in pieces) != compact:
            raise ValueError('unsupported LNC words')
        letters = [w for w, _ in pieces if w != 'G']
        if len(set(letters)) != len(letters):
            raise ValueError('duplicate LNC words')
        for word, text in pieces:
            if word in 'XYZIJKFRQ':
                if '.' not in text or len(text.partition('.')[2]) > 3 or abs(float(text)) >= 1e5:
                    raise ValueError('LNC dimensional words need a decimal point, at most 0.001 mm resolution')
            elif word == 'P':
                if '.' in text or not 1 <= float(text) <= 99999999:
                    raise ValueError('P is whole milliseconds without a decimal point, 1..99999999 (p.9)')
            elif word in 'STHM' and ('.' in text or text.startswith(('-', '+'))):
                raise ValueError(f'{word} is a whole number without a sign or decimal point')
        return pieces

    def read_line(self, line, context=None):
        if len(line) > 1024 or not line.isascii() or _BAD_CHAR.search(line) is not None:
            raise ValueError('invalid LNC physical block')
        body = line.strip().upper()
        if 'G0' in body or 'M0' in body:
            body = _LONG_CODE.sub(r'\1\2', body)
        if '(' in body:
            if not body.startswith('('):
                # A comment at the end of a block (the tool name after M06).
                body = _TRAIL_COMMENT.sub('', body)
            elif not self.end_seen and _FULL_COMMENT.fullmatch(body):
                return []
        is_g0 = body.startswith('G0 ')
        top_xy = _TOP_XY.fullmatch(body) if is_g0 else None
        apply_length = _APPLY_LENGTH.fullmatch(body) if is_g0 else None
        if self.early_spindle is not None:
            # The controller is already spinning. Only these three blocks,
            # in order, reach the planned spindle event at the approach pose.
            if self.length is not None:
                if body != f'G4 P{SPINDLE_WAIT_MS}':
                    raise ValueError('tool approach requires the spindle wait immediately after G43')
            elif self.top_xy is None:
                if not top_xy:
                    raise ValueError('tool approach requires the X/Y rapid immediately after spindle start')
            elif not apply_length:
                raise ValueError('tool approach requires the G43 descent immediately after the X/Y rapid')
        if self.top_xy is not None and not apply_length:
            raise ValueError('tool approach requires the G43 descent immediately after the X/Y rapid')
        if self.pending_spindle is not None:
            if body != f'G4 P{SPINDLE_WAIT_MS}':
                raise ValueError(f'spindle start or speed change requires G04 P{SPINDLE_WAIT_MS} immediately after')
            pending, self.pending_spindle = self.pending_spindle, None
            return super().read_line(pending, context)
        if body == '%':
            if not self.opened:
                self.opened = True
            elif self.end_seen:
                if self.closed:
                    raise ValueError('one % after M30')
                self.closed = self.ended = True
            else:
                raise ValueError('closing percent requires M30')
            return []
        if self.end_seen:
            raise ValueError('only % may follow M30')
        if not self.opened:
            raise ValueError('invalid LNC X7 program framing: expected opening %')
        if '(' in body or ')' in body or ';' in body or '%' in body:
            raise ValueError('unsupported LNC comment or block syntax')
        if not body:
            if self.homed:
                raise ValueError(
                    'only M30 may follow G28 G91 X0. Y0. and G90'
                    if self.g90_restored
                    else 'G90 must immediately follow G28 G91 X0. Y0.'
                )
            return []
        is_o_num = body.startswith('O') and _O_NUM.fullmatch(body) is not None
        if is_o_num:
            if self.homed:
                raise ValueError(
                    'only M30 may follow G28 G91 X0. Y0. and G90'
                    if self.g90_restored
                    else 'G90 must immediately follow G28 G91 X0. Y0.'
                )
            if self.numbered or int(body[1:]) != self.machine.program_number:
                raise ValueError('unexpected O number')
            self.numbered = True
            return []
        if not self.numbered:
            raise ValueError('LNC X7 O number required')
        pieces = self._check_words(body)
        if self.g49_due and body != 'G49':
            raise ValueError('G49 must immediately follow G53 G00 Z0. when tool length offset is active')
        if self.homed:
            if not self.g90_restored:
                if body == 'G90':
                    self.g90_restored = True
                    return []
                raise ValueError('G90 must immediately follow G28 G91 X0. Y0.')
            if body != 'M30':
                raise ValueError('only M30 may follow G28 G91 X0. Y0. and G90')
        if body == _HEADER:
            # The shop's one-block start modes, read one code at a time.
            out = []
            for code in body.split():
                out += super().read_line(code, context)
            return out
        if body == 'G53 G0 Z0.':
            if self.rpm or self.coolant != 'off':
                raise ValueError('G53 Z0 only with spindle and coolant off')
            self.at_top = True
            self.top_xy = None
            self.changed = False
            self.g49_due = self.length is not None
            self.motion = None
            self.feed = None
            return []
        if body == 'G49' and getattr(self, 'g49_due', False):
            # At machine Z0 the length offset is dropped without a move: read
            # as the reference's explicit cancel block, which keeps the
            # physical spindle where it is.
            self.g49_due = False
            self.motion = None
            self.feed = None
            z = round(self.position[2] + self.active.gauge_length_mm, 3)
            return super().read_line(f'G1 G49 Z{z:.3f} F{LENGTH_BLOCK_FEED}.', context)
        if apply_length:
            # The rapid down to the approach height that applies the tool
            # length. It must start over the tool table pose, at the top.
            if not self.changed or self.top_xy is None:
                raise ValueError('G43 comes after M6 and the X/Y move at machine Z0')
            if any(abs(a - b) > 1e-9 for a, b in zip(self.active.position_after_mm[:2], self.top_xy)):
                raise ValueError('the X/Y move at the top must end at the tool table pose of the new tool')
            self.at_top = False
            self.changed = False
            self.top_xy = None
            self.motion = None
            self.feed = None
            return super().read_line(
                f'G1 G43 H{apply_length.group(2)} Z{apply_length.group(1)} F{LENGTH_BLOCK_FEED}.', context
            )
        if top_xy and self.changed and self.at_top and self.length is None:
            # The move over the new tool's start, at machine Z0 after M6. Any
            # other G00 X Y is an ordinary rapid for the motion decoder.
            if self.top_xy is not None:
                raise ValueError('one X/Y move at machine Z0 after M6')
            self.top_xy = (float(top_xy.group(1)), float(top_xy.group(2)))
            return []
        if body == 'G28 G91 X0. Y0.':
            if not self.at_top or self.length is not None or self.rpm or self.coolant != 'off':
                raise ValueError('G28 X/Y only at machine Z0 with spindle, coolant and length offset off')
            self.homed = True
            self.g90_restored = False
            return []
        if body == 'M1':
            if self.rpm or self.coolant != 'off' or not self.at_top or self.length is not None:
                raise ValueError('M1 only at the top with spindle, coolant and length offset off')
            return []
        if any(w == 'M' and float(v) == 30.0 for w, v in pieces):
            if not self.homed or not self.g90_restored or not self.at_top or self.length is not None:
                raise ValueError('M30 requires G53 G00 Z0., G49, G28 G91 X0. Y0. and G90 first')
        if len(pieces) == 2 and {w for w, _ in pieces} == {'S', 'M'}:
            d = self.machine.dialect
            starts = {
                f'M{int(code[1:])}' if code.startswith('M') and code[1:].isdigit() else code
                for code in (d.code('spindle_cw'), d.code('spindle_ccw'))
            }
            m_val = next(t for w, t in pieces if w == 'M')
            if f'M{int(m_val)}' in starts:
                if self.changed and self.at_top and self.length is None:
                    if self.top_xy is not None:
                        raise ValueError('early spindle start must precede the X/Y rapid at machine Z0')
                    # The spindle start right after M6, at the top: it takes effect
                    # in the plan with the G04 wait that follows the G43 block.
                    self.early_spindle = body
                    return []
                # An in-place spindle start or speed change takes effect only
                # with the G04 P3000 settling wait immediately following it.
                self.pending_spindle = body
                return []
        m = _G4_P.fullmatch(body) if body.startswith('G4 ') else None
        if m and int(m.group(1)) != SPINDLE_WAIT_MS:
            raise ValueError(f'the spindle wait is G04 P{SPINDLE_WAIT_MS} (3 s, p.9)')
        if m and self.early_spindle is not None:
            early, self.early_spindle = self.early_spindle, None
            return super().read_line(early, context)
        if m:
            raise ValueError('the spindle wait G4 P follows a spindle start')
        if body.startswith('T'):
            m = _TOOL_M.fullmatch(body)
            if m:
                d = self.machine.dialect
                if m.group(2) != d.code('tool_change'):
                    raise ValueError(f'a tool number on a line is written with {d.code("tool_change")} only')
                if not self.at_top:
                    raise ValueError('change tools only at machine Z0 (after G53 G00 Z0.)')
                self.changed = True
                return super().read_line(m.group(1), context) + super().read_line(m.group(2), context)
        is_cycle = False
        m = _G03.match(body) if body.startswith('G') else None
        if m:
            self.motion = 'G' + m.group(1)
        elif body.startswith(('X', 'Y', 'Z')):
            # A move that leaves out its motion code: the last G00-G03.
            if self.motion is None:
                raise ValueError('a move without G00-G03 needs one in effect')
            body = self.motion + ' ' + body
        elif 'G' in body and any(
            g in ('73', '74', '76', '80', '81', '82', '83', '84', '85', '86', '89') for g in _G_NUM.findall(body)
        ):
            # Canned cycles and their G80 end the G00-G03 and F in effect.
            is_cycle = True
            self.motion = None
            self.feed = None
        if body.startswith('G') and _G123.match(body):
            f = _FEED_WORD.search(body) if 'F' in body else None
            if f:
                self.feed = f.group(0)
            else:
                # A feed move that leaves out F: the last F written.
                if self.feed is None:
                    raise ValueError('a feed move without F needs one in effect')
                body = body + ' ' + self.feed
        if body[:2] in ('G0', 'G1', 'G2', 'G3'):
            self.at_top = False
        expanded_gs = [float(v) for w, v in self._check_words(body) if w == 'G']
        if any(g in (43.0, 44.0, 49.0) for g in expanded_gs):
            raise ValueError('X7 uses G53 G00 Z0. / G49 and G00 G43 Z H, not G1 G43 / G1 G49')
        before = tuple(self.position)
        events = super().read_line(body, context)
        after = tuple(self.position)
        if body[:2] == 'G0' and before[:2] != after[:2] and before[2] != after[2]:
            # p.5: G00 moves each axis at its own rate, and the manual does
            # not say that the path is straight or where the tool passes.
            raise ValueError(
                'a G00 that moves X/Y and Z together has no known path: the manual gives each axis its own rate '
                'and does not say it is a straight line (p.5)'
            )
        for e in events:
            if isinstance(e, Motion) and isinstance(e.curve, Arc):
                if isinstance(e.curve, Helix):
                    if not self.machine.helices:
                        raise ValueError('LNC X7 native helices require helices=True')
                    if e.curve.plane != 'xy':
                        raise ValueError('LNC X7 native helices are verified in G17 (XY) only')
                if abs(e.curve.sweep_rad) > self.machine.max_sweep_rad:
                    raise ValueError(
                        'LNC native arcs and helices are limited to 180 degrees per block (max_sweep_rad <= pi)'
                    )
        if self.end_seen and not self.closed:
            self.ended = False
        if not is_cycle and any(isinstance(e, Spindle) and e.rpm > 0 for e in events):
            raise ValueError(
                f'spindle start or speed change must be a standalone block followed by G04 P{SPINDLE_WAIT_MS}'
            )
        return events


def _arc_bottom(plane, code, start, end, h, k):
    """The lowest Z of a G02/G03 block in G18 or G19 of at most a half turn,
    or None when it is one of its ends. ``h``, ``k``: its I (J) and K words.

    The circle's lowest point is on the arc when it lies ahead of the start
    and not past the end. Seen in the plane's own axes (Z to X in G18, Y to Z
    in G19) both are the sign of X (Y) from the centre."""
    side = (1 if code == 'G03' else -1) * (1 if plane == 'G18' else -1)
    axis = 'X' if plane == 'G18' else 'Y'
    if side * -h < 0 or side * (end[axis] - (start[axis] + h)) > 0:
        return None
    return start['Z'] + k - math.sqrt(h * h + k * k)


def tool_zmin(nc_text):
    """Lowest Z each tool reaches (moves, arcs in a vertical plane down to
    their lowest point, and canned-cycle bottoms)."""
    zmin, tool = {}, None
    at = dict(X=0.0, Y=0.0, Z=0.0)
    plane, motion = 'G17', None
    for raw in nc_text.splitlines():
        line = _LONG_CODE.sub(r'\1\2', re.sub(r'\([^()]*\)', '', raw).strip().upper())
        m = re.match(r'T([0-9]+)', line)
        if m:
            tool = int(m.group(1))
            continue
        gs = ['G' + g for g in _G_NUM.findall(line)]
        words = {w: float(v) for w, v in re.findall(r'([XYZIJK])(-?[0-9.]+)', line)}
        if any(g in gs for g in ('G43', 'G49', 'G53', 'G28')):
            motion = None
            if 'G43' in gs:
                at['Z'] = words['Z']
            continue
        for g in gs:
            if g in ('G17', 'G18', 'G19'):
                plane = g
            elif g in ('G0', 'G1', 'G2', 'G3'):
                motion = g
            elif re.fullmatch(r'G[78][0-9]', g):
                motion = None  # canned cycles and G80
        start, end = at, {**at, **{a: words[a] for a in 'XYZ' if a in words}}
        # A canned cycle ends at the level it started from (G98).
        at = {**end, 'Z': start['Z']} if motion is None else end
        if tool is None:
            continue
        low = [words['Z']] if 'Z' in words else []
        if motion in ('G2', 'G3') and plane != 'G17' and 'K' in words:
            bottom = _arc_bottom(
                plane, motion.replace('G', 'G0'), start, end, words['I' if plane == 'G18' else 'J'], words['K']
            )
            if bottom is not None:
                low.append(bottom)
        if low:
            zmin[tool] = min(low + [zmin[tool]] if tool in zmin else low)
    return zmin


def post_x7(job, setup, *, machine, path, accept, program_number=None):
    """Post twice; only the second, final program is written to path.

    The first pass, to a private temporary file, finds each tool's lowest Z
    for the tool list, the operation each tool change starts and each tool's
    spindle start. accept is passed to Job.post_nc unchanged: name every
    finding you accept (for example {'unchecked_machine'}), or pass () to
    accept none."""
    if program_number is None:
        program_number = machine.program_number
    elif program_number != machine.program_number:
        machine = dataclasses.replace(machine, program_number=program_number)
    ops, spindles = [], []
    first = type(
        'X7PostFirst',
        (X7Post,),
        {'program_number': program_number, 'tool_zmin': {}, 'record_ops': ops, 'record_spindles': spindles},
    )
    with tempfile.TemporaryDirectory() as directory:
        draft = Path(directory) / 'first-pass.nc'
        job.post_nc(
            setup,
            machine=machine,
            path=draft,
            accept=set(accept),
            post=first,
            decoder=X7Decoder,
            lowering=LoweringOptions(native_arcs=True),
        )
        zmin = tool_zmin(draft.read_text())
    final = type(
        'X7PostFinal',
        (X7Post,),
        {'program_number': program_number, 'tool_zmin': zmin, 'tool_ops': tuple(ops), 'tool_spindles': tuple(spindles)},
    )
    return job.post_nc(
        setup,
        machine=machine,
        path=path,
        accept=set(accept),
        post=final,
        decoder=X7Decoder,
        lowering=LoweringOptions(native_arcs=True),
    )
