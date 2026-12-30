"""Manifest-local surface sharing; exact coordinates/source/error, no mesh merging.

The native manifest binds definitions and references into its existing digest.
These helpers only transform transport; standalone operation dictionaries stay inline.
"""

import hashlib
import json
import re
import weakref


class _Read(list):
    """An array read out, let go with the last that uses it."""

    __slots__ = ('__weakref__',)


class _Array(list):
    """A mesh's coordinates or indices, left as they are written (``loads``): where they stand in a text that is held
    anyway. Read out they are many times that, and a job only hands them on. It reads as the list it is written as, to
    ``json`` too, and is not to be changed. (A list by its type: what is in it is its text's, never the list's own.)"""

    __slots__ = ('_text', '_at', '_read', '_kept')

    def __init__(self, text, start, end):
        super().__init__()
        self._text, self._at, self._read, self._kept = text, (start, end), None, None

    def written(self):
        """Its text, without spaces."""
        text = self._text[self._at[0] : self._at[1]]
        return text.replace(' ', '') if ' ' in text else text

    def _list(self):
        read = self._kept or (self._read and self._read())
        if read is None:
            read = _Read(json.loads(self._text[self._at[0] : self._at[1]]))
            self._read = weakref.ref(read)
        return read

    def __iter__(self):
        return iter(self._list())

    def __reversed__(self):
        return reversed(self._list())

    def __len__(self):
        return len(self._list())

    def __bool__(self):
        return True

    def __getitem__(self, key):
        # One item is asked for as others will be.
        self._kept = self._list()
        return self._kept[key]

    def __contains__(self, value):
        return value in self._list()

    def __eq__(self, other):
        if isinstance(other, _Array):
            return other is self or self.written() == other.written() or self._list() == other._list()
        return self._list() == other

    def __ne__(self, other):
        return not self == other

    __hash__ = None

    def __repr__(self):
        return repr(self._list())

    def index(self, *given):
        return self._list().index(*given)

    def count(self, value):
        return self._list().count(value)

    def copy(self):
        return list(self._list())

    def __add__(self, other):
        return list(self._list()) + other

    def __copy__(self):
        return self

    def __deepcopy__(self, memo):
        return self

    def __reduce_ex__(self, protocol):
        return list, (list(self._list()),)

    def _fixed(self, *given, **named):
        raise TypeError("a mesh's numbers are not to be changed in place: take a copy of the list")

    append = extend = insert = remove = pop = clear = sort = reverse = _fixed
    __setitem__ = __delitem__ = __iadd__ = __imul__ = _fixed


_ARRAY = re.compile(r'(?<!\\)"(vertices|indices|triangles)": ?(?=\[\[)')
# Shorter arrays are read as any JSON is.
_LONG = 4096
_PLACE = '\x00array'
_PLACED = re.compile(r'\{"\\u0000array": ?(\d+)\}')


def loads(text):
    """``json.loads`` for a manifest or a setup's configuration, whose meshes are most of it: their numbers stay in the
    text, and are read when something looks at them (``_Array``). They are not to be changed in place; all else in the
    result is the caller's own."""
    return joined(*parted(text))


def parted(text):
    """A text without its meshes' numbers, and those: what ``joined`` reads, as often as it is asked."""
    if not isinstance(text, str):
        text = str(text, 'utf-8')
    parts, arrays, at = [], [], 0
    for match in _ARRAY.finditer(text):
        start = match.end()
        if start < at:
            continue
        closing = ']]]' if match[1] == 'triangles' else ']]'
        end = text.find(closing, start) + len(closing)
        if end - start < _LONG:
            continue
        if text.find('"', start, end) >= 0 or text.find('{', start, end) >= 0:
            continue
        parts += [text[at:start], json.dumps({_PLACE: len(arrays)})]
        arrays.append(_Array(text, start, end))
        at = end
    return (''.join((*parts, text[at:])) if arrays else text), arrays


def joined(text, arrays):
    if not arrays:
        return json.loads(text)

    def place(value):
        if len(value) == 1 and _PLACE in value:
            return arrays[value[_PLACE]]
        # An outline is points too, and is worked with: only a mesh has indices beside them.
        if isinstance(value.get('vertices'), _Array) and 'indices' not in value:
            value['vertices'] = json.loads(value['vertices'].written())
        return value

    return json.loads(text, object_hook=place)


def dumps(value, **options):
    """``json.dumps`` of what ``loads`` gave, or anything with some of it inside: its meshes' numbers are written as they
    are written already."""
    arrays = []

    def light(value):
        if isinstance(value, _Array):
            arrays.append(value)
            return {_PLACE: len(arrays) - 1}
        if isinstance(value, dict):
            return {k: light(v) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            # Points and other rows of numbers hold nothing.
            if value and not isinstance(value[0], (dict, list, tuple)):
                return value
            return [light(v) for v in value]
        return value

    text = json.dumps(light(value), **options)
    if not arrays:
        return text
    parts, at = [], 0
    for match in _PLACED.finditer(text):
        parts += [text[at : match.start()], arrays[int(match[1])].written()]
        at = match.end()
    return ''.join((*parts, text[at:]))


def _swarf_slots(op):
    if op.get('part') is not None:
        yield op, 'part'
    for wall in op.get('walls', ()):
        if 'surface' in wall:
            yield wall, 'surface'


def _slots(manifest):
    for op in manifest.get('operations', ()):
        key = 'target' if op.get('kind') == 'roughing' else 'surface'
        if op.get('kind') in ('roughing', 'parallel', 'waterline', 'flat', 'deburr', 'rotary_rough', 'rotary_finish'):
            if key in op:
                yield op, key
        if op.get('kind') in ('multiaxis_finish', 'multiaxis_contour'):
            for key in ('surface', 'part'):
                if key in op:
                    yield op, key
        if op.get('kind') == 'swarf':
            yield from _swarf_slots(op)
    config = manifest.get('verification') or {}
    for check in config.get('material', ()):
        target = check['target']
        if 'surface' in target:
            yield target, 'surface'
    if config.get('solid') is not None:
        yield config['solid'], 'surface'
    for walls in config.get('swarf', ()):
        yield from _swarf_slots(walls['operation'])


def _own_operation(op):
    """A copy whose meshes can be replaced without touching the authored dictionary."""
    op = dict(op)
    # A swarf operation in the checks' configuration has no kind.
    if op.get('kind', 'swarf') == 'swarf' and 'walls' in op:
        op['walls'] = [dict(wall) for wall in op['walls']]
    return op


def share_geometry(manifest):
    """Snapshot containers; intern equal wire meshes, preserving all metadata.

    Never mutate an authored dictionary. Equal meshes may be separate Python
    objects. JSON spelling distinguishes signed zero; no rounded geometry keys.
    The native reader validates the original mesh and resolves bounded references.
    """
    result = dict(manifest)
    if 'operations' in result:
        result['operations'] = [_own_operation(op) for op in result['operations']]
    if result.get('verification') is not None:
        config = result['verification'] = dict(result['verification'])
        config['material'] = [dict(check, target=dict(check['target'])) for check in config.get('material', ())]
        if config.get('solid') is not None:
            config['solid'] = dict(config['solid'])
        if config.get('swarf'):
            config['swarf'] = [dict(w, operation=_own_operation(w['operation'])) for w in config['swarf']]
    slots = list(_slots(result))
    if not slots:
        return result
    geometry, lookup = [], {}
    for container, key in slots:
        mesh = container[key]
        facets = {k: mesh[k] for k in ('triangles', 'vertices', 'indices') if k in mesh}
        encoded = dumps(facets, allow_nan=False, sort_keys=True, separators=(',', ':'))
        encoded = hashlib.sha256(encoded.encode()).digest()
        index = lookup.get(encoded)
        if index is None:
            index = len(geometry)
            if index >= 129:
                raise ValueError('shared geometry exceeds manifest limit')
            lookup[encoded] = index
            geometry.append(facets)
        container[key] = {k: v for k, v in mesh.items() if k not in facets}
        container[key]['geometry'] = index
    result['geometry'] = geometry
    return result


def resolve_geometry(manifest):
    """Expose ordinary inline definitions from a freshly decoded manifest.

    Uses share coordinate/index arrays; each keeps its own source/error metadata.
    The returned dictionary is detached from the retained canonical bytes.
    """
    geometry = manifest.pop('geometry', None)
    if geometry is None:
        return manifest
    if not isinstance(geometry, list):
        raise ValueError('invalid shared geometry table')
    used = set()
    for container, key in _slots(manifest):
        value = container[key]
        if isinstance(value, dict) and 'geometry' in value:
            index = value['geometry']
            if (
                set(value) != {'geometry', 'version', 'units', 'surface_error_mm', 'source'}
                or type(index) is not int
                or not 0 <= index < len(geometry)
            ):
                raise ValueError('invalid shared geometry reference')
            container[key] = {k: v for k, v in value.items() if k != 'geometry'}
            container[key].update(geometry[index])
            used.add(index)
    if len(used) != len(geometry):
        raise ValueError('unused shared geometry definition')
    return manifest
