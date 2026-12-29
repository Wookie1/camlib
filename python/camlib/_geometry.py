"""Manifest-local surface sharing; exact coordinates/source/error, no mesh merging.

The native manifest binds definitions and references into its existing digest.
These helpers only transform transport; standalone operation dictionaries stay inline.
"""

import hashlib
import json
import re
import weakref


class _Array(list):
    """A mesh's coordinates or indices as read, one for all the readers of the same text (``loads``)."""

    __slots__ = ('__weakref__',)


_HELD = weakref.WeakValueDictionary()
_ARRAY = re.compile(r'(?<!\\)"(vertices|indices|triangles)": ?(?=\[\[)')
# Shorter arrays are read as any JSON is.
_LONG = 4096
_PLACE = '\x00array'


def loads(text):
    """``json.loads`` for a manifest or a setup's configuration, whose meshes are most of it: an equal array of numbers
    is read once and shared by everything that holds it, and let go with the last of them. The arrays are not to be
    changed in place; all else in the result is the caller's own."""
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
        written = text[start:end]
        if '"' in written or '{' in written:
            continue
        key = hashlib.blake2b(written.encode(), digest_size=20).digest()
        array = _HELD.get(key)
        if array is None:
            array = _HELD[key] = _Array(json.loads(written))
        parts += [text[at:start], json.dumps({_PLACE: len(arrays)})]
        arrays.append(array)
        at = end
    if not arrays:
        return json.loads(text)

    def place(value):
        return arrays[value[_PLACE]] if len(value) == 1 and _PLACE in value else value

    return json.loads(''.join((*parts, text[at:])), object_hook=place)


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
        encoded = json.dumps(facets, allow_nan=False, sort_keys=True, separators=(',', ':'))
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
