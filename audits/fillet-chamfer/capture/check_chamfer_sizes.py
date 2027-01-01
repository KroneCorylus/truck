"""Measure the chamfers of finished replays against the distances and angles that were requested.
The comparison with the native result has one absolute limit, so it says little about a small
chamfer. This check is separate: it changes neither that verdict nor any file of the replay.

Usage: python3 check_chamfer_sizes.py REPLAYED OUTPUT [CASE_GLOB], where REPLAYED is an output of
`replay_chamfers.py`, with WORKERS (default 4), CAPTURES, the captures that were replayed, and
TOOLS, the folder of the programs that `build.sh` makes."""
import collections, fnmatch, json, math, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CAPTURES = Path(os.environ.get('CAPTURES', ROOT / 'target/occt-capture-exact-knots-2026-10-24'))
TOOLS = Path(os.environ.get('TOOLS', ROOT / 'target/occt-size-tools'))
ENV = dict(os.environ, LD_LIBRARY_PATH=str(ROOT / 'target/occt-sdk/usr/lib64'))
REFERENCES = dict(plane=['origin', 'normal'], cylinder=['origin', 'axis', 'radius'],
                  cone=['apex', 'axis', 'half_angle_radians'], sample=['point', 'normal'])
SIZES = {'equal-distance': lambda s: [s['distance'], s['distance']],
         'two-distances': lambda s: s['distances'],
         'distance-angle': lambda s: [s['distance'], s['angle_degrees']]}
# Where `measure_chamfers` cuts each edge, as fractions of its parameters.
STATIONS = [i / 16 for i in range(1, 16)]


def load(path):
    """A JSON object, which is empty if the file has none."""
    try:
        found = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}
    return found if isinstance(found, dict) else {}


def oriented(edges):
    """The edges of a contour, each starting where the one before it ends."""
    edges = [list(edge) for edge in edges]
    touch = lambda a, b: math.dist(a, b) < 1e-6
    if len(edges) > 1 and not any(touch(edges[0][-1], edges[1][end]) for end in (0, -1)):
        edges[0].reverse()
    for edge, after in zip(edges, edges[1:]):
        if not touch(edge[-1], after[0]):
            after.reverse()
        if not touch(edge[-1], after[0]):
            raise ValueError('the contour is not connected')
    return edges


def reference(selection):
    """The kind of the face that has the first distance, and the numbers that describe it."""
    found = [kind for kind in REFERENCES if selection.get(f'reference_{kind}')]
    if selection['mode'] == 'equal-distance':
        return 'none', []
    if len(found) != 1:
        raise ValueError('no single reference face')
    fields = [selection[f'reference_{found[0]}'][field] for field in REFERENCES[found[0]]]
    lists = [field if isinstance(field, list) else [field] for field in fields]
    return found[0], [x for values in lists for x in values]


def request(task):
    """The applied selections of a captured chamfer, as `measure_chamfers` reads them."""
    selections = [s for s in task['selection'] if s['native_applied']]
    if task['operation'] != 'chamfer' or not selections:
        raise ValueError('no applied chamfer')
    lines = [[len(selections)]]
    for s in selections:
        if s['mode'] not in SIZES:
            raise ValueError(f'unknown mode {s["mode"]}')
        kind, geometry = reference(s)
        contour = [edge['points'] for edge in s['contour_edges']]
        if any(len(points) < 2 for points in contour):
            raise ValueError('an edge without two points')
        lines.append([s['mode'], *SIZES[s['mode']](s), kind, len(geometry), *geometry,
                      len(contour), contour.index(s['points'])])
        lines += [[len(edge), *(x for point in edge for x in point)] for edge in oriented(contour)]
    return ''.join(' '.join(map(str, line)) + '\n' for line in lines)


def number(value):
    return type(value) in (int, float) and 0. <= value < math.inf


def comparison(replay):
    """The verdict of the comparison, which is `missing` without both of its distances."""
    distances = replay.get('distances')
    if not isinstance(distances, list) or len(distances) != 2 or not all(map(number, distances)):
        return 'missing'
    return 'passed' if replay.get('after_pass') is True else 'failed'


def complete(measured, edges):
    """The sections of a measurement of so many edges, if none of them and no value is missing."""
    found = measured['sections']
    places = [(edge, at) for edge in range(edges) for at in STATIONS]
    whole = [(section['edge'], section['at']) for section in found] == places
    for section in found:
        if 'unclear' in section:
            whole &= isinstance(section['unclear'], str)
            continue
        for values in [section['requested'], section['allowed']]:
            whole &= len(values) == 2 and all(number(x) and x > 0. for x in values)
        for result in [section['native'], section['truck']]:
            values = [*result['distances'], result['bevel']]
            whole &= len(values) == 3 and all(x is None or number(x) for x in values)
    if not whole:
        raise ValueError('the measurement is not complete')
    return found


def clear(sections):
    return [section for section in sections if 'unclear' not in section]


def error(section, name):
    """The largest deviation from the request, as a fraction of what is allowed."""
    result, allowed = section[name], section['allowed']
    values = [*zip(result['distances'], section['requested'], allowed),
              (result['bevel'], 0., min(allowed))]
    return max(math.inf if value is None else abs(value - wanted) / limit
               for value, wanted, limit in values)


def verdict(sections, name):
    """`failed` if any clear section is wrong, and `passed` only if every edge has a clear one."""
    found = clear(sections)
    if not found:
        return 'not measured'
    if not all(error(section, name) <= 1. for section in found):
        return 'failed'
    edges = lambda sections: {section['edge'] for section in sections}
    return 'passed' if edges(found) == edges(sections) else 'partly measured'


def worst(sections, name):
    """The clear section that is furthest from the request."""
    section = max(clear(sections), key=lambda s: error(s, name), default=None)
    return section and dict(edge=section['edge'], at=section['at'], requested=section['requested'],
                            allowed=section['allowed'], **section[name])


def run(program, *arguments):
    """What a program writes to the file that is its last argument."""
    arguments[-1].unlink(missing_ok=True)
    done = subprocess.run([TOOLS / program, *arguments], env=ENV, capture_output=True, text=True,
                          errors='replace', timeout=300)
    if done.returncode:
        raise ValueError(f'{program} gave {done.returncode}: {done.stderr.strip()}')
    return arguments[-1].read_bytes()


def check(replayed, out, key):
    target = out / key
    target.parent.mkdir(parents=True, exist_ok=True)
    capture = lambda name: CAPTURES / f'{key}.{name}'
    file = lambda name: Path(f'{target}.{name}')
    words, truck = file('request.txt'), replayed / f'{key}.truck.step'
    result = dict(size='not measured', reference='not measured')
    # Whatever is missing or wrong in the files of a case, it is not measured and says why.
    try:
        # The capture says what was asked for. A replay may have been given something else.
        task = json.loads(capture('input.json').read_text())
        words.write_text(request(task))
        edges = sum(len(s['contour_edges']) for s in task['selection'] if s['native_applied'])

        def measure(native, output):
            measured = run('measure_chamfers', capture('input.brep'), words, native, truck, output)
            return complete(json.loads(measured), edges)

        sections = measure(capture('result.brep'), file('sizes.json'))
        kinds = collections.Counter(s.get('unclear', 'clear') for s in sections)
        result = dict(size=verdict(sections, 'truck'), reference=verdict(sections, 'native'),
                      sections=dict(kinds),
                      worst=worst(sections, 'truck'), reference_worst=worst(sections, 'native'))
        if result['reference'] == 'failed':
            result['general'] = dict(size='not measured')
            solid = file('general.brep')
            run('general_chamfer', capture('input.brep'), words, solid)
            size = verdict(measure(solid, file('general-sizes.json')), 'native')
            found = json.loads(run('compare_shapes', solid, truck, file('general-comparison.json')))
            result['general'] = dict(size=size, **{name: found[name] for name in [
                'native_valid', 'native_to_truck_max_distance', 'truck_to_native_max_distance',
                'native_volume', 'truck_volume']})
    except Exception as failure:
        result['error'] = f'{type(failure).__name__}: {failure}'
    return result


def main():
    replayed, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    pattern = sys.argv[3] if len(sys.argv) > 3 else '*'
    replays = load(replayed / 'summary.json')
    if not replays:
        raise SystemExit(f'no replay summary in {replayed}')
    for source in [replayed, CAPTURES.resolve()]:
        if out == source or out in source.parents or source in out.parents:
            raise SystemExit(f'the output needs a folder apart from {source}')
    # Without its capture a case cannot be told from a chamfer, and is not measured.
    chamfers = [key for key in sorted(replays) if fnmatch.fnmatch(key, pattern)
                and load(CAPTURES / f'{key}.input.json').get('operation', 'chamfer') == 'chamfer']
    for key in chamfers:
        if out not in (out / key).resolve().parents:
            raise SystemExit(f'{key} leaves the output folder')
    built = lambda key: replays[key].get('after') == 'operation-succeeded'
    keys = [key for key in chamfers if built(key)]
    with ThreadPoolExecutor(int(os.environ.get('WORKERS', '4'))) as pool:
        results = dict(zip(keys, pool.map(lambda key: check(replayed, out, key), keys)))
    for key, result in results.items():
        result['comparison'] = comparison(replays[key])
    missing = {key: dict(size='not constructed', replay=replays[key].get('after'))
               for key in chamfers if not built(key)}
    out.mkdir(parents=True, exist_ok=True)
    (out / 'summary.json').write_text(json.dumps({**results, **missing}, indent=1))
    print(len(results), 'constructed chamfers')
    for name in ['size', 'reference']:
        groups = collections.Counter((r[name], r['comparison']) for r in results.values())
        for (state, compared), count in sorted(groups.items()):
            print(f'{count:5} {name} {state}, comparison {compared}')
    for state, count in collections.Counter(r['replay'] for r in missing.values()).items():
        print(f'{count:5} not constructed, {state}')
    for key, r in results.items():
        if (r['size'], r['reference']) != ('passed', 'passed'):
            print(f'{key} size {r["size"]}, reference {r["reference"]}',
                  *(f'{name} {r[name]}' for name in ['sections', 'general', 'error'] if name in r))


if __name__ == '__main__':
    main()
