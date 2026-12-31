"""Replay every captured operation whose input is a shell instead of a solid, and compare the
results as shells. These results are separate from those of `replay_chamfers.py` for solids.

Usage: python3 replay_shells.py OUTPUT [CASE_GLOB], with WORKERS (default 4) and COMPARE, the
`compare_shells` program that `build.sh` makes."""
import collections, fnmatch, json, os, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
CAPTURES = {
    'exact-knots': ROOT / 'target/occt-capture-exact-knots-2026-10-24',
    'nine-case-cohort': ROOT / 'target/occt-capture-nine-case-cohort-2026-10-24',
}
REPLAY = ROOT / 'target/release/examples/replay_occt_blend'
COMPARE = Path(os.environ.get('COMPARE', ROOT / 'target/occt-distance-tree-plugin/compare_shells'))
ENV = dict(os.environ, LD_LIBRARY_PATH=str(ROOT / 'target/occt-sdk/usr/lib64'), RAYON_NUM_THREADS='1')
LIMIT = .001


COUNTS = ['solids', 'shells', 'faces', 'components', 'free_edges', 'free_loops']
SIZES = ['area', 'edge_length', 'free_length']


def load(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def table(value):
    return value if isinstance(value, dict) else {}


def is_count(value):
    """Whether it is a C int that counts something."""
    return type(value) is int and 0 <= value < 2**31


def is_size(value):
    """Whether it is a finite nonnegative number, which NaN, infinities and booleans are not."""
    return type(value) in (int, float) and 0 <= value <= sys.float_info.max


def within_limit(distance, samples):
    return is_size(distance) and distance <= LIMIT and is_count(samples) and samples > 0


def near(residual):
    """Whether both sampled distances stay within the limit, with samples in both directions."""
    residual = table(residual)
    return all(within_limit(residual.get(direction), residual.get(f'{direction}_samples'))
               for direction in ['native_to_truck', 'truck_to_native'])


def is_consistent(shape):
    """Whether every count and size is there and one surface can have them all."""
    if not all(is_count(shape.get(k)) for k in COUNTS):
        return False
    if not all(is_size(shape.get(k)) for k in SIZES):
        return False
    is_open = shape['free_edges'] > 0
    return (0 < shape['components'] <= shape['faces']
            and shape['area'] > 0 and shape['edge_length'] >= shape['free_length']
            and shape['free_loops'] <= shape['free_edges']
            and (shape['free_loops'] > 0) == (shape['free_length'] > 0) == is_open)


def checks(report, comparison):
    """Every condition for a pass. Anything missing, malformed or impossible fails."""
    result, comparison = table(table(report).get('result')), table(comparison)
    shapes = [table(comparison.get(k)) for k in ['native', 'truck']]
    native, truck = shapes
    measured = all(map(is_consistent, shapes))
    both = lambda key: all(s.get(key) is True for s in shapes)
    same = lambda key: measured and native[key] == truck[key]
    normals, boundary = table(comparison.get('normals')), comparison.get('boundary')
    cosine, samples = normals.get('minimum_cosine'), normals.get('samples')
    closed = measured and native['free_edges'] == truck['free_edges'] == 0
    return dict(
        constructed=result.get('status') == 'operation-succeeded',
        input_unchanged=result.get('input_unchanged') is True,
        geometry_consistent=result.get('geometry_consistent') is True,
        step_prepared=result.get('step_prepared') is True,
        measured=measured,
        valid=both('valid'),
        manifold=both('manifold') and both('oriented') and both('simple_boundary'),
        shell=measured and all(s['solids'] == 0 and s['shells'] == 1 for s in shapes),
        components=same('components'),
        # Truck splits closed edges on import, so only the loops can be counted.
        free_loops=same('free_loops'),
        # An offset by the limit changes the area by about the limit along every edge.
        area=measured and abs(native['area'] - truck['area'])
        <= LIMIT * min(s['edge_length'] for s in shapes),
        # Rounding can take the cosine of equal normals past 1.
        normals=is_size(cosine) and 0 < cosine <= 1 + 1e-9 and is_count(samples) and samples > 0,
        surface_distance=near(comparison.get('surface')),
        # Two closed shells have no boundary to measure.
        boundary_distance=boundary is None if closed else measured and near(boundary),
    )


def reference_off(comparison):
    """Whether the reference itself, and not the result, misses the rolling ball that defines a
    round. This explains a failure and never makes a pass."""
    errors = table(table(comparison).get('round'))
    native, samples = errors.get('native'), errors.get('native_samples')
    return (within_limit(errors.get('truck'), errors.get('truck_samples'))
            and is_size(native) and native > LIMIT and is_count(samples) and samples > 0)


def radius(task):
    """The radius if the capture is a fillet with a single one."""
    radii = {s.get('radius') for s in (task or {}).get('selection') or []}
    return radii.pop() if (task or {}).get('operation') == 'fillet' and len(radii) == 1 else None


def group(result):
    contour = result.get('contour')
    if 'contour' not in result:
        return 'not replayed'
    if result.get('input_closed'):
        return 'closed shell'
    if contour is None:
        return 'corner'
    if contour['closed']:
        return 'closed loop'
    return ['no free end', 'one free end', 'two free ends'][contour['ends_on_boundary']]


def execute(command, timeout):
    """Runs a program and returns why it failed, or None. What it wrote before does not count."""
    try:
        done = subprocess.run([str(part) for part in command], env=ENV, capture_output=True,
                              text=True, errors='replace', timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as failure:
        return str(failure)
    return f'exit code {done.returncode}: {done.stderr.strip()}' if done.returncode else None


def replay(prefix, target):
    """The reported result and the comparison with the native one, if both programs succeed."""
    for suffix in ['.truck.json', '.truck.step', '.comparison.json']:
        Path(f'{target}{suffix}').unlink(missing_ok=True)
    for suffix in ['.input.json', '.input.step']:
        shutil.copy(f'{prefix}{suffix}', f'{target}{suffix}')
    failure = execute([REPLAY, target, '--shell'], 120)
    result = table(table(load(f'{target}.truck.json')).get('result'))
    if failure or 'status' not in result:
        return dict(status='process-failed', error=failure or 'no valid report'), None
    if result.get('step_prepared') is not True:
        return result, None
    command = [COMPARE, f'{prefix}.result.brep', f'{target}.truck.step',
               f'{target}.comparison.json']
    if (size := radius(load(f'{target}.input.json'))) is not None:
        command += [f'{prefix}.input.brep', size]
    failure = execute(command, 300)
    comparison = None if failure else load(f'{target}.comparison.json')
    if comparison is None:
        result = dict(result, error=f'comparison failed: {failure or "no valid output"}')
    return result, comparison


def run(out, source, prefix):
    key = f'{source}/{prefix.relative_to(CAPTURES[source])}'
    target = out / key
    target.parent.mkdir(parents=True, exist_ok=True)
    try:
        result, comparison = replay(prefix, target)
        category = group(result)
    except Exception as error:  # One bad capture fails and does not stop the others.
        result, comparison = dict(status='harness-error', error=repr(error)), None
        category = 'not replayed'
    verdict = checks(dict(result=result), comparison)
    comparison = table(comparison)
    return key, dict(
        group=category, status=result['status'], passed=all(verdict.values()),
        failed_checks=[name for name, passed in verdict.items() if not passed],
        code=result.get('code'), error=result.get('error') or result.get('reason'),
        **{k: comparison.get(k)
           for k in ['native', 'truck', 'surface', 'boundary', 'normals', 'round']},
        reference_off=reference_off(comparison))


def tasks(pattern):
    """The captures of one shell. One without readable metadata stays, and fails on its replay."""
    for source, base in CAPTURES.items():
        if not base.is_dir():
            raise SystemExit(f'missing captures: {base}')
        for path in sorted(base.glob('**/capture/*.input.json')):
            if fnmatch.fnmatch(str(path.relative_to(base)), pattern):
                solids = table(load(path)).get('solids')
                if not is_count(solids) or solids == 0:
                    yield source, Path(str(path).removesuffix('.input.json'))


def main():
    out, pattern = Path(sys.argv[1]).resolve(), sys.argv[2] if len(sys.argv) > 2 else '*'
    selected = list(tasks(pattern))
    if not selected:
        raise SystemExit(f'no shell captures match {pattern}')
    with ThreadPoolExecutor(int(os.environ.get('WORKERS', '4'))) as pool:
        results = dict(pool.map(lambda task: run(out, *task), selected))
    (out / 'summary.json').write_text(json.dumps(results, indent=1))
    groups = collections.defaultdict(list)
    for result in results.values():
        groups[result['group']].append(result)
    built = lambda rs: sum(r['status'] == 'operation-succeeded' for r in rs)
    for name, members in sorted(groups.items()) + [('all', list(results.values()))]:
        print(f'{name}: {len(members)} captures, {built(members)} built, '
              f'{sum(r["passed"] for r in members)} passed')
    for key, r in sorted(results.items()):
        if not r['passed']:
            note = 'the reference misses the rolling ball' if r['reference_off'] else r['error'] or ''
            print(key, r['status'], r['code'] or '', r['failed_checks'][:4], note[:160])


if __name__ == '__main__':
    main()
