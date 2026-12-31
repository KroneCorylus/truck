"""A shell replay passes only with every measurement present, finite and within its limit."""

import contextlib
import copy
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

import replay_shells
from replay_shells import checks, group, near, radius, reference_off

SHAPE = dict(valid=True, manifold=True, oriented=True, simple_boundary=True, solids=0, shells=1,
             faces=3, components=1, free_edges=6, free_loops=1, free_length=12., edge_length=20.,
             area=30.)
CLOSED = dict(SHAPE, free_edges=0, free_loops=0, free_length=0)
DISTANCES = dict(native_to_truck=1e-5, native_to_truck_samples=50,
                 truck_to_native=2e-5, truck_to_native_samples=60)
REPORT = dict(result=dict(status='operation-succeeded', input_unchanged=True,
                          geometry_consistent=True, step_prepared=True))
COMPARISON = dict(native=SHAPE, truck=dict(SHAPE), surface=DISTANCES, boundary=dict(DISTANCES),
                  normals=dict(minimum_cosine=.99, samples=40))
COUNTS = ['solids', 'shells', 'faces', 'components', 'free_edges', 'free_loops']


def leaves(value, path=()):
    if isinstance(value, dict):
        for key, inner in value.items():
            yield from leaves(inner, path + (key,))
    else:
        yield path


def changed(value, path, new):
    result = copy.deepcopy(value)
    at = result
    for key in path[:-1]:
        at = at[key]
    if new is None:
        del at[path[-1]]
    else:
        at[path[-1]] = new
    return result


def put(value, path, new):
    """Like `changed`, but sets None instead of removing the entry."""
    result = copy.deepcopy(value)
    at = result
    for key in path[:-1]:
        at = at[key]
    at[path[-1]] = new
    return result


def passes(report, comparison):
    return all(checks(report, comparison).values())


class PassTests(unittest.TestCase):
    def test_a_complete_match_passes(self):
        self.assertTrue(passes(REPORT, COMPARISON))

    def test_anything_missing_fails(self):
        for path in leaves(REPORT):
            self.assertFalse(passes(changed(REPORT, path, None), COMPARISON), path)
        for path in leaves(COMPARISON):
            self.assertFalse(passes(REPORT, changed(COMPARISON, path, None)), path)
        for name in COMPARISON:
            self.assertFalse(passes(REPORT, changed(COMPARISON, (name,), None)), name)
        for nothing in [None, {}, [], 'text', 1, dict(result=[]), dict(native=[SHAPE])]:
            self.assertFalse(passes(nothing, COMPARISON))
            self.assertFalse(passes(REPORT, nothing))

    def test_a_malformed_value_fails_even_on_both_sides(self):
        for path in leaves(COMPARISON):
            for bad in [None, 'text', '0', [], {}, math.nan, math.inf, -1, 10**400]:
                self.assertFalse(passes(REPORT, put(COMPARISON, path, bad)), (path, bad))
        for key in SHAPE:
            for bad in ['text', [], math.nan, math.inf, -1, 10**400]:
                both = put(put(COMPARISON, ('native', key), bad), ('truck', key), bad)
                self.assertFalse(passes(REPORT, both), (key, bad))

    def test_counts_are_integers(self):
        samples = [p for p in leaves(COMPARISON) if 'samples' in p[-1]]
        self.assertEqual(len(samples), 5)
        for path in samples:
            for bad in [True, 0, 40.5, 40.]:
                self.assertFalse(passes(REPORT, put(COMPARISON, path, bad)), (path, bad))
        for key in COUNTS:
            for bad in [bool(SHAPE[key]), SHAPE[key] + .5, float(SHAPE[key])]:
                both = put(put(COMPARISON, ('native', key), bad), ('truck', key), bad)
                self.assertFalse(passes(REPORT, both), (key, bad))

    def test_impossible_shapes_fail_on_both_sides(self):
        for impossible in [dict(area=0), dict(edge_length=0), dict(components=0), dict(faces=0),
                           dict(components=4), dict(free_loops=0), dict(free_loops=7),
                           dict(free_length=0), dict(free_length=21.), dict(free_edges=0)]:
            shape = dict(SHAPE, **impossible)
            comparison = dict(COMPARISON, native=shape, truck=dict(shape))
            self.assertFalse(passes(REPORT, comparison), impossible)
        for side in ['native', 'truck']:
            self.assertFalse(passes(REPORT, put(COMPARISON, (side, 'area'), 0)))

    def test_normals_agree_in_direction(self):
        for cosine, agree in [(1, True), (1 + 1e-12, True), (1e-3, True), (0, False),
                              (-1, False), (1.01, False), (math.inf, False), (True, False)]:
            comparison = put(COMPARISON, ('normals', 'minimum_cosine'), cosine)
            self.assertEqual(passes(REPORT, comparison), agree, cosine)

    def test_invalid_numbers_fail(self):
        for path in [('surface', 'native_to_truck'), ('surface', 'truck_to_native'),
                     ('boundary', 'native_to_truck'), ('boundary', 'truck_to_native'),
                     ('native', 'area'), ('truck', 'area'),
                     ('native', 'edge_length'), ('truck', 'edge_length')]:
            for bad in [math.nan, math.inf, -1e-9, '0', True]:
                self.assertFalse(passes(REPORT, changed(COMPARISON, path, bad)), (path, bad))

    def test_each_limit_applies(self):
        for path, bad in [(('surface', 'native_to_truck'), .00101),
                          (('boundary', 'truck_to_native'), .00101),
                          (('truck', 'area'), 30.03), (('truck', 'free_loops'), 2),
                          (('truck', 'components'), 2), (('truck', 'solids'), 1),
                          (('truck', 'shells'), 2), (('truck', 'oriented'), False),
                          (('normals', 'minimum_cosine'), -.99),
                          (('normals', 'minimum_cosine'), math.nan)]:
            self.assertFalse(passes(REPORT, changed(COMPARISON, path, bad)), (path, bad))

    def test_only_closed_shells_need_no_boundary(self):
        closed = dict(COMPARISON, native=CLOSED, truck=dict(CLOSED), boundary=None)
        self.assertTrue(passes(REPORT, closed))
        del closed['boundary']
        self.assertTrue(passes(REPORT, closed))
        self.assertFalse(passes(REPORT, dict(closed, boundary=DISTANCES)))
        self.assertFalse(passes(REPORT, dict(closed, native=SHAPE, truck=dict(SHAPE))))
        for side in ['native', 'truck']:
            self.assertFalse(passes(REPORT, dict(closed, **{side: SHAPE})))
            self.assertFalse(passes(REPORT, dict(COMPARISON, **{side: CLOSED})))
        # A shell without free edges has no boundary loops either.
        looped = dict(CLOSED, free_loops=1)
        self.assertFalse(passes(REPORT, dict(closed, native=looped, truck=dict(looped))))

    def test_distances_need_samples(self):
        self.assertTrue(near(DISTANCES))
        self.assertFalse(near(changed(DISTANCES, ('truck_to_native_samples',), 0)))


class NoteTests(unittest.TestCase):
    def test_a_wrong_reference_explains_a_failure_but_is_no_pass(self):
        measured = dict(native=6.2, native_samples=75, truck=2e-4, truck_samples=75)
        comparison = dict(changed(COMPARISON, ('surface', 'native_to_truck'), 1.7), round=measured)
        self.assertTrue(reference_off(comparison))
        self.assertFalse(passes(REPORT, comparison))
        for path, value in [(('native',), 1e-4), (('truck',), .01), (('truck',), math.nan),
                            (('truck_samples',), 0), (('native',), None), (('native',), math.inf),
                            (('native',), True), (('native_samples',), 0),
                            (('truck_samples',), 75.5)]:
            self.assertFalse(reference_off(dict(comparison, round=changed(measured, path, value))))
        for nothing in [COMPARISON, None, [], dict(round=None), dict(round=[1])]:
            self.assertFalse(reference_off(nothing))

    def test_only_fillets_of_one_size_have_a_radius(self):
        fillet = lambda *radii: dict(operation='fillet', selection=[dict(radius=r) for r in radii])
        self.assertEqual(radius(fillet(2., 2.)), 2.)
        self.assertIsNone(radius(fillet(2., 3.)))
        self.assertIsNone(radius(dict(operation='chamfer', selection=[dict(distance=1.)])))

    def test_groups_follow_the_contour(self):
        ends = lambda n: dict(contour=dict(closed=False, ends_on_boundary=n))
        self.assertEqual([group(ends(n)) for n in range(3)],
                         ['no free end', 'one free end', 'two free ends'])
        self.assertEqual(group(dict(contour=None)), 'corner')
        self.assertEqual(group(dict(status='input-import-failed')), 'not replayed')


GOOD_REPORT = dict(result=dict(REPORT['result'], contour=dict(closed=False, ends_on_boundary=1)))


class RunTests(unittest.TestCase):
    """Runs shell scripts in place of the two programs."""

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.prefix = self.root / 'source/case/capture/001'
        self.prefix.parent.mkdir(parents=True)
        for suffix, text in [('.input.json', json.dumps(dict(solids=0, operation='chamfer'))),
                             ('.input.step', 'step'), ('.result.brep', 'brep')]:
            Path(f'{self.prefix}{suffix}').write_text(text)
        self.report, self.comparison = json.dumps(GOOD_REPORT), json.dumps(COMPARISON)
        self.programs()

    def programs(self, replay='exit 0', compare='exit 0'):
        """Both write their whole output before `replay` or `compare` ends them."""
        for name, text in [('report', self.report), ('comparison', self.comparison)]:
            (self.root / name).write_text(text)
        scripts = dict(
            REPLAY=f'cp "{self.root}/report" "$1.truck.json"\necho > "$1.truck.step"\n{replay}',
            COMPARE=f'cp "{self.root}/comparison" "$3"\n{compare}')
        for name, script in scripts.items():
            path = self.root / name
            path.write_text(f'#!/bin/sh\n{script}\n')
            path.chmod(0o755)
            self.replace(name, path)
        self.replace('CAPTURES', dict(source=self.root / 'source'))

    def replace(self, name, value):
        patch = mock.patch.object(replay_shells, name, value)
        patch.start()
        self.addCleanup(patch.stop)

    def result(self):
        return replay_shells.run(self.root / 'out', 'source', self.prefix)[1]

    def assert_fails(self, status, error):
        result = self.result()
        self.assertFalse(result['passed'])
        self.assertEqual(result['status'], status)
        self.assertIn(error, result['error'])

    def test_two_good_outputs_pass(self):
        result = self.result()
        self.assertTrue(result['passed'], result)
        self.assertEqual((result['group'], result['error']), ('one free end', None))

    def test_a_program_that_fails_after_writing_does_not_pass(self):
        for end, error in [('echo broken >&2; exit 3', 'exit code 3: broken'),
                           ('kill -SEGV $$', 'exit code -11')]:
            self.programs(replay=end)
            self.assert_fails('process-failed', error)
            self.programs(compare=end)
            self.assert_fails('operation-succeeded', error)

    def test_a_missing_program_does_not_pass(self):
        self.replace('COMPARE', self.root / 'absent')
        self.assert_fails('operation-succeeded', 'absent')
        self.replace('REPLAY', self.root / 'absent')
        self.assert_fails('process-failed', 'absent')

    def test_malformed_outputs_do_not_pass(self):
        for bad in ['', '{', 'null', '[]', '1', '"text"', '{}', '{"result": []}', '\0']:
            self.report, self.comparison = bad, json.dumps(COMPARISON)
            self.programs()
            self.assertFalse(self.result()['passed'], bad)
            self.report, self.comparison = json.dumps(GOOD_REPORT), bad
            self.programs()
            self.assertFalse(self.result()['passed'], bad)

    def test_earlier_outputs_do_not_pass(self):
        self.assertTrue(self.result()['passed'])
        for name in ['REPLAY', 'COMPARE']:
            self.programs()
            (self.root / name).write_text('#!/bin/sh\n')
            self.assertFalse(self.result()['passed'], name)

    def test_a_bad_capture_fails_without_stopping_the_others(self):
        for name, content in [('a.input.json', '{'), ('b.input.json', '{"solids": 0}')]:
            (self.prefix.parent / name).write_text(content)
        (self.prefix.parent / 'solid.input.json').write_text('{"solids": 1}')
        with mock.patch.object(sys, 'argv', ['', str(self.root / 'out')]), \
                contextlib.redirect_stdout(io.StringIO()):
            replay_shells.main()
        summary = json.loads((self.root / 'out/summary.json').read_text())
        self.assertEqual({Path(k).name: r['passed'] for k, r in summary.items()},
                         {'001': True, 'a': False, 'b': False})
        self.assertIn('FileNotFoundError', summary['source/case/capture/b']['error'])

    def test_a_run_without_captures_is_an_error(self):
        for captures, pattern in [(self.root / 'source', 'nothing'), (self.root / 'absent', '*')]:
            self.replace('CAPTURES', dict(source=captures))
            with mock.patch.object(sys, 'argv', ['', str(self.root / 'out'), pattern]), \
                    self.assertRaises(SystemExit) as end:
                replay_shells.main()
            self.assertIsInstance(end.exception.code, str)


if __name__ == '__main__':
    unittest.main()
