"""A chamfer's size passes only if it was measured completely and every clear section fits."""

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

import check_chamfer_sizes as sizes

LINE = [[0., 0., 0.], [1., 0., 0.]]
NEXT = [[1., 0., 0.], [1.5, .2, 0.], [2., 1., 0.]]
LAST = [[2., 1., 0.], [2., 3., 0.]]
PLANE = dict(origin=[0., 0., 0.], normal=[0., 0., 1.])
SELECTION = dict(mode='two-distances', distances=[.008, .006], reference_plane=PLANE,
                 native_applied=True, points=LINE, contour_edges=[dict(points=LINE)])
TASK = dict(operation='chamfer', selection=[SELECTION])
RIGHT = dict(distances=[.008, .006], bevel=1e-9, angle=40.)
CLEAR = dict(edge=0, at=15 / 16, requested=[.008, .006], allowed=[8e-5, 6e-5], native=RIGHT,
             truck=RIGHT)
UNCLEAR = dict(edge=0, at=.1, unclear='a support ends')


def selected(**changes):
    return dict(TASK, selection=[dict(SELECTION, **changes)])


def measured(*sections):
    """A measurement with the same result in all sections of each edge."""
    return dict(schema_version=1, sections=[dict(section, at=at) for section in sections
                                            for at in sizes.STATIONS])


def section(edge=0, **changes):
    return dict(CLEAR, edge=edge, truck=dict(RIGHT, **changes))


class Request(unittest.TestCase):
    def test_writes_each_mode_and_reference(self):
        self.assertEqual(sizes.request(TASK), '1\n'
                         'two-distances 0.008 0.006 plane 6 0.0 0.0 0.0 0.0 0.0 1.0 1 0\n'
                         '2 0.0 0.0 0.0 1.0 0.0 0.0\n')
        head = lambda task: sizes.request(task).splitlines()[1]
        self.assertEqual(head(selected(mode='equal-distance', distance=.5)),
                         'equal-distance 0.5 0.5 none 0 1 0')
        angle = dict(mode='distance-angle', distance=.5, angle_degrees=30, reference_plane=None)
        for kind, face, numbers in [
                ('cylinder', dict(origin=[1, 2, 3], axis=[0, 0, 1], radius=4), '7 1 2 3 0 0 1 4'),
                ('cone', dict(apex=[1, 2, 3], axis=[0, 0, 1], half_angle_radians=.5),
                 '7 1 2 3 0 0 1 0.5'),
                ('sample', dict(point=[1, 2, 3], normal=[0, 0, 1]), '6 1 2 3 0 0 1')]:
            self.assertEqual(head(selected(**angle, **{f'reference_{kind}': face})),
                             f'distance-angle 0.5 30 {kind} {numbers} 1 0')

    def test_leaves_out_ignored_selections(self):
        ignored = dict(SELECTION, native_applied=False)
        self.assertEqual(sizes.request(dict(TASK, selection=[ignored, SELECTION])),
                         sizes.request(TASK))

    def test_refuses_what_it_cannot_judge(self):
        torn = [dict(points=LINE), dict(points=LAST)]
        for task in [dict(TASK, operation='fillet'), dict(TASK, selection=[]),
                     selected(native_applied=False), selected(mode='throat'),
                     selected(reference_plane=None),
                     selected(reference_sample=dict(point=[0, 0, 0], normal=[0, 0, 1])),
                     selected(points=NEXT), selected(contour_edges=torn),
                     *(selected(points=few, contour_edges=[dict(points=few), dict(points=LINE)])
                       for few in [[], LINE[:1]])]:
            with self.assertRaises(ValueError):
                sizes.request(task)

    def test_joins_a_contour_head_to_tail(self):
        wanted = [LINE, NEXT, LAST]
        for flips in range(8):
            given = [edge[::-1] if flips >> i & 1 else edge for i, edge in enumerate(wanted)]
            before = copy.deepcopy(given)
            self.assertEqual(sizes.oriented(given), wanted)
            self.assertEqual(given, before)
        loop = [LINE, [[1., 0., 0.], [.5, 1., 0.], [0., 0., 0.]]]
        self.assertEqual(sizes.oriented([loop[0], loop[1][::-1]]), loop)


class Verdict(unittest.TestCase):
    def verdict(self, *sections):
        return sizes.verdict(sections, 'truck')

    def test_needs_a_clear_section_on_every_edge(self):
        self.assertEqual(self.verdict(section(), UNCLEAR), 'passed')
        self.assertEqual(self.verdict(section(), section(1), dict(UNCLEAR, edge=1)), 'passed')
        self.assertEqual(self.verdict(section(), dict(UNCLEAR, edge=1)), 'partly measured')
        self.assertEqual(self.verdict(UNCLEAR), 'not measured')
        self.assertEqual(self.verdict(), 'not measured')

    def test_notices_every_wrong_value(self):
        pairs = [[.0088, .0066], [.0072, .0054], [.0104, .0078], [.0081, .006], [.008, .00607],
                 [.006, .008], [None, .006], [.008, None], [0., 0.]]
        for wrong in [*(dict(distances=pair) for pair in pairs), dict(bevel=7e-5),
                      dict(bevel=None)]:
            # One wrong section fails whatever the others say.
            found = self.verdict(section(), section(1, **wrong), dict(UNCLEAR, edge=2))
            self.assertEqual(found, 'failed', wrong)
        self.assertEqual(self.verdict(section(distances=[.00807, .00595], bevel=5e-5)), 'passed')

    def test_judges_the_reference_apart(self):
        off = dict(CLEAR, native=dict(RIGHT, distances=[.0147, .0019]))
        self.assertEqual(sizes.verdict([off], 'truck'), 'passed')
        self.assertEqual(sizes.verdict([off], 'native'), 'failed')

    def test_reports_the_worst_section(self):
        wrong = section(1, distances=[.0088, .006])
        found = sizes.worst([section(), wrong, UNCLEAR], 'truck')
        self.assertEqual((found['edge'], found['distances'], found['requested']),
                         (1, [.0088, .006], [.008, .006]))
        self.assertIsNone(sizes.worst([UNCLEAR], 'truck'))


class Check(unittest.TestCase):
    """Runs the driver with stand-ins for the programs."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.captures, self.replayed = self.root / 'captures', self.root / 'replayed'
        self.out = self.root / 'out'
        for key, task in [('a/1', TASK), ('a/2', TASK), ('b/1', dict(TASK, operation='fillet'))]:
            for base in [self.captures, self.replayed]:
                (base / key).parent.mkdir(parents=True, exist_ok=True)
                (base / f'{key}.input.json').write_text(json.dumps(task))
        self.replay = dict(after='operation-succeeded', after_pass=True, distances=[1e-7, 1e-7])
        failed = dict(after='operation-failed', after_pass=False, distances=[None, None])
        self.summarize({'a/1': self.replay, 'a/2': failed, 'b/1': self.replay})
        (self.root / 'tools').mkdir()
        for name, folder in [('CAPTURES', self.captures), ('TOOLS', self.root / 'tools')]:
            patch = mock.patch.object(sizes, name, folder)
            patch.start()
            self.addCleanup(patch.stop)

    def summarize(self, replays):
        (self.replayed / 'summary.json').write_text(json.dumps(replays))

    def use(self, body, program='measure_chamfers'):
        path = self.root / 'tools' / program
        path.write_text(f'#!{sys.executable}\nimport pathlib, sys\n{body}\n')
        path.chmod(0o755)

    def answer(self, measurement, program='measure_chamfers'):
        self.use(f'pathlib.Path(sys.argv[-1]).write_text({json.dumps(measurement)!r})', program)

    def run_main(self, *arguments):
        printed = io.StringIO()
        with mock.patch.object(sys, 'argv', ['', str(self.replayed), str(self.out), *arguments]), \
                contextlib.redirect_stdout(printed):
            sizes.main()
        return json.loads((self.out / 'summary.json').read_text()), printed.getvalue()

    def files(self):
        return {path: path.read_bytes() for path in self.root.rglob('*') if path.is_file()}

    def test_keeps_the_comparison_beside_a_failed_size(self):
        self.answer(measured(section(distances=[.0088, .0066])))
        before = self.files()
        summary, printed = self.run_main()
        self.assertEqual([summary['a/1'][k] for k in ['size', 'reference', 'comparison']],
                         ['failed', 'passed', 'passed'])
        self.assertIn('1 size failed, comparison passed', printed)
        self.assertLessEqual(before.items(), self.files().items())
        self.assertEqual(self.run_main('b/*')[0], {})

    def test_reads_the_request_from_the_capture(self):
        changed = selected(distances=[.0088, .0066])
        (self.replayed / 'a/1.input.json').write_text(json.dumps(changed))
        self.answer(measured(section()))
        self.run_main()
        self.assertEqual((self.out / 'a/1.request.txt').read_text(), sizes.request(TASK))

    def unmeasured(self, reason):
        result = self.run_main('a/1')[0]['a/1']
        self.assertEqual((result['size'], result['reference']), ('not measured',) * 2, reason)
        self.assertTrue(result['error'], reason)

    def test_a_program_that_fails_measures_nothing(self):
        self.answer(measured(section()))
        self.assertEqual(self.run_main()[0]['a/1']['size'], 'passed')
        for body in ['pass', 'sys.exit(1)', 'pathlib.Path(sys.argv[-1]).write_text("{}")',
                     'pathlib.Path(sys.argv[-1]).write_text("{"); sys.exit(1)']:
            self.use(body)
            self.unmeasured(body)
        (self.root / 'tools/measure_chamfers').unlink()
        self.unmeasured('no program')

    def test_an_incomplete_measurement_does_not_pass(self):
        broken = [dict(CLEAR, **{name: pair}) for name in ['requested', 'allowed']
                  for pair in [[], [.008], [.008, 0.], [.008, -1.], [.008, math.nan],
                               [math.inf, .006], [.008, '6'], [True, .006], [.008, None], None]]
        broken += [section(**changes) for changes in [
            dict(distances=[]), dict(distances=[.008]), dict(distances=[.008, .006, .006]),
            dict(distances=[.008, math.nan]), dict(distances=[.008, -.006]),
            dict(distances=[.008, '6']), dict(distances=None), dict(bevel=math.nan),
            dict(bevel=-1e-9), dict(bevel=False)]]
        for name in CLEAR:
            broken.append({key: value for key, value in CLEAR.items() if key != name})
        broken += [dict(CLEAR, truck=dict(distances=[.008, .006])), dict(CLEAR, native={}),
                   dict(UNCLEAR, unclear=None), dict(CLEAR, edge=1), [], None]
        whole = measured(section())['sections']
        for sections in [*([*whole[:-1], one] for one in broken), whole[:-1], [*whole, whole[0]],
                         [*whole[:-1], whole[0]],
                         [], None]:
            self.answer(dict(sections=sections))
            self.unmeasured(sections and sections[-1])
        self.answer(whole)
        self.unmeasured('no object')

    def test_shows_what_is_missing(self):
        self.answer(measured(section()))
        self.summarize({'a/1': dict(self.replay, after_pass=False, distances=[None, None]),
                        'a/2': dict(after='operation-failed'), 'gone/1': self.replay})
        summary, printed = self.run_main()
        self.assertEqual((summary['a/1']['size'], summary['a/1']['comparison']),
                         ('passed', 'missing'))
        self.assertEqual(summary['a/2'], dict(size='not constructed', replay='operation-failed'))
        self.assertEqual(summary['gone/1']['size'], 'not measured')
        self.assertIn('2 constructed chamfers', printed)
        self.assertIn('1 not constructed, operation-failed', printed)
        self.assertIn('gone/1 size not measured', printed)

    def test_the_comparison_needs_both_distances(self):
        self.answer(measured(section()))
        broken = [None, [], [1e-7], [1e-7, None], [1e-7, math.nan], [math.inf, 1e-7], [1e-7, -1e-7],
                  ['0', '0'], [True, True], [1e-7] * 3, {}, {'0': 0., '1': 0.}, 1e-7, '00']
        for replay in [*(dict(self.replay, distances=distances) for distances in broken),
                       {name: self.replay[name] for name in ['after', 'after_pass']}]:
            self.summarize({'a/1': replay})
            result = self.run_main()[0]['a/1']
            self.assertEqual((result['size'], result['comparison']), ('passed', 'missing'), replay)
        for passed in [False, None, 'true', 1]:
            self.summarize({'a/1': dict(self.replay, after_pass=passed)})
            result = self.run_main()[0]['a/1']
            self.assertEqual((result['size'], result['comparison']), ('passed', 'failed'), passed)

    def test_tries_the_general_path_where_the_reference_misses(self):
        off = measured(dict(CLEAR, native=dict(RIGHT, distances=[.0147, .0019])))
        right = json.dumps(measured(section()))
        self.use(f'general = "general" in sys.argv[3]\npathlib.Path(sys.argv[-1]).write_text('
                 f'{right!r} if general else {json.dumps(off)!r})')
        found = dict(native_valid=True, native_to_truck_max_distance=1e-9, native_volume=1.,
                     truck_to_native_max_distance=2e-9, truck_volume=1., other=0)
        self.answer(found, 'compare_shapes')
        result = self.run_main()[0]['a/1']
        self.assertEqual(result['general'], dict(size='not measured'))
        self.assertTrue(result['error'])
        self.answer('a solid', 'general_chamfer')
        result = self.run_main()[0]['a/1']
        self.assertEqual((result['size'], result['reference']), ('passed', 'failed'))
        del found['other']
        self.assertEqual(result['general'], dict(found, size='passed'))

    def test_refuses_to_write_over_its_inputs(self):
        self.answer(measured(section()))
        before = self.files()
        for base in [self.replayed, self.captures]:
            for self.out in [base, base / 'a', base / 'sizes', self.root]:
                with self.assertRaises(SystemExit):
                    self.run_main()
        self.out = self.root / 'out'
        for key in ['../captures/a/1', str(self.captures / 'a/1'), 'a/../../replayed/a/1', '.']:
            self.summarize({'a/1': self.replay, key: self.replay})
            with self.assertRaises(SystemExit):
                self.run_main()
        self.summarize(json.loads(before[self.replayed / 'summary.json']))
        self.assertEqual(self.files(), before)
        self.out.mkdir()
        (self.out / 'a').symlink_to(self.captures / 'a')
        with self.assertRaises(SystemExit):
            self.run_main()


if __name__ == '__main__':
    unittest.main()
