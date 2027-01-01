"""The helpers copied from the replay example; builds them, but runs no kernel operation."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import a6_matched
import g4_a5_matched
import nov3_matched
import replay_helpers


class ReplayHelpers(unittest.TestCase):
    def test_a_changed_boundary_is_refused(self):
        source = replay_helpers.REPLAY.read_text()
        for marker in (*(m for part in replay_helpers.PARTS for m in part), replay_helpers.IMPORT):
            line = '\n' + marker
            for name, changed in [('missing', source.replace(line, '\nrenamed')),
                                  ('repeated', source + line)]:
                with self.subTest(marker, change=name), self.assertRaises(ValueError) as error:
                    replay_helpers.helpers(changed)
                self.assertIn(repr(marker), str(error.exception))

    def test_moved_parts_and_other_test_code_are_refused(self):
        source = replay_helpers.REPLAY.read_text()
        last = source.index('\nfn resolve_corner_preferences(')
        with self.assertRaisesRegex(ValueError, 'out of order'):
            replay_helpers.helpers(source[last:] + source[:last])
        with self.assertRaisesRegex(ValueError, 'only its tests use'):
            replay_helpers.helpers(source.replace('\nfn as_wire(', '\n#[cfg(test)]\nfn as_wire('))

    def test_every_script_generates_helpers_that_build(self):
        for script in (a6_matched, g4_a5_matched, nov3_matched):
            name = script.__name__
            with self.subTest(name), tempfile.TemporaryDirectory() as folder:
                out = Path(folder)
                (out/'inputs.json').write_text('[]')
                with patch.object(script, 'run', side_effect=InterruptedError) as run, \
                        self.assertRaises(InterruptedError):
                    script.build(out)
                command, _, env = run.call_args.args
                self.assertEqual(command[:2] + command[-2:], ['cargo', 'build', '--example', name])
                env = dict(os.environ, NOV3_CAPTURE_HELPERS=env['NOV3_CAPTURE_HELPERS'])
                check = ['cargo', 'clippy', *command[2:], '--', '-D', 'warnings']
                done = subprocess.run(check, cwd=script.ROOT, env=env, capture_output=True, text=True)
                self.assertEqual(done.returncode, 0, done.stderr[-3000:])


if __name__ == '__main__':
    unittest.main()
