#!/usr/bin/env python3
"""Copies the capture adapter of the replay example for the matched benchmarks.

Prints it, for NOV3_CAPTURE_HELPERS:
python3 truck-benchmarks/scripts/replay_helpers.py > HELPERS.rs
"""
from pathlib import Path

REPLAY = Path(__file__).resolve().parents[2]/'truck-shapeops/examples/replay_occt_blend.rs'
# Each part starts at the first marker and stops before the second.
PARTS = (
    ('use serde_json::', '#[path = "replay_shell/mod.rs"]'),
    ('const TOL: f64', 'fn chamfer_angle_wire('),
    ('fn chamfer_distance_selection(', '#[cfg(test)]\nfn replay('),
    ('fn resolve_corner_preferences(', 'fn replay_task('),
)
# The replay needs this only in its tests, the benchmarks always.
IMPORT = '#[cfg(test)]\nfn import('


def helpers(source):
    def start(marker):
        if source.count('\n' + marker) != 1:
            raise ValueError(f'{REPLAY.name} needs exactly one line that starts with {marker!r}')
        return source.index('\n' + marker) + 1

    bounds = [start(marker) for part in PARTS for marker in part]
    if bounds != sorted(bounds) or not bounds[2] < start(IMPORT) < bounds[3]:
        raise ValueError(f'The parts of {REPLAY.name} are out of order')
    copied = ''.join(source[a:b] for a, b in zip(bounds[::2], bounds[1::2]))
    copied = copied.replace(IMPORT, IMPORT.split('\n')[1])
    if '#[cfg(test)]' in copied:
        raise ValueError(f'The parts of {REPLAY.name} hold more code that only its tests use')
    return copied


if __name__ == '__main__':
    print(helpers(REPLAY.read_text()), end='')
