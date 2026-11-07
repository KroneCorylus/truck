import json, os, statistics, subprocess, sys
E = os.path.dirname(os.path.abspath(__file__))
env = dict(os.environ, RAYON_NUM_THREADS='1', OMP_NUM_THREADS='1',
           LD_LIBRARY_PATH=os.path.join(E, '../occt-sdk/usr/lib64'))
engines = {'truck-new': 'truck-rim-new', 'truck-parent': 'truck-rim-parent', 'occt': 'occt-rim'}
records, rounds, samples = [], 5, 50
for d in ['0.2', '0.5']:
    for r in range(rounds):
        order = list(engines) if r % 2 == 0 else list(reversed(engines))
        for name in order:
            out = subprocess.run(['taskset', '-c', '2', os.path.join(E, engines[name]), str(samples), d],
                                 env=env, capture_output=True, text=True, check=True)
            ms = [json.loads(l)['ms'] for l in out.stdout.splitlines() if l.startswith('{') and '"warmup":false' in l.replace(' ', '')]
            assert len(ms) == samples, (name, out.stdout[-500:])
            records.append({'engine': name, 'd': d, 'round': r, 'ms': ms, 'qa': out.stderr.strip()})
with open(os.path.join(E, 'records.jsonl'), 'w') as f:
    for rec in records: f.write(json.dumps(rec) + '\n')
for d in ['0.2', '0.5']:
    for name in engines:
        rs = [x for x in records if x['engine'] == name and x['d'] == d]
        med = statistics.median(statistics.median(x['ms']) for x in rs)
        allms = sorted(m for x in rs for m in x['ms'])
        print(f"d={d} {name:13s} median {med:8.3f} ms  p95 {allms[int(0.95*len(allms))-1]:8.3f}  max {allms[-1]:8.3f}  n={len(allms)}  qa: {rs[-1]['qa'].splitlines()[-1]}")
