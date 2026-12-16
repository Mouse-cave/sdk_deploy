"""Read all paired starts. Python 3.10+, standard library only, no SDK required."""
from __future__ import annotations
import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
ARMS = ('stock', 'r2', 'candidate')
# SHA-256 of the ordered test inputs, independent of results.
DESIGN = {
    'lateral': (96, '70634502075537008ed575251cf3eaf5293e97d012914eed1451f5600668206b'),
    'rolling': (100, '3f7345ffe286b73f3ce01addd4158882cca20a77f7cf4cecbd3e280476508c15'),
    'traction': (32, '1d60670940078bc11f7b9c4ab5a7b9cfaa0eccedf43745f8e68fc0ae62e8c1db'),
}


def require(value, note):
    if not value:
        raise ValueError(note)


def unique(pairs):
    obj = dict(pairs)
    require(len(pairs) == len(obj), 'duplicate JSON key')
    return obj


def valid(x):
    return type(x) in (int, float) and math.isfinite(x)


def validate(item, case, label):
    if 'error' in item:
        require(set(item) == {'error'} and item['error'].startswith('instability at '),
                label + ' unrecognised simulation error')
        return
    for k in ('distance', 'speed', 'ripple', 'drift', 'yaw', 'tilt', 'stop', 'peak', 'slip'):
        require(valid(item[k]) and (k in ('distance', 'speed') or item[k] >= 0),
                label + ' invalid ' + k)
    for k in ('contact_ms', 'saturation'):
        require(type(item[k]) == int and item[k] >= 0, label + ' invalid count')
    for k in ('rms', 'released_rms'):
        require(len(item[k]) == 16 and all(valid(t) and 0 <= t <= item['peak']+1e-10
                                           for t in item[k]), label + ' invalid torques')
    if 'mm' not in case:
        hit = (.041 <= item['speed'] <= .059 and .39 <= item['distance'] <= .56
               and item['yaw'] < .07 and item['drift'] < .046)
        require(item['tracked'] is hit and 'passed' not in item, label + ' lateral score')
    elif case['mm']:
        gaps = [item[k] for k in ('gap_m', 'after_m')]
        require(all(map(valid, gaps)) and item['passed'] is (min(gaps) > .020)
                and 'tracked' not in item, label + ' rolling score')
    else:
        require(not any(k in item for k in ('tracked', 'passed', 'gap_m', 'after_m')),
                label + ' no step on flat ground')


def read(path, test, native):
    header = hashlib.sha256((HERE/'s10_level_walk.hpp').read_bytes()).hexdigest()
    rows = [json.loads(line, object_pairs_hook=unique) for line in path.read_text().splitlines()]
    count, expected = DESIGN[test]
    require(len(rows) == count, f'{test}: {len(rows)} starts, expected {count}')
    cases = [r['case'] for r in rows]
    encoded = json.dumps(cases, separators=(',', ':'), sort_keys=True).encode()
    require(hashlib.sha256(encoded).hexdigest() == expected, test + ': design changed')
    for i, row in enumerate(rows):
        key = f'{test} line {i+1}: '
        require(row['native'] is native and row['test'] == test and row['header'] == header,
                key + 'source or runner')
        require(set(row['results']) == set(ARMS), key + 'unpaired')
        for arm, item in row['results'].items():
            validate(item, row['case'], key + arm)
    return rows


def passed(item):
    return item.get('tracked', item.get('passed', False))


def describe(label, rows):
    print(label, len(rows), 'starts')
    flat = rows[0]['case'].get('mm') == 0
    for arm in ARMS:
        items = [r['results'][arm] for r in rows]
        ok = [t for t in items if 'error' not in t]
        score = 'n/a' if flat else f'{sum(map(passed, items))}/{len(rows)}'
        print(f'{arm:10} {score:>6}  unstable {len(items)-len(ok)}', end='')
        if ok:
            print(f"  contact {sum(r['contact_ms'] for r in ok)} ms"
                  f"  saturation {sum(r['saturation'] for r in ok)}"
                  f"  median travel {median(t['distance'] for t in ok):.4f} m"
                  f"  maxima yaw {max(t['yaw'] for t in ok):.4f} rad"
                  f", stop {max(t['stop'] for t in ok):.4f} m"
                  f", peak {max(t['peak'] for t in ok):.3f} Nm", end='')
        print()
    if not flat:
        hits = [(passed(r['results']['r2']), passed(r['results']['candidate'])) for r in rows]
        print('R2 -> candidate: gained', hits.count((False, True)),
              'lost', hits.count((True, False)))
    # Torque exposure is separate from tracking. Never hide exceptions or
    # average wheel and leg ratios, especially for small baseline torques.
    for field in ('rms', 'released_rms'):
        pairs = [(r['results']['stock'], r['results']['candidate']) for r in rows]
        ratios = [b/a for orig, new in pairs if field in orig and field in new
                  for a, b in zip(orig[field], new[field]) if a > 0]
        print(field, 'over stock', sum(x > 1 for x in ratios), '/', len(ratios),
              'max', round(max(ratios), 4) if ratios else None)


def summary(rows):
    if rows[0]['test'] == 'traction':
        describe('Grip changes', rows)
        for arm in ARMS:
            print(arm, 'by surface', [sum(passed(r['results'][arm]) for r in rows[j:j+8])
                                      for j in range(0, 32, 8)], 'out of 8')
        print('Candidate misses (configuration, sign)',
              [(r['case']['index'], r['case']['sign']) for r in rows
               if not passed(r['results']['candidate'])])
    elif 'mm' not in rows[0]['case']:
        describe('Lateral', rows)
        for status in (True, False):
            part = [r for r in rows if r['case']['si'] == status]
            print('SI' if status else 'POLICY', [sum(passed(r['results'][k]) for r in part)
                                                 for k in ARMS], '/', len(part))
        print('Miss indices', [r['case']['index'] for r in rows
                               if not passed(r['results']['candidate'])])
    else:
        for h in (0, 5, 8, 12, 30):
            describe(f'Rolling {h} mm', [r for r in rows if r['case']['mm'] == h])


def compare(a, b):
    require([r['case'] for r in a] == [r['case'] for r in b], 'different trials')
    for arm in ARMS:
        pairs = [(x['results'][arm], y['results'][arm]) for x, y in zip(a,b)]
        changed = [i+1 for i,(x,y) in enumerate(pairs)
                   if ('error' in x, passed(x)) != ('error' in y, passed(y))]
        diff = [abs(x['distance']-y['distance']) for x,y in pairs
                if 'error' not in x and 'error' not in y]
        print(arm, 'disagreeing lines', changed,
              'max abs travel difference (m)', max(diff, default=None))


def audit(root):
    for test in DESIGN:
        print(test, 'SDK C++')
        a = read(root / (test+'.jsonl'), test, True)
        summary(a)
        b = read(root / 'bridge' / (test+'.jsonl'), test, False)
        print('Cross-check against the separate bridge')
        compare(a,b)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('root', nargs='?', type=Path, default=HERE/'evidence')
    audit(p.parse_args().root)
