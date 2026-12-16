"""Cross-check the published JSON tables using Python 3.10+ (no simulator needed)."""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path

from audit_load import audit

HERE = Path(__file__).resolve().parent
AXES = ('forward', 'lateral', 'yaw')
WINDOWS = ('10', '16', '24', '30', '60')


def require(condition, note):
    if not condition:
        raise ValueError(note)


def read(folder, name):
    def reject(value):
        raise ValueError(f'{name}: non-finite number {value}')
    return json.loads((folder / (name + '.json')).read_text(encoding='utf-8'),
                      parse_constant=reject)


def check_report(folder, name, count, bridge=False):
    meta = read(folder, name + '-environment')
    runner, ref = ('test bridge', 'OFF') if bridge else ('S10PolicyRunner', 'PRISTINE')
    require(meta['interface'] == runner and meta['reference'] == ref, name + ': runner')
    sha = hashlib.sha256((HERE / 's10_level_walk.hpp').read_bytes()).hexdigest()
    require(meta['header_sha256'] == sha, name + ': different header')
    require((meta['physics_ms'], meta['control_ms'], meta['warmup_seconds']) ==
            (1, 20, 4.5), name + ': timing')
    rows = read(folder, name)
    require(len(rows) == count, f'{name}: expected {count} entries, got {len(rows)}')
    return rows


def nominal(folder):
    flat = check_report(folder, 'flat', 6)
    boundaries = check_report(folder, 'passthrough', 2)
    for mode in ('SI', 'POLICY'):
        b = boundaries[mode]
        require(b['gains_identical'] and b['enabled_differences'] > 0 and
                all(b[k + '_differences'] == 0 for k in ('warmup', 'flagged', 'idle')),
                mode + ': output boundary')
        for axis, name in enumerate(AXES):
            key = mode + '-' + name
            old, new = flat[key]['PRISTINE'], flat[key][mode]
            require(old['off_exact_match'], key + ': OFF differs')
            require(new['non_wheel_contact_ms'] == new['torque_limit_samples'] == 0,
                    key + ': contact or saturation')
            before, after = [x['full']['mean_start_frame'][axis] for x in (old, new)]
            steady = new['steady']['mean_body'][axis]
            require(after > .038 and abs(steady - .05) < .006, key + ': tracking')
            print(f'{key:16} 10 s {before:+.6f} -> {after:+.6f}   steady {steady:+.6f}')


def duty(folder):
    rows = check_report(folder, 'signed', 6)
    expect = set(itertools.product(AXES, (-1, 1)))
    require({(r['axis'], r['sign']) for r in rows} == expect, 'signed directions')
    worst = (0., '', 0, '', 0)
    for row in rows:
        name, sign = row['axis'], row['sign']
        axis = AXES.index(name)
        new = row['SI']
        require(new['non_wheel_contact_ms'] == new['torque_limit_samples'] == 0,
                name + ': long-run contact or saturation')
        require(not axis or new['min_cycle_peak_m'] > .010, name + ': clearance')
        high = 0.
        for t in WINDOWS:
            a = row['PRISTINE']['windows'][t]
            b = new['windows'][t]
            vel = b['mean_start_frame'][axis]
            require(abs(vel - .05 * sign) < .01, name + ': signed speed')
            expected = row['rms_ratio'][t]
            x, y = a['rms_torque'], b['rms_torque']
            require(len(x) == len(y) == len(expected) == 16, name + ': motor count')
            for motor, (old, now, saved) in enumerate(zip(x, y, expected)):
                require(old > 0 and 0 <= now <= old, f'{name} {t}s: RMS motor {motor}')
                ratio = now / old
                require(math.isclose(ratio, saved, rel_tol=1e-12), 'stored RMS ratio')
                high = max(high, ratio)
                worst = max(worst, (ratio, name, sign, t, motor))
        require(math.isclose(high, row['max_ratio'], rel_tol=1e-12), 'stored maximum')
        print(f'{name:8} {sign:+d}  max RMS ratio {high:.6f}')
    value, axis, sign, t, motor = worst
    print(f'480 comparisons. Highest {value:.6f}, {axis} {sign:+d}, {t}s, motor {motor}.')


def sequences(folder):
    rows = check_report(folder, 'sequences', 18)
    expected = set(itertools.product((0., .2, 2.), itertools.permutations(range(3))))
    require({(r['gap_seconds'], tuple(r['order'])) for r in rows} == expected,
            'missing command order or gap')
    high = 0.
    for row in rows:
        require(row['non_wheel_contact_ms'] == row['saturation'] == 0,
                'sequence: contact or saturation')
        require(len(row['tail_body_speeds']) == 3, 'sequence: incomplete legs')
        for axis, v in zip(row['order'], row['tail_body_speeds']):
            require(len(v) == 3, 'sequence: incomplete vector')
            for i, speed in enumerate(v):
                err = abs(speed - (.05 if i == axis else 0.))
                require(err < .01, 'sequence: tail velocity')
                high = max(high, err)
    print(f'18 sequences. Max absolute tail-component error {high:.6f}.')


def terrain(folder):
    ramps = check_report(folder, 'ramp', 4)
    require({(r['mode'], r['input_x']) for r in ramps} ==
            set(itertools.product(('SI', 'POLICY'), (.7, 1.))), 'ramp pairs')
    for r in ramps:
        require(r['identical'] and r['baseline_control'] == r['new_control']
                and r['baseline_qpos'] == r['new_qpos'], 'ramp bypass')
        require(r['cleared_marker'] == (r['max_z'] > .82 and r['end'][1] > 5.),
                'ramp marker')
    print('Ramp marker:', sum(r['cleared_marker'] for r in ramps), '/ 4 in both arms.')
    curbs = check_report(folder, 'curb', 8)
    require({(r['height_m'], r['x_cmd']) for r in curbs} ==
            set(itertools.product((.002, .005, .012, .030), (.05, .60))), 'curb cases')
    for r in curbs:
        a, b = r['PRISTINE'], r['SI']
        if r['x_cmd'] == .60:
            require(a['trajectory_sha256'] == b['trajectory_sha256'], 'curb bypass')
        for side in (a, b):
            require(side['past_marker'] == (side['end_x'] > .345 + .30), 'curb marker')
        require(not a['past_marker'] or b['past_marker'], 'lost curb marker')
    print('Low-speed frontal marker (mm) for PRISTINE / SI:',
          [[round(r['height_m']*1000) for r in curbs if
            r['x_cmd'] == .05 and r[k]['past_marker']] for k in ('PRISTINE', 'SI')])


def steps(folder, bridge=False):
    ref = 'OFF' if bridge else 'PRISTINE'
    for name, n in [('transverse', 108), ('sampled', 150)]:
        rows = check_report(folder, name, n, bridge)
        keys = {(r['sign'], r['edge_m'], r['height_m']) for r in rows}
        require(len(keys) == n and {k[0] for k in keys} == {-1, 1}, name + ': coverage')
        if name == 'transverse':
            require(keys == set(itertools.product(
                (-1, 1), (.193, .215, .235, .245, .266, .286, .302, .326, .355),
                (.002, .005, .008, .012, .015, .030))), 'fixed grid')
        for row in rows:
            a, b = row[ref], row['SI']
            for item in (a, b):
                hubs = item['wheel_centres_m']
                require(len(hubs) == 4 and
                        item['all_hubs_past'] == (min(hubs) > row['edge_m'] + .007),
                        name + ': hub geometry')
            require(b['saturation'] == b['non_wheel_contact_ms'] == 0 and
                    (not a['all_hubs_past'] or b['all_hubs_past']), name + ': regression')
            if bridge:
                require(b['overridden'] and not b['retriggered'], name + ': re-entry')
        for key in (ref, 'SI'):
            items = [row[key] for row in rows]
            print(f"{name} {key}: {sum(x['all_hubs_past'] for x in items)}/{n} past, "
                  f"max |yaw change| {max(x['max_abs_yaw_rad'] for x in items):.4f} rad, "
                  f"peak torque {max(x['peak_torque'] for x in items):.3f} Nm")
        if bridge:
            print('First stock output observed in',
                  sum(r['SI']['first_stock_tick'] is not None for r in rows), 'trials.')


def stress(folder):
    for name in ('stress_si', 'stress'):
        data = check_report(folder, name, 279, True)
        require(len({r['case'] for r in data}) == len(data), name + ': duplicate')
        print(f"{name}: {sum(r['non_wheel_contact_ms'] for r in data)} ms unexpected, "
              f"{sum(r['saturation'] for r in data)} saturated samples.")
        # A diagnostic only. Print weak responses even if the integration checks pass.
        for row in data:
            if 'tracked' in row and abs(row['tracked']) < .04:
                print(f"  {row['case']} tracked {row['tracked']:+.6f}")


def regression(folder):
    prior = read(folder, 'prior')
    first = 'bf01af7bf59db8f820ec6308f7ee1a0610064943227682e28d8f39ca81d646e9'
    sha = hashlib.sha256((HERE / 's10_level_walk.hpp').read_bytes()).hexdigest()
    require(prior['first_header'] == first and prior['current_header'] == sha,
            'prior: header fingerprint')
    positive_y = next(r for r in read(folder, 'signed')
                        if (r['axis'], r['sign']) == ('lateral', 1))
    transverse = next(r for r in read(folder, 'transverse')
                      if (r['sign'], r['edge_m'], r['height_m']) == (-1, .245, .008))
    for mode in ('PRISTINE', 'R1', 'SI'):
        row = prior[mode]
        step = row['negative_y_step']
        if mode != 'R1':
            require(row['positive_y_trajectory'] == positive_y[mode]['trajectory_sha256']
                    and step['trajectory_sha256'] == transverse[mode]['trajectory_sha256'],
                    mode + ': regression replay changed')
        ratios = [row[k]['rms_torque'][7] / prior['PRISTINE'][k]['rms_torque'][7]
                  for k in ('ten_seconds', 'sixty_seconds')]
        require(math.isclose(ratios[1], row['rms_ratios'][7], rel_tol=1e-12),
                mode + ': motor 7 ratio')
        print(f"{mode} motor 7 at 10/60 s: {ratios[0]:.6f}/{ratios[1]:.6f}. "
              f"Step unexpected contact {step['non_wheel_contact_ms']} ms, "
              f"all hubs past {step['all_hubs_past']}.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', nargs='?', type=Path, default=HERE / 'evidence')
    args = parser.parse_args()
    nominal(args.folder)
    duty(args.folder)
    sequences(args.folder)
    terrain(args.folder)
    steps(args.folder)
    regression(args.folder)
    steps(args.folder / 'bridge', True)
    stress(args.folder / 'bridge')
    audit(args.folder)
    print('Table checks completed. This does not check real hardware or temperatures.')


if __name__ == '__main__':
    main()
