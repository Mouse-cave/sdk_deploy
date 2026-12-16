"""Replay two regressions with the upstream, first submission and current C++ runners."""
import argparse
from collections import Counter
import hashlib
from pathlib import Path
from unittest.mock import patch

import numpy as np
import simulator
from baseline import NET, environment
from native import Runner
from simulator import Start, command_series, measure, simulate
from verify import Y, ZERO, digest, save, side_metrics, side_model

FIRST = 'bf01af7bf59db8f820ec6308f7ee1a0610064943227682e28d8f39ca81d646e9'


def compare(program):
    nominal, net = environment()
    step = side_model(-1, .245, .008)
    bodies = Counter()
    update = simulator.contact_metrics

    def log_contacts(m, d, wheel_map, force, slip, buf):
        bad = update(m, d, wheel_map, force, slip, buf)
        if bad:
            # One count per body pair and millisecond, even for several contact points.
            pairs = set()
            for c in d.contact:
                ids = m.geom_bodyid[c.geom]
                if all(ids):
                    pairs.add('/'.join(sorted(m.body(int(j)).name for j in ids)))
            bodies.update(pairs)
        return bad

    with Runner([str(program.resolve()), str(NET)]) as pipe:
        run = simulate(Start(nominal, net, runner=pipe), None,
                       command_series((60., Y), (2., ZERO)), raw=True)
        long = measure(run, 0., 60.)
        first = measure(run, 0., 10.)
        with patch.object(simulator, 'contact_metrics', log_contacts):
            hit = simulate(Start(step, net, runner=pipe), None,
                           command_series((20., -Y)), raw=True)
        curb = side_metrics(step, hit, -1, .245)
        curb['self_contact_ms_by_pair'] = dict(bodies)
    return dict(ten_seconds=first, sixty_seconds=long,
                positive_y_trajectory=digest(run['qpos']), negative_y_step=curb)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('native_dir', type=Path)
    parser.add_argument('prior_binary', type=Path)
    parser.add_argument('prior_header', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    prior = hashlib.sha256(args.prior_header.read_bytes()).hexdigest()
    if prior != FIRST:
        raise ValueError('Expecting header from ea234515')
    now = Path(__file__).with_name('s10_level_walk.hpp')
    results = dict(first_header=prior,
                   current_header=hashlib.sha256(now.read_bytes()).hexdigest())
    for label, program in [('PRISTINE', args.native_dir / 'stream-PRISTINE'),
                           ('R1', args.prior_binary), ('SI', args.native_dir / 'stream-SI')]:
        row = compare(program)
        results[label] = row
        torques = np.array(row['sixty_seconds']['rms_torque'])
        old = np.array(results['PRISTINE']['sixty_seconds']['rms_torque'])
        row['rms_ratios'] = (torques / old).tolist()
        print(label, 'motor 7 RMS ratio', row['rms_ratios'][7],
              'self contact (ms)', row['negative_y_step']['self_contact_ms_by_pair'],
              flush=True)
    args.output.mkdir(exist_ok=True, parents=True)
    save(args.output / 'prior.json', results)


if __name__ == '__main__':
    main()
