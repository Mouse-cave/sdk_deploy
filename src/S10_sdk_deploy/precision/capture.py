"""Re-simulate the four scenes in the comparison film using the native SDK.

The optional local NPZ files contain coordinates, not streamed policy actions.
Reject a replay unless it reproduces the scores in the local native sweep.
"""
import argparse
import contextlib
import json
from pathlib import Path
import numpy as np
from audit_load import read, require
from baseline import NET, environment
from load_sweep import AXES, ZERO, model_for, score
from native import Runner
from simulator import Start, command_series, simulate

# (sweep, zero-based start, box height in mm). Keep unsuccessful examples.
SCENES = (('lateral', 8, None), ('rolling', 0, 12),
          ('lateral', 22, None), ('rolling', 0, 30))
ARMS = ('r2', 'candidate')


def cases(root):
    suites = {k: read(root/(k+'.jsonl'), k, True) for k in ('lateral', 'rolling')}
    for kind, idx, mm in SCENES:
        rows = [row for row in suites[kind] if row['case']['index'] == idx
                and row['case'].get('mm') == mm]
        require(len(rows) == 1, 'missing scene')
        yield rows[0]


def collect(programs, root):
    base, net = environment()
    with contextlib.ExitStack() as stack:
        runners = {}
        for name in ('R2-SI', 'R2-POLICY', 'SI', 'POLICY'):
            exe = (programs/('stream-'+name)).resolve()
            runners[name] = stack.enter_context(Runner([str(exe), str(NET)]))
        for scene, row in enumerate(cases(root)):
            c, kind = row['case'], row['test']
            model = model_for(c,base)
            axis = int(kind == 'lateral')
            seconds, stop = (10., 1.8) if axis else (20., 2.)
            commands = command_series((seconds,c['sign']*AXES[axis]), (stop,ZERO))
            streams = {}
            for arm in ARMS:
                exe = ('R2-' if arm == 'r2' else '') + ('SI' if c['si'] else 'POLICY')
                start = Start(model, net, warm=c['warm'], heading=c['heading'],
                              runner=runners[exe])
                run = simulate(start, None, commands, raw=c['si'],
                               delay=c['delay'], detailed=True)
                metrics = score(run, model, kind, c, seconds, stop)
                require(metrics == row['results'][arm], 'different result on replay')
                streams[arm] = run['qpos']
                streams[arm+'_pose'] = run['pose']
                print(scene, exe, 'matched travel (m)', round(metrics['distance'],5),
                      flush=True)
            np.savez_compressed(root/f'load-{scene}.npz', case=json.dumps(c), **streams)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('programs',type=Path)
    p.add_argument('root',type=Path)
    opt = p.parse_args()
    collect(opt.programs, opt.root)
