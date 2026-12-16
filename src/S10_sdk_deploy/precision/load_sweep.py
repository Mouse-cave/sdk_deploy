"""Pair unmodified SDK, R2 and candidate on the same offline MuJoCo starts.

An intentionally separate protocol from the nominal six-direction table.
World truth, contact and test parameters are only used to configure or score
rollouts. They are not passed to LevelWalk.
"""
from __future__ import annotations
import argparse
import contextlib
import copy
import hashlib
import json
import math
import random
import tempfile
from pathlib import Path
from xml.sax.saxutils import escape

import mujoco as mj
import numpy as np
from baseline import NET, XML, environment
from native import Runner
from simulator import (AXES, TICK, WHEEL_IDS, Start, build, command_series,
                       load, measure, simulate)

HERE = Path(__file__).resolve().parent
ZERO = np.zeros(3)
RUNS = ('stock', 'r2', 'candidate')
TRIALS = {'lateral': 96, 'rolling': 100}


def models(kind):
    # Seeds chosen after tuning. Keep all cases, including failed starts.
    rng = random.Random(47083 if kind == 'lateral' else 50297)
    if kind == 'lateral':
        for i in range(TRIALS[kind]):
            yield dict(index=i, sign=1-2*(i%2), mass=round(rng.uniform(0.,1.6),4),
                       dy=round(rng.uniform(-.018,.018),6),
                       mu=round(rng.uniform(.50,1.16),4), warm=rng.choice((225,264,300)),
                       heading=round(rng.uniform(-math.pi,math.pi),6),
                       delay=rng.randint(0,16), si=(i%4<2))
    else:
        for i in range(TRIALS[kind]//5):
            setup = dict(index=i, sign=1-2*(i%2), mass=rng.choice((0.,.5,1.,1.5)),
                         mu=round(rng.uniform(.54,1.1),4), warm=225, heading=0.,
                         edge=round(rng.uniform(.24,.41),5), delay=rng.randint(0,10),
                         skew=round(rng.uniform(-.12,.12),5), si=True)
            for h in (0,5,8,12,30):
                yield dict(setup, mm=h)


def model_for(case, base):
    if case.get('mm'):
        sign, a = case['sign'], case['skew']
        h, x = case['mm']/2000., case['edge']
        p = f'{sign*(x+.88*math.cos(a))} {sign*.88*math.sin(a)} {h}'
        q = f'{math.cos(a/2)} 0 0 {math.sin(a/2)}'
        step = (f'<geom name="curb" type="box" pos="{p}" quat="{q}" '
                f'size=".88 1 {h}" friction="{case["mu"]} .01 .001"/>')
        path = escape(str((XML.parent/'../meshes').resolve())+'/', {'"':'&quot;'})
        xml = XML.read_text().replace('meshdir="../meshes/"',f'meshdir="{path}"')
        m = mj.MjModel.from_xml_string(xml.replace('</worldbody>', step+'</worldbody>'))
        m.opt.timestep = .001
        assert m.geom('curb').id >= 0
    else:
        m = copy.copy(base)
    m.body_mass[1] += case['mass']
    m.body_ipos[1,1] += case.get('dy',0.)
    # External surface friction for the fore/aft box. Vary all sliding
    # coefficients together only in the lateral experiment.
    if 'dy' in case:
        m.geom_friction[:,0] = case['mu']
    mj.mj_setConst(m, mj.MjData(m))
    return m


def worst_hub(m, qpos, case):
    d = mj.MjData(m)
    d.qpos[:] = qpos
    mj.mj_forward(m,d)
    a = case['skew']
    normal = case['sign']*np.array([math.cos(a),math.sin(a)])
    return min(float(d.xpos[m.body(w).id,:2]@normal)-case['edge']*math.cos(a)
               for w in WHEEL_IDS)


def score(run, m, kind, case, seconds, stop):
    axis = int(kind=='lateral')
    full = measure(run,0.,seconds)
    late = measure(run,seconds-4.96,seconds)
    release = measure(run,seconds,seconds+stop)
    sign = case['sign']
    effort = run['effort']
    row = dict(distance=sign*full['delta_start_frame'][axis],
               speed=sign*late['mean_body'][axis], ripple=late['std_body'][axis],
               drift=full['max_abs_delta'][1-axis], yaw=full['max_abs_delta'][2],
               tilt=float(np.abs(run['pose'][:,3:5]).max()),
               stop=release['max_abs_delta'][axis],
               peak=float(abs(effort).max()), rms=full['rms_torque'],
               released_rms=release['rms_torque'], slip=full['weighted_slip'],
               contact_ms=run['unexpected'], saturation=run['saturated'])
    if axis:
        row['tracked'] = (.041<=row['speed']<=.059 and .39<=row['distance']<=.56
                          and row['yaw']<.07 and row['drift']<.046)
    elif case['mm']:
        n = round(seconds/TICK)
        row['gap_m'] = worst_hub(m,run['qpos'][n-1],case)
        row['after_m'] = worst_hub(m,run['qpos'][-1],case)
        row['passed'] = min(row['gap_m'],row['after_m'])>.020
    return row


def run_case(kind, case, base, net, variants, native):
    axis = int(kind=='lateral')
    seconds, stop = (10.,1.8) if axis else (20.,2.)
    u = command_series((seconds,case['sign']*AXES[axis]),(stop,ZERO))
    m = model_for(case,base)
    rows = {}
    for label in RUNS:
        mode = label if label=='stock' else label+('-SI' if case['si'] else '-POLICY')
        obj = variants[mode]
        try:
            initial = Start(m,net,warm=case['warm'],heading=case['heading'],
                            runner=obj if native else None)
            trace = simulate(initial,None if native else obj,u,raw=case['si'],
                             delay=case['delay'],detailed=True)
            rows[label] = score(trace,m,kind,case,seconds,stop)
        except RuntimeError as e:
            if not str(e).startswith('instability at '):
                raise
            rows[label] = {'error':str(e)}
    return dict(case=case,results=rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ways = ap.add_mutually_exclusive_group(required=True)
    ways.add_argument('--native-dir', type=Path, help='Runner executables for all three builds')
    ways.add_argument('--prior-lib', type=Path, help='R2 bridge built from the prior revision')
    ap.add_argument('test',choices=TRIALS)
    ap.add_argument('output',type=Path)
    args = ap.parse_args()
    src = (HERE/'s10_level_walk.hpp').read_bytes()
    rows = list(models(args.test))
    assert len(rows)==TRIALS[args.test]
    native = args.native_dir is not None
    env = dict(test=args.test,header=hashlib.sha256(src).hexdigest(),
               native=native,mujoco=mj.__version__,numpy=np.__version__)
    args.output.parent.mkdir(exist_ok=True,parents=True)
    with contextlib.ExitStack() as stack:
        if native:
            variants = {}
            for name,exe in [('stock','PRISTINE'),('r2-SI','R2-SI'),('r2-POLICY','R2-POLICY'),
                             ('candidate-SI','SI'),('candidate-POLICY','POLICY')]:
                if args.test=='rolling' and name.endswith('-POLICY'):
                    continue
                program = (args.native_dir/('stream-'+exe)).resolve()
                variants[name] = stack.enter_context(Runner([str(program),str(NET)]))
        else:
            old = load(str(args.prior_lib.resolve()))
            new = build(stack.enter_context(tempfile.TemporaryDirectory()))
            variants = {'stock':None,'r2-SI':old,'r2-POLICY':old,
                        'candidate-SI':new,'candidate-POLICY':new}
        model, net = environment()
        with args.output.open('x',encoding='utf-8') as out:
            for count, case in enumerate(rows,1):
                row = dict(env,**run_case(args.test,case,model,net,variants,native))
                out.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')
                out.flush()
                if count%10==0 or count==len(rows):
                    print(count,'of',len(rows),flush=True)
    if src!=(HERE/'s10_level_walk.hpp').read_bytes():
        raise RuntimeError('Source changed during the experiment')


if __name__=='__main__':
    main()
