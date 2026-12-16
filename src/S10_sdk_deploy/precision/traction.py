"""A post-design sensitivity check for left/right grip and joint friction.

These are hypothetical disturbances. No S10 hardware estimates are implied.
"""
import argparse
from contextlib import ExitStack
import copy
import hashlib
import json
from pathlib import Path
import tempfile

from baseline import environment, NET
from load_sweep import (
    AXES, ZERO, Runner, Start, WHEEL_IDS, build, command_series, load, mj,
    score, simulate,
)

GRIP = ((1., 1., 1., 1.), (1.45,)*4, (1.3,.55,1.3,.55), (.55,1.3,1.3,.55))
LOSS = ((0.,0.), (.35,0.), (.12,.025), (.35,.1))
ARMS = ('stock','r2','candidate')


def surface(base, grip, drag):
    m = copy.copy(base)
    # The contact mix uses the larger of the two equal-priority sliding
    # coefficients. Set the floor to the minimum rather than masking a wheel.
    wheel = {m.body(n).id:i for i,n in enumerate(WHEEL_IDS)}
    hits = [0]*4
    for j in range(m.ngeom):
        if not (m.geom_contype[j] or m.geom_conaffinity[j]):
            continue
        body = m.geom_bodyid[j]
        if body == 0:
            m.geom_friction[j,0] = min(grip)
        elif body in wheel:
            hits[wheel[body]] += 1
            m.geom_friction[j,0] = grip[wheel[body]]
    if hits != [1]*4:
        raise ValueError('Wheel collision geometry changed')
    joint, rim = drag
    m.dof_frictionloss[6:] = [joint,joint,joint,rim]*4
    mj.mj_setConst(m,mj.MjData(m))
    return m


def run(base, net, objects, native):
    for g, grip in enumerate(GRIP):
        for d, loss in enumerate(LOSS):
            model = surface(base, grip, loss)
            for sign in (1,-1):
                case = dict(index=len(LOSS)*g+d, sign=sign, grip=grip, loss=loss)
                commands = command_series((10.,sign*AXES[1]),(1.8,ZERO))
                results = {}
                for label in ARMS:
                    obj = objects[label]
                    start = Start(model,net,runner=obj if native else None)
                    try:
                        sim = simulate(start,None if native else obj,commands,raw=True)
                        results[label] = score(sim,model,'lateral',case,10.,1.8)
                    except RuntimeError as exc:
                        if not str(exc).startswith('instability at '):
                            raise
                        results[label] = dict(error=str(exc))
                yield dict(case=case,results=results)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    ways = p.add_mutually_exclusive_group(required=True)
    ways.add_argument('--native-dir',type=Path)
    ways.add_argument('--prior-lib',type=Path)
    p.add_argument('outfile',type=Path)
    args = p.parse_args()
    base,net = environment()
    native = args.native_dir is not None
    header = Path(__file__).with_name('s10_level_walk.hpp')
    fingerprint = hashlib.sha256(header.read_bytes()).hexdigest()
    with ExitStack() as stack:
        if native:
            objects = {}
            for k,exe in zip(ARMS,('PRISTINE','R2-SI','SI')):
                cmd = [(args.native_dir/('stream-'+exe)).resolve(),str(NET)]
                objects[k] = stack.enter_context(Runner(list(map(str,cmd))))
        else:
            here = stack.enter_context(tempfile.TemporaryDirectory())
            objects = dict(stock=None,r2=load(args.prior_lib.resolve()),candidate=build(here))
        with args.outfile.open('x',encoding='utf-8') as out:
            for i, row in enumerate(run(base,net,objects,native)):
                obj = dict(test='traction', header=fingerprint,native=native,
                           mujoco=mj.__version__,**row)
                out.write(json.dumps(obj,allow_nan=False,separators=(',',':'))+'\n')
                out.flush()
                if i%4 == 3:
                    print(i+1, 'of 32',flush=True)
        if hashlib.sha256(header.read_bytes()).hexdigest() != fingerprint:
            raise ValueError('Header changed during simulation')


if __name__ == '__main__':
    main()
