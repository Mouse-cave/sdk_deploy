"""Reproduce the flat, stopping and terrain comparisons without a ROS node."""
import argparse
import contextlib
import copy
import hashlib
import itertools
import json
import math
from pathlib import Path
import tempfile

import mujoco as mj
import numpy as np
import onnxruntime as ort

from baseline import XML, NET, environment
from simulator import AXES, Start, TICK, WHEEL_IDS, build, command_series, measure, simulate
from native import Runner

ZERO = np.zeros(3)
X, Y, TURN = AXES
STRIDE = 62
HERE = Path(__file__).resolve().parent


def digest(a):
    return hashlib.sha256(np.ascontiguousarray(a, dtype='<f8').tobytes()).hexdigest()


def save(path, data):
    text = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)
    path.write_text(text+'\n', encoding='utf-8')


class TestBed:
    def __init__(self, out, native_dir, context):
        self.out = out
        self.runners = {}
        self.m, self.net = environment()
        self.lib = None
        if native_dir:
            for key in ['OFF','SI','POLICY','PRISTINE']:
                exe = native_dir / ('stream-'+key)
                if key == 'PRISTINE' and not exe.is_file():
                    continue
                self.runners[key] = context.enter_context(Runner([str(exe),str(NET)]))
        else:
            folder = context.enter_context(tempfile.TemporaryDirectory())
            self.lib = build(folder)
        self.ref = 'PRISTINE' if 'PRISTINE' in self.runners else 'OFF'
        self.fast_start = Start(self.m, self.net)

    def test(self, mode, commands, *, raw, model=None, heading=0., xy=(0.,0.),
             warm=225, detailed=True, **kwargs):
        if model is None and not self.runners and heading==0. and xy==(0.,0.) and warm==225:
            start = self.fast_start
        else:
            start = Start(self.m if model is None else model, self.net, warm, heading,
                          xy=xy, runner=self.runners.get(mode))
        lib = None if mode in ('OFF','PRISTINE') else self.lib
        assert mode in (self.ref,'OFF',('SI' if raw else 'POLICY'))
        return simulate(start, lib, commands, raw=raw, detailed=detailed, **kwargs)


def nominal(bed, record=False):
    report = {}
    for mode in ['SI','POLICY']:
        raw = mode=='SI'
        for axis, name in enumerate(['forward','lateral','yaw']):
            series = command_series((10.,AXES[axis]),(1.8,ZERO))
            pair = {}
            for which in [bed.ref,mode]:
                run = bed.test(which,series,raw=raw)
                full = measure(run,0.,10.)
                steady = measure(run,3.8,10.)  # exactly five stride periods
                stop = measure(run,10.,11.8)
                heights = run['height'][190:500].reshape(5, STRIDE, 4)
                summary = {
                    'full':full,'steady':steady,'release':stop,
                    'steady_min_cycle_peak_clearance':float(heights.max(1).min()),
                    'non_wheel_contact_ms':run['unexpected'],
                    'torque_limit_samples':run['saturated'],
                    'control_sha256':digest(run['control']),
                    'trajectory_sha256':digest(run['qpos']),
                }
                if which == bed.ref and bed.ref != 'OFF':
                    off = bed.test('OFF',series,raw=raw,detailed=False)
                    same = all(np.array_equal(run[key],off[key]) for key in
                               ['control','qpos','effort'])
                    summary['off_exact_match'] = same
                    assert same, (mode,name,'OFF regression')
                if which != bed.ref:
                    assert run['saturated']==0 and run['unexpected']==0, (mode,name,'contacts')
                    assert abs(steady['mean_body'][axis]-.05)<.006, (mode,name,'tracking')
                    assert full['mean_start_frame'][axis]>.038, (mode,name,'displacement')
                    if axis != 0:
                        assert summary['steady_min_cycle_peak_clearance']>.010, (mode,name,'lift')
                    if axis != 2:
                        assert full['max_abs_delta'][2]<.035, (mode,name,'heading')
                    assert max(stop['max_abs_delta'][:2])<.025, (mode,name,'stop')
                pair[which]=summary
                if record:
                    np.savez_compressed(bed.out/(mode+'-'+name+'-'+which+'.npz'),
                                        qpos=run['qpos'],pose=run['pose'],rates=run['rates'],
                                        effort=run['effort'].astype('f4'),
                                        force=run['force'].astype('f4'),
                                        slip=run['slip'].astype('f4'),height=run['height'])
                print(mode,name,which,'10 s',round(full['mean_start_frame'][axis],5),
                      '5 cycles',round(steady['mean_body'][axis],5),flush=True)
            report[mode+'-'+name]=pair
            save(bed.out/'flat.json',report)


def terrain(bed):
    # S10_track includes the same S10.xml, the manufacturer's scene and the
    # waypoint overlay. Start on the centerline and drive the first ramp only.
    path = XML.with_name('S10_track.xml')
    m = mj.MjModel.from_xml_path(str(path))
    m.opt.timestep=.001
    assert m.nu==16 and m.body('base_link').id==1
    results = []
    for mode in ['SI','POLICY']:
        for speed in [.7,1.]:
            seq = command_series((10./speed,(speed,0,0)))
            options = dict(raw=mode=='SI', model=m, heading=math.pi/2+.052,
                           xy=(0.,-2.5),detailed=False)
            a = bed.test(bed.ref,seq,**options)
            b = bed.test(mode,seq,**options)
            same = all(np.array_equal(a[key],b[key]) for key in ('qpos','control','effort'))
            record = dict(mode=mode,input_x=speed,seconds=len(seq)*TICK,identical=same,
                          end=b['pose'][-1,:3].tolist(),max_z=float(b['pose'][:,2].max()),
                          baseline_control=digest(a['control']),new_control=digest(b['control']),
                          baseline_qpos=digest(a['qpos']),new_qpos=digest(b['qpos']))
            print('ramp',mode,speed,'same',same,'end',record['end'],flush=True)
            # Equality is a regression check; it does not imply a successful climb.
            record['cleared_marker'] = bool(record['max_z']>.82 and record['end'][1]>5.)
            results.append(record)
            save(bed.out/'ramp.json',results)
    print('ramp pairs past marker',sum(v['cleared_marker'] for v in results),'of',len(results))
    assert all(v['identical'] for v in results), 'native bypass changed a trajectory'
    assert any(v['cleared_marker'] for v in results), 'no traversals in either arm'


def curb(bed):
    # Synthetic, level, full-width thresholds. Keep geometry fixed between arms.
    left = .345
    all_rows = []
    for level in [.002,.005,.012,.030]:
        xml = XML.read_text().replace('meshdir="../meshes/"',
                  'meshdir="'+str((XML.parent/'../meshes').resolve())+'/"')
        xml = xml.replace('</worldbody>',f'<geom name="curb" type="box" '
            f'pos="{left+.88} 0 {level/2}" size=".88 1 {level/2}" '
            'friction="1 .01 .001"/></worldbody>')
        model = mj.MjModel.from_xml_string(xml)
        model.opt.timestep = .001
        for x_cmd, run_time in [(.05,20.),(.60,2.05)]:
            seq = command_series((run_time,(x_cmd,0.,0.)))
            row = dict(height_m=level, x_cmd=x_cmd, seconds=len(seq)*TICK)
            for mode in (bed.ref, 'SI'):
                t=bed.test(mode,seq,raw=True,model=model,detailed=False)
                x = t['pose'][:,0]
                row[mode] = dict(start_x=float(x[0]), end_x=float(x[-1]),
                                 past_marker=bool(x[-1] > left+.30),
                                 peak_torque=float(abs(t['effort']).max()),
                                 trajectory_sha256=digest(t['qpos']))
            print('threshold',level,x_cmd,[(mode,round(row[mode]['end_x'],4))
                  for mode in (bed.ref,'SI')],flush=True)
            if x_cmd>.1:
                assert row[bed.ref]['trajectory_sha256']==row['SI']['trajectory_sha256']
            assert not row[bed.ref]['past_marker'] or row['SI']['past_marker']
            all_rows.append(row)
            save(bed.out/'curb.json',all_rows)


def compact(run):
    active = int(run['active'].sum()) if not run['native'] else None
    return dict(ticks=len(run['active']),overridden=active,
                max_tilt=float(np.max(abs(run['pose'][:,3:5]))),
                peak_torque=float(np.max(abs(run['effort']))),
                saturation=run['saturated'], non_wheel_contact_ms=run['unexpected'],
                final_speed=float(np.linalg.norm(run['rates'][-10:,:2].mean(0))))


def stress(bed, raw=False):
    assert not bed.runners, 'Stress uses the local bridge, including injected IMU noise'
    filename = 'stress_si.json' if raw else 'stress.json'
    rows=[]
    def trial(label,seq,**kw):
        run = bed.test('SI' if raw else 'POLICY',seq,raw=raw,**kw)
        item = compact(run)
        item['case'] = label
        rows.append(item)
        return item,run

    for axis,cmd in enumerate(AXES):
        for sign in [-1.,1.]:
            for lag in (0,5,10,15,19):
                row,t = trial(f'latency/{axis}/{sign}/{lag}',
                              command_series((8.6,cmd*sign),(1.6,ZERO)),
                              heading=3.10,delay=lag,noise=1.)
                row['tracked'] = measure(t,3.64,8.6)['mean_body'][axis]
        if axis != 0:
            for phase in range(0,62,2):
                cut = 3.8 + phase*TICK
                row,t = trial(f'stop/{axis}/{phase}', command_series((cut,cmd),(1.6,ZERO)))
                row['excursion'] = measure(t,cut,cut+1.6)['max_abs_delta']
        for sign in [-1.,1.]:
            for time in (3.96,4.12,4.28,4.44,4.60,4.76,4.92,5.08):
                row,t = trial(f'reverse/{axis}/{sign}/{time}',
                               command_series((time,cmd*sign),(3.2,-cmd*sign),(1.8,ZERO)))
                row['reversed'] = measure(t,time+1.9,time+3.14)['mean_body'][axis]
        for tt in (3.90,4.06,4.22,4.38,4.54,4.70,4.86,5.02):
            row,t = trial(f'exit/{axis}/{tt}',command_series((tt,cmd),(2.,(0.6,0.,0.))))
            row['delta'] = measure(t,tt,tt+2.)['delta_start_frame']
        print('delay, stop, reversal and exit',axis,flush=True)
        save(bed.out/filename,rows)

    choices = [Y,-Y,TURN,-TURN,X,-X,ZERO,Y*.85+TURN,-Y+TURN]
    for seed in range(100):
        rng=np.random.default_rng(72+seed)
        indices=rng.integers(len(choices),size=8)
        steps=[(dt,choices[i]) for dt,i in zip(rng.uniform(.16,2.3,len(indices)),indices)]
        trial(f'mixed/{seed}',command_series(*steps,(1.4,ZERO)),delay=5)
    for i,(kg,y,friction) in enumerate([(1.,0.,1.),(1.5,.01,1.),(0.,-.02,1.),
                                        (0.,.02,.6),(.5,0.,.4)]):
        model=copy.copy(bed.m)
        model.body_mass[1]+=kg
        model.body_ipos[1,1]+=y
        model.geom_friction[:,0]=friction
        mj.mj_setConst(model,mj.MjData(model))
        for axis,cmd in enumerate(AXES):
            row,t=trial(f'mass/{i}/{axis}',command_series((7.,cmd),(1.5,ZERO)),model=model)
            row['tracked'] = measure(t,3.28,7.)['mean_body'][axis]
    save(bed.out/filename,rows)
    print('stress trajectories',len(rows),'saturated',sum(i['saturation'] for i in rows),
          'peak tilt',max(i['max_tilt'] for i in rows),flush=True)
    assert not any(i['saturation'] or i['non_wheel_contact_ms'] for i in rows)


def sequences(bed):
    """Repeat commands on one controller without calling OnEnter between axes."""
    trials = []
    for gap in (0., .2, 2.):
        for axes in itertools.permutations(range(3)):
            blocks = [part for i in axes for part in ((6., AXES[i]), (gap, ZERO))]
            run = bed.test('SI', command_series(*blocks), raw=True)
            row = compact(run)
            row.update(gap_seconds=gap, order=list(axes), tail_body_speeds=[])
            for k, axis in enumerate(axes):
                end = (6. + gap)*k+6.
                rates = measure(run, end-2.48, end)['mean_body']
                row['tail_body_speeds'].append(rates)
            trials.append(row)
        print('sequences gap', gap, 'total trials', len(trials), flush=True)
        save(bed.out/'sequences.json', trials)
    for row in trials:
        assert not row['saturation'] and not row['non_wheel_contact_ms']
        for axis, rates in zip(row['order'], row['tail_body_speeds']):
            assert np.max(np.abs(np.array(rates) - AXES[axis])) < .01, row


def sustained(bed):
    """A longer duty sample, not a motor temperature model."""
    results = {}
    for axis, name in enumerate(['forward', 'lateral', 'yaw']):
        commands = command_series((60., AXES[axis]), (2., ZERO))
        for mode in (bed.ref, 'SI'):
            run = bed.test(mode, commands, raw=True)
            item = dict(full=measure(run, 0., 60.), release=measure(run, 60., 62.),
                        torque_limit_samples=run['saturated'],
                        non_wheel_contact_ms=run['unexpected'],
                        trajectory_sha256=digest(run['qpos']))
            results[name+'-'+mode] = item
            save(bed.out/'sustained.json', results)
            print(name, mode, '60 s mean', item['full']['mean_start_frame'][axis],
                  'max tilt', max(item['full']['angle_peaks']), flush=True)
            if mode == 'SI':
                assert not run['saturated'] and not run['unexpected']
                assert abs(item['full']['mean_start_frame'][axis]-.05) < .01


def signed_windows(bed):
    """Compare each actuator to the same stock command over identical prefixes."""
    rows = []
    flags = []
    for axis, name in enumerate(('forward', 'lateral', 'yaw')):
        for sign in (1, -1):
            command = command_series((60., sign*AXES[axis]), (2., ZERO))
            item = dict(axis=name, sign=sign, rms_ratio={}, max_ratio=0.)
            for mode in (bed.ref, 'SI'):
                run = bed.test(mode, command, raw=True)
                metrics = {str(t): measure(run, 0., float(t)) for t in (10,16,24,30,60)}
                cycles = run['height'][190:190+45*STRIDE].reshape(45,STRIDE,4)
                item[mode] = dict(windows=metrics, release=measure(run, 60., 62.),
                                  control_sha256=digest(run['control']),
                                  trajectory_sha256=digest(run['qpos']),
                                  torque_limit_samples=run['saturated'],
                                  non_wheel_contact_ms=run['unexpected'],
                                  min_cycle_peak_m=float(cycles.max(1).min()))
                if mode == 'SI':
                    if run['unexpected'] or run['saturated']:
                        flags.append((name,sign,'contact or saturation'))
                    if axis and item[mode]['min_cycle_peak_m'] <= .010:
                        flags.append((name,sign,'lift'))
                    for key, value in metrics.items():
                        rms = np.array(value['rms_torque'])
                        stock = np.array(item[bed.ref]['windows'][key]['rms_torque'])
                        assert len(rms)==16 and np.all(stock>0)
                        ratio = rms/stock
                        item['rms_ratio'][key] = ratio.tolist()
                        item['max_ratio'] = max(item['max_ratio'],float(ratio.max()))
                        if np.any(ratio>1.):
                            flags.append((name,sign,key,'rms',np.flatnonzero(ratio>1.).tolist()))
                        if abs(value['mean_start_frame'][axis] - sign*.05) >= .01:
                            flags.append((name,sign,key,'tracking'))
            rows.append(item)
            save(bed.out/'signed.json',rows)
            print(name,sign,'max RMS ratio',round(item['max_ratio'],6),
                  'cycle minimum peak',round(item['SI']['min_cycle_peak_m'],6),flush=True)
    assert len(rows)==6 and not flags, flags


def side_model(sign, edge, height):
    """Use identical flat boxes perpendicular to Y at several approach phases."""
    from xml.sax.saxutils import escape
    path = escape(str((XML.parent/'../meshes').resolve())+'/', {'"':'&quot;'})
    xml = XML.read_text().replace('meshdir="../meshes/"', f'meshdir="{path}"')
    xyz = f'0 {sign*(edge+.88):.7f} {height/2:.7f}'
    size = f'1 .88 {height/2:.7f}'
    xml = xml.replace('</worldbody>', f'<geom name="curb" type="box" pos="{xyz}" '
                      f'size="{size}" friction="1 .01 .001"/></worldbody>')
    model = mj.MjModel.from_xml_string(xml)
    model.opt.timestep = .001
    assert model.geom('curb').id >= 0
    return model


def side_metrics(model, run, sign, edge):
    # Recreate the final pose, including all four wheel hubs. Body-centre
    # displacement alone could wrongly classify turning on a ledge as success.
    d = mj.MjData(model)
    d.qpos[:] = run['qpos'][-1]
    mj.mj_forward(model,d)
    wheels = [float(sign*d.xpos[model.body(label).id,1]) for label in WHEEL_IDS]
    t = run['pose']
    yaw = np.abs(t[:,5]-t[0,5])
    data = compact(run)
    data.update(trajectory_sha256=digest(run['qpos']), non_wheel_contact_ms=run['unexpected'],
                max_abs_yaw_rad=float(yaw.max()), wheel_centres_m=wheels,
                end_signed_y_m=float(sign*t[-1,1]), all_hubs_past=bool(min(wheels)>edge+.007))
    if not run['native'] and data['overridden']:
        off = np.flatnonzero(~run['active'])
        end = int(off[0]) if len(off) else len(run['active'])
        data.update(max_tilt_to_handoff_rad=float(np.max(abs(t[:end+1,3:5]))),
                    max_abs_yaw_before_handoff_rad=float(yaw[:end+1].max()),
                    first_stock_tick=int(end) if len(off) else None,
                    retriggered=bool(np.any(run['active'][end:])))
    return data


def lateral_steps(extra):
    if extra:
        rng = np.random.default_rng(731008)
        edges = rng.uniform(.178, .42, 150)
        rises = rng.choice([.002,.005,.008,.012,.014,.018,.026,.033,.038], 150)
        rises += rng.uniform(-.00065, .00065, 150)
        for i, (edge, height) in enumerate(zip(edges, rises)):
            yield 1-2*(i%2), round(float(edge), 6), round(float(height), 6), 18.
        return

    for height in (.008,.012,.005,.015,.030,.002):
        for edge in (.193,.215,.235,.245,.266,.286,.302,.326,.355):
            for sign in (1,-1):
                yield sign, edge, height, 20.


def transverse(bed, extra=False):
    """Compare both policies at every step. A stopped robot has not traversed."""
    filename = 'sampled.json' if extra else 'transverse.json'
    items, flags = [], []
    tests = list(lateral_steps(extra))
    assert len(tests) == len(set(tests)) == (150 if extra else 108)
    for sign, edge, height, seconds in tests:
        model = side_model(sign, edge, height)
        commands = command_series((seconds,sign*Y))
        item = dict(height_m=height, edge_m=edge, sign=sign, seconds=seconds)
        for mode in (bed.ref, 'SI'):
            run = bed.test(mode, commands, raw=True, model=model)
            item[mode] = side_metrics(model, run, sign, edge)
        trial = item['SI']
        if (trial['non_wheel_contact_ms'] or trial['saturation'] or
                trial.get('retriggered') or
                (item[bed.ref]['all_hubs_past'] and not trial['all_hubs_past'])):
            flags.append((height,edge,sign))
        items.append(item)
        if len(items)%18 == 0 or len(items)==len(tests):
            save(bed.out/filename,items)
            print('Y step', filename, 'total pairs',len(items),'flagged',len(flags),flush=True)
    print('yaw excursions above 0.288 rad',
          sum(row['SI']['max_abs_yaw_rad']>.288 for row in items),'out of',len(items))
    for mode in (bed.ref, 'SI'):
        print(mode, 'all hubs past edge',sum(row[mode]['all_hubs_past'] for row in items),
              'max tilt', max(row[mode]['max_tilt'] for row in items))
    assert len(items)==len(tests) and not flags, flags


def passthrough(bed):
    """Give identical fixed observations to each runner, check the output boundary."""
    if not bed.runners:
        raise RuntimeError('passthrough requires --native-dir')
    results = {}
    stationary = bed.fast_start.d
    for mode in ('SI', 'POLICY'):
        reference, candidate = bed.runners[bed.ref], bed.runners[mode]
        cmd = Y*np.array([1.5, .5, .6]) if mode == 'SI' else Y
        reference.reset()
        candidate.reset()
        changes = []
        for i in range(262):
            inactive = 230 <= i < 245
            action = cmd if i < 245 else ZERO
            a = reference.infer(stationary, action, int(inactive))
            b = candidate.infer(stationary, action, int(inactive))
            assert all(np.array_equal(a[k], b[k]) for k in (2, 3)), 'gains changed'
            changes.append(not all(np.array_equal(a[k], b[k]) for k in (0, 1)))
        results[mode] = dict(warmup_differences=sum(changes[:150]),
                             enabled_differences=sum(changes[150:230]),
                             flagged_differences=sum(changes[230:245]),
                             idle_differences=sum(changes[245:]),
                             gains_identical=True)
        print(mode, results[mode], flush=True)
        assert not any(changes[:150]) and any(changes[150:230]) and not any(changes[230:])
        save(bed.out/'passthrough.json', results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--native-dir',type=Path)
    parser.add_argument('--suite',choices=('flat', 'ramp', 'curb', 'stress',
                                                   'sequences', 'sustained', 'passthrough',
                                                   'signed', 'stress_si', 'transverse', 'sampled'),
                        default='flat')
    parser.add_argument('--record',action='store_true',help='Save local NPZ playback files')
    opts=parser.parse_args()
    opts.output.mkdir(parents=True,exist_ok=True)
    with contextlib.ExitStack() as stack:
        bed=TestBed(opts.output, opts.native_dir, stack)
        save(opts.output/(opts.suite+'-environment.json'),{
            'reference':bed.ref,'interface':'S10PolicyRunner' if bed.runners else 'test bridge',
            'mujoCo':mj.__version__,'numpy':np.__version__,'python_onnxruntime':ort.__version__,
            'header_sha256':hashlib.sha256((HERE/'s10_level_walk.hpp').read_bytes()).hexdigest(),
            'physics_ms':1,'control_ms':20,'warmup_seconds':4.5})
        if opts.suite=='flat':
            nominal(bed,opts.record)
        elif opts.suite=='ramp':
            terrain(bed)
        elif opts.suite=='curb':
            curb(bed)
        elif opts.suite=='sequences':
            sequences(bed)
        elif opts.suite=='sustained':
            sustained(bed)
        elif opts.suite=='passthrough':
            passthrough(bed)
        elif opts.suite=='signed':
            signed_windows(bed)
        elif opts.suite in ('transverse', 'sampled'):
            transverse(bed, extra=opts.suite=='sampled')
        else:
            stress(bed, raw=opts.suite=='stress_si')


if __name__=='__main__':
    main()
