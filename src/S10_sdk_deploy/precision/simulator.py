"""Closed-loop S10 test runner, including a direct call to the C++ overlay."""
from __future__ import annotations

import copy
import ctypes as ct
import math
import os
import subprocess
from pathlib import Path

import mujoco as mj
import numpy as np

from baseline import Factory, setup, advance

HERE = Path(__file__).resolve().parent
TICK = .020
SCALE_CMD = np.array([1.5, .5, .6])
AXES = np.eye(3) * .05
WHEEL_IDS = ('fl_wheel', 'fr_wheel', 'hl_wheel', 'hr_wheel')


def build(directory):
    so = Path(directory) / "walk.so"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall",
                    "-Wextra", "-Wpedantic", "-Werror", "-fPIC", "-shared",
                    str(HERE / "bridge.cpp"), "-o", str(so)], check=True)
    return load(so)


def load(path):
    lib = ct.CDLL(str(path))
    array = np.ctypeslib.ndpointer(np.float64, ndim=1, flags='C_CONTIGUOUS')
    lib.create_walk.restype = ct.c_void_p
    lib.destroy_walk.argtypes = [ct.c_void_p]
    lib.destroy_walk.restype = None
    lib.reset_walk.argtypes = [ct.c_void_p]
    lib.reset_walk.restype = None
    lib.simulate_tick.argtypes = [ct.c_void_p] + [array] * 6
    lib.simulate_tick.restype = ct.c_int
    return lib


def angles(d):
    a = d.xmat[1]
    return np.array([math.atan2(a[7], a[8]), math.asin(np.clip(-a[6], -1., 1.)),
                     math.atan2(a[3], a[0])])


class Start:
    """Clone the same complete warmed-up state for both arms of a test."""
    def __init__(self, m, net, warm=225, heading=0., xy=(0.,0.), runner=None):
        d, stock = setup(m, net)
        self.runner = runner
        if runner is not None:
            runner.reset()
            stock = runner
        d.qpos[:2] = xy
        d.qpos[3:7] = math.cos(heading/2), 0., 0., math.sin(heading/2)
        mj.mj_forward(m, d)
        for _ in range(warm):
            advance(m, d, stock.infer(d, (0.,0.,0.)), 20)
        self.d, self.stock, self.m = d, stock, m
        self.ticks = warm

    def clone(self):
        if self.runner is not None:
            if self.runner.n != self.ticks:
                raise RuntimeError("Warm up the native runner once per trial")
            return copy.copy(self.d), self.runner
        stock = Factory(self.stock.net)
        stock.obs[:] = self.stock.obs
        stock.n = self.stock.n
        return copy.copy(self.d), stock


def contact_metrics(m, d, wheel_map, force, slip, buf):
    """Normal load and loaded axial wheel slip at the actual contact point."""
    unexpected = False
    for i, c in enumerate(d.contact):
        b1, b2 = m.geom_bodyid[c.geom]
        body = int(b1 or b2)
        if (b1 and b2) or body not in wheel_map:
            unexpected = True
            continue
        index = wheel_map[body]
        mj.mj_contactForce(m, d, i, buf)
        if buf[0] <= 0.:
            continue
        # Spatial velocity is expressed about the root subtree COM.
        ax, ay, az, vx, vy, vz = d.cvel[body]
        dx, dy, dz = c.pos - d.subtree_com[1]
        vx += ay*dz - az*dy
        vy += az*dx - ax*dz
        vz += ax*dy - ay*dx
        # Project the wheel axle into the contact tangent plane.
        lx, ly, lz = d.xmat[body, 1::3]
        nx, ny, nz = c.frame[:3]
        dot = nx*lx + ny*ly + nz*lz
        lateral = ((lx-dot*nx)*vx + (ly-dot*ny)*vy + (lz-dot*nz)*vz)
        lateral /= math.sqrt(max(1.e-12, 1.-dot*dot))
        force[index] += buf[0]
        slip[index] += buf[0]*abs(lateral)
    return unexpected


def simulate(start, library, commands, *, raw=False, detailed=True, delay=0,
             noise=0., seed=417, disturbances=None):
    """One closed-loop trial. delay is in 1 ms physics steps, not policy ticks."""
    m = start.m
    d, stock = start.clone()
    cmds = np.ascontiguousarray(commands, dtype=np.float64)
    assert cmds.ndim == 2 and cmds.shape[1] == 3 and 0 <= delay < 20
    n = len(cmds)
    pose = np.empty((n+1, 6))
    rates = np.empty((n, 6))
    effort = np.empty((20*n, 16))
    force = np.zeros((20*n, 4))
    slip = np.zeros_like(force)
    height = np.empty((n, 4))
    control = np.empty((n, 32))
    qpos = np.empty((n, m.nq))
    active = np.zeros(n, bool)
    wheels = np.array([m.body(name).id for name in WHEEL_IDS])
    wheel_map = {int(v): k for k, v in enumerate(wheels)}
    buf = np.zeros(6)
    unexpected = 0
    pose[0] = (*d.qpos[:3], *angles(d))
    handle = library.create_walk() if library else None
    rng = np.random.default_rng(seed)
    previous = None
    try:
        # A native runner already observed the warm-up. Give a fresh test
        # bridge the last neutral target so it can make the same initial
        # estimate. An idle policy call must not change any output.
        if library and start.ticks > 150:
            rest = (start.stock.pos.copy(), start.stock.vel.copy())
            measured = np.concatenate((angles(d), d.sensordata[7:10]))
            touched = library.simulate_tick(handle, np.zeros(3), measured,
                                             d.qpos[7:23], d.qvel[6:22], *rest)
            if (touched or not np.array_equal(rest[0], start.stock.pos) or
                    not np.array_equal(rest[1], start.stock.vel)):
                raise RuntimeError("Idle bridge changed the last warm-up target")
        for i, command in enumerate(cmds):
            policy_command = command*SCALE_CMD if raw else command
            step = stock.n
            ref = stock.infer(d, policy_command)
            if library and step >= 150:
                imu = np.concatenate((angles(d), d.sensordata[7:10]))
                if noise:
                    imu += noise * rng.normal(size=6) * [.001,.001,.001,.008,.008,.008]
                p, v = ref[0].copy(), ref[1].copy()
                active[i] = bool(library.simulate_tick(handle, command, imu, d.qpos[7:23],
                                                        d.qvel[6:22], p, v))
                ref = (p, v, ref[2], ref[3])
            p, v, kp, kd = ref
            control[i, :16], control[i, 16:] = p, v
            if disturbances is not None:
                d.xfrc_applied[1, :] = disturbances[i]
            for j in range(20):
                if delay and previous is not None:
                    p, v, kp, kd = previous if j < delay else ref
                d.ctrl[:] = kp*(p-d.qpos[7:23])+kd*(v-d.qvel[6:22])
                mj.mj_step(m, d)
                index = 20*i + j
                effort[index] = d.qfrc_actuator[6:22]
                if detailed:
                    unexpected += contact_metrics(m, d, wheel_map, force[index], slip[index], buf)
            if delay:
                previous = tuple(z.copy() for z in ref)
            pose[i+1] = (*d.qpos[:3], *angles(d))
            rates[i] = d.qvel[:6]
            qpos[i] = d.qpos
            incline = np.abs(d.xmat[wheels, 7])
            height[i] = d.xpos[wheels, 2] - .081*np.sqrt(np.maximum(0.,1.-incline**2)) - .0185*incline
            if not np.isfinite(d.qpos).all() or d.qpos[2] < .28 or np.max(np.abs(pose[i+1,3:5])) > .6:
                raise RuntimeError(f"instability at {TICK*(i+1):.3f}s")
    finally:
        if library:
            library.destroy_walk(handle)
    pose[:,5] = np.unwrap(pose[:,5])
    saturations = np.count_nonzero(np.abs(effort) >= m.actuator_ctrlrange[:,1]-.00001)
    return dict(pose=pose, rates=rates, effort=effort, force=force, slip=slip,
                height=height, control=control, active=active, commands=cmds,
                unexpected=int(unexpected) if detailed else None, saturated=int(saturations),
                native=start.runner is not None, qpos=qpos)


def command_series(*blocks):
    return np.concatenate([np.tile(np.asarray(cmd, float), (round(duration/TICK),1))
                           for duration, cmd in blocks])


def measure(trial, t0, t1):
    lo, hi = round(t0/TICK), round(t1/TICK)
    assert 0 <= lo < hi <= len(trial['rates'])
    p = trial['pose'][lo:hi+1]
    r = trial['rates'][lo:hi]
    f = trial['force'][20*lo:20*hi]
    sl = trial['slip'][20*lo:20*hi]
    effort = trial['effort'][20*lo:20*hi]
    alpha = p[0,5]
    cs, sn = math.cos(alpha), math.sin(alpha)
    xy = (p[:,:2]-p[0,:2]) @ np.array([[cs,-sn],[sn,cs]])
    yaw = p[:,5]-p[0,5]
    delta = np.r_[xy[-1],yaw[-1]]
    ca, sa = np.cos(p[1:,5]), np.sin(p[1:,5])
    vr = np.stack([r[:,0]*ca+r[:,1]*sa, -r[:,0]*sa+r[:,1]*ca, np.diff(yaw)/TICK],axis=1)
    sum_f = float(f.sum())
    rms = np.sqrt(np.mean(np.square(effort),axis=0))
    return {
        'delta_start_frame':delta.tolist(),
        'mean_start_frame':(delta/((hi-lo)*TICK)).tolist(),
        'mean_body':vr.mean(0).tolist(), 'std_body':vr.std(0).tolist(),
        'max_abs_delta':np.r_[abs(xy).max(0),abs(yaw).max()].tolist(),
        'angle_peaks':abs(p[:,3:5]).max(0).tolist(),
        'rms_angular_xy':float(np.mean((r[:,3:5]**2).sum(1))**.5),
        'peak_clearance':trial['height'][lo:hi].max(0).tolist(),
        'rms_torque':rms.tolist(), 'squared_torque_sum':float(rms@rms),
        'max_torque':float(abs(effort).max()),
        'weighted_slip':float(sl.sum()/sum_f) if sum_f else None,
        'above_20_mm_load_fraction':float(f[sl>.020*f].sum()/sum_f) if sum_f else None,
        'active_ticks':None if trial['native'] else int(trial['active'][lo:hi].sum()),
    }
