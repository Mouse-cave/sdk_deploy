"""Run the SDK's own C++ policy in a local test subprocess."""
import subprocess
import numpy as np

from simulator import angles, SCALE_CMD


class Runner:
    def __init__(self, argv):
        self.argv = argv
        self.n = 0

    def __enter__(self):
        self.child = subprocess.Popen(self.argv, stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE)
        return self

    def __exit__(self, kind, value, trace):
        self.child.stdin.close()
        code = self.child.wait(timeout=10)
        self.child.stdout.close()
        if code and not kind:
            raise RuntimeError(f"native policy exited with {code}")

    def reset(self):
        self.n = 0

    def infer(self, d, cmd, safety_mode=0):
        sample = np.empty(43, dtype='<f4')
        sample[:2] = (self.n == 0, safety_mode)
        sample[2:5] = np.asarray(cmd)/SCALE_CMD
        sample[5:8] = angles(d)
        sample[8:11] = d.sensordata[7:10]
        sample[11:27] = d.qpos[7:23]
        sample[27:] = d.qvel[6:22]
        self.child.stdin.write(sample.tobytes())
        self.child.stdin.flush()
        data = self.child.stdout.read(320)
        if len(data) != 320:
            raise RuntimeError(f"native output has {len(data)} bytes, expected 320")
        kp, q, kd, v, tau = np.frombuffer(data, dtype='<f4').reshape(5,16)
        if not np.isfinite([kp,q,kd,v,tau]).all() or np.any(tau):
            raise RuntimeError("non-finite action or unexpected torque channel")
        self.n += 1
        return q, v, kp, kd
