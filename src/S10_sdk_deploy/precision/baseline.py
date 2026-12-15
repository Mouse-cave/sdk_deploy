"""Deterministic, headless simulation at SDK commit aebe93a. No external I/O."""
from pathlib import Path
import hashlib
import os
import numpy as np
import mujoco as mj
import onnxruntime as ort

DEFAULT_ROOT=Path(__file__).resolve().parents[1]
SOURCE=Path(os.environ.get('S10_ROOT',DEFAULT_ROOT))
XML=SOURCE/'S10_description'/'s10_mjcf'/'mjcf'/'S10.xml'
NET=SOURCE/'policy'/'policy.onnx'
HASHES={XML:'7855e80eb93e55f6bff63dbce195210ee0febf80de6cdfa40baaff6f55f43804',
        NET:'92db62c118c4ebad3da8bfedb89691f8caae8803966b472b4ce541e1a32f2d0d'}
Q0=np.array([[.05,-.35,.65,0],[-.05,-.35,.65,0],[.05,.35,-.65,0],[-.05,.35,-.65,0]],np.float32).ravel()
KP=np.tile([80.,80.,80.,0.],4)
KD=np.tile([2.,2.,2.,.8],4)
SCALE=np.tile([.125,.25,.25,5.],4)
PERM=np.array([0,1,2,4,5,6,8,9,10,12,13,14,3,7,11,15])
INV=np.argsort(PERM)
WHEELS=np.array([3,7,11,15])


def environment():
    for path,digest in HASHES.items():
        assert hashlib.sha256(path.read_bytes()).hexdigest()==digest,path
    model=mj.MjModel.from_xml_path(str(XML))
    model.opt.timestep=.001
    assert model.nu==16 and np.array_equal(model.actuator_trnid[:,0],np.arange(1,17))
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    opts.inter_op_num_threads=1
    opts.graph_optimization_level=ort.GraphOptimizationLevel.ORT_ENABLE_EXTENDED
    net=ort.InferenceSession(str(NET),opts,providers=['CPUExecutionProvider'])
    return model,net


class Factory:
    """The SDK in raw simulated joint coordinates, after the inverse DDS transforms."""
    def __init__(self,net):
        self.n=0
        self.net=net
        self.obs=np.zeros((1,57),np.float32)
        self.vel=np.zeros(16)
        self.pos=np.zeros(16)

    def infer(self,d,cmd):
        x=self.obs[0]
        x[:3]=d.sensordata[7:10]*.25
        x[3:6]=-d.xmat[1,6:9]
        x[6:9]=cmd
        x[9:21]=d.qpos[7:23][PERM[:12]].astype(np.float32)-Q0[PERM[:12]]
        x[25:41]=d.qvel[6:22][PERM]*.05
        y=self.net.run(['actions'],{'obs':self.obs})[0][0]
        x[41:]=y
        a=min(1.,self.n/150.)
        self.pos[:]=Q0+y[INV]*SCALE*a
        self.vel[WHEELS]=self.pos[WHEELS]
        self.pos[WHEELS]=0.
        self.n+=1
        if a<1.:
            return self.pos,self.vel,KP*(.2+.8*a),KD*1.5
        return self.pos,self.vel,KP,KD


def advance(m,d,ref,steps):
    q,v,k,b=ref
    for _ in range(steps):
        d.ctrl[:]=k*(q-d.qpos[7:23])+b*(v-d.qvel[6:22])
        mj.mj_step(m,d)


def setup(m,net):
    d=mj.MjData(m)
    d.qpos[2]=.43
    d.qpos[7:23]=Q0
    mj.mj_forward(m,d)
    return d,Factory(net)
