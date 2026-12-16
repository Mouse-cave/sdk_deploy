"""Optional video renderer for the raw SI traces. Requires Pillow and FFmpeg."""
import argparse
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import subprocess
import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont

from baseline import environment

FPS = 25
N = 295
W, H = 606, 348
PANELS = (28,646)
TEAL = '#55e1be'
AMBER = '#f2b651'
PALE = '#e8f0f5'
MUTED = '#a1b7c1'
LINE = '#2d414c'
FONT = os.environ.get('CJK_FONT','/System/Library/Fonts/STHeiti Medium.ttc')
NUM = os.environ.get('LATIN_FONT','/System/Library/Fonts/Supplemental/Arial Bold.ttf')


@lru_cache(None)
def face(size, latin=False):
    return ImageFont.truetype(NUM if latin else FONT,size)


def trial(folder, axis):
    name=['forward','lateral','yaw'][axis]
    report=json.loads((folder/'flat.json').read_text())['SI-'+name]
    data=[]
    for mode in ('PRISTINE' if 'PRISTINE' in report else 'OFF','SI'):
        with np.load(folder/('SI-'+name+'-'+mode+'.npz')) as raw:
            pose=raw['pose']
            assert pose.shape==(591,6)
            yaw=pose[0,-1]
            cs,sn=math.cos(yaw),math.sin(yaw)
            xy=(pose[:,:2]-pose[0,:2])@np.array([[cs,-sn],[sn,cs]])
            displacement=np.column_stack([xy,pose[:,5]-yaw])
            avg=report[mode]['full']['mean_start_frame'][axis]
            f=raw['force'].reshape(N,40,4).mean(axis=1)
            data.append((raw['qpos'],displacement,avg,f))
    return data


def paint(m,r,d,axis,data,frame):
    start=Image.new('RGB',(1280,720),'#0a161d')
    pen=ImageDraw.Draw(start)
    def put(x,y,value,s,col=PALE,latin=False,align='lm'):
        pen.text((x,y),value,font=face(s,latin),fill=col,anchor=align)
    sec=(frame+1)/FPS
    heading=['前进','横移','转向'][axis]
    unit=['m/s','m/s','rad/s'][axis]
    label=['X','Y','YAW'][axis]
    active=sec<=10.
    put(30,30,'S10    /    LOW SPEED                                  0'+str(axis+1)+'    /    03',16,TEAL,True)
    put(30,74,heading+'  '+label,32)
    put(218,74,('恒定输入' if active else '指令归零'),22,MUTED)
    put(334,74,('0.050' if active else '0.000')+' '+unit,23,TEAL,True)
    put(1248,33,'MuJoCo   /   C++ SDK   /   SI',17,MUTED,True,'rm')
    put(1248,75,f'{sec:05.2f} s   /   11.80 s',25,PALE,True,'rm')
    cam=mj.MjvCamera()
    cam.lookat[:]=[(.17,0,.209),(-.085,.235,.204),(-.10,0,.227)][axis]
    cam.azimuth=[-86,164,-92][axis]
    cam.elevation=[-14,-14,-64][axis]
    cam.distance=[1.135,1.143,1.25][axis]
    opt=mj.MjvOption()
    opt.geomgroup[1]=0
    for col,(qpos,delta,avg,forces) in enumerate(data):
        x=PANELS[col]
        color=[AMBER,TEAL][col]
        pen.rectangle((x,111,x+W-1,523),fill='#142731')
        pen.rectangle((x,111,x+W-1,113),fill=color)
        put(x+17,143,['官方原策略','低速候选 R2'][col],24,color)
        value=delta[2*frame+2,axis]
        readout=f'{math.degrees(value):+.2f}°' if axis==2 else f'{value*100:+.2f} cm'
        put(x+W-18,143,readout,25,PALE,True,'rm')
        d.qpos[:]=qpos[2*frame+1]
        mj.mj_forward(m,d)
        r.update_scene(d,camera=cam,scene_option=opt)
        pic=r.render()
        start.paste(Image.fromarray(pic),(x,172))
        if axis == 2:
            pen.rectangle((x,172,x+W-1,211),fill='#142731')
        put(x+17,196,'10 秒均速',16,MUTED)
        put(x+116,196,f'{avg:+.4f} {unit}',17,color,True)
        put(x+W-18,196,'1x',16,PALE,True,'rm')
        put(x+1,552,'各轮接地时段',18)
        put(x+W-1,552,'40 ms 平均法向力超过 10 N',16,MUTED,False,'rm')
        scale=(W-56)/N
        for k,leg in enumerate(['左前','右前','左后','右后']):
            y=578+23*k
            put(x+2,y+4,leg,14,MUTED)
            pen.rectangle((x+50,y,x+W-6,y+9),fill=LINE)
            on=np.flatnonzero(forces[:frame+1,k]>10)
            for t in on:
                pen.rectangle((x+50+t*scale,y,x+50+(t+1)*scale,y+9),fill=color)
        cursor=x+50+scale*(frame+1)
        pen.line((cursor,573,cursor,662),fill=PALE,width=2)
    pen.line((28,678,1251,678),fill=LINE,width=1)
    put(30,700,'同一起始状态与固定机位  ·  平地仿真  ·  接地不能单独证明无侧滑',15,MUTED)
    put(1248,700,'MOUSE CAVE   /   CODEX',15,MUTED,True,'rm')
    return start


def main():
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--video',action='store_true')
    args=p.parse_args()
    meta=json.loads((args.folder/'flat-environment.json').read_text())
    if meta['interface']!='S10PolicyRunner':
        raise SystemExit('This proof template requires the native C++ SDK traces.')
    m,_=environment()
    # The simulation is complete. Remove floor reflection only for playback.
    m.mat_reflectance[:]=0.
    m.vis.global_.offwidth=W
    m.vis.global_.offheight=H
    d=mj.MjData(m)
    ff=None
    if args.video:
        cmd=[os.environ.get('FFMPEG','ffmpeg'),'-v','error','-y','-f','rawvideo','-pix_fmt',
             'rgb24','-s','1280x720','-r',str(FPS),'-i','pipe:0','-an','-vf',
             'scale=out_color_matrix=bt709:out_range=tv,format=yuv420p','-c:v','libx264',
             '-threads','3','-preset','medium','-crf','18','-colorspace','bt709',
             '-color_primaries','bt709','-color_trc','bt709',
             '-movflags','+faststart',str(args.folder/'S10-SI.mp4')]
        ff=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    try:
        with mj.Renderer(m,width=W,height=H) as renderer:
            for axis in range(3):
                data=trial(args.folder,axis)
                for frame in (range(N) if ff else [0,111,267]):
                    im=paint(m,renderer,d,axis,data,frame)
                    if ff:
                        ff.stdin.write(im.tobytes())
                    else:
                        im.save(args.folder/f'still-{axis}-{frame}.png')
                print('section',axis+1,flush=True)
    finally:
        if ff:
            ff.stdin.close()
            if ff.wait()!=0:
                raise RuntimeError('FFmpeg failed')


if __name__=='__main__':
    main()
