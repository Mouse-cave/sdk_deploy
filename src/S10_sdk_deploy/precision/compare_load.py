"""Render previously captured C++ trials, with fixed cameras and 2x playback."""
from pathlib import Path
import argparse
import json
import math
import os
import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw
from baseline import environment
from capture import ARMS, cases, model_for
from load_sweep import WHEEL_IDS
from replay import face

W, H = 600, 314
LEFT = (30, 650)
BG, BOX, INK, NOTE = '#071823', '#102733', '#f6fafc', '#b0c4cb'
COLORS = ('#ffbe7d', '#69ead7')
SHOTS = ('横移   /   载荷偏移', '前进   /   12 mm 斜向门槛',
         '横移   /   方向偏离', '前进   /   30 mm 受阻')


def camera(case):
    c = mj.MjvCamera()
    theta = case['heading']
    sideways = 'dy' in case
    along, side = (-.045, .216) if sideways else (.374, 0.)
    c.lookat[:] = (along*math.cos(theta)-side*math.sin(theta),
                   along*math.sin(theta)+side*math.cos(theta), .205)
    c.azimuth = math.degrees(theta) + (163 if sideways else 97)
    c.elevation = -22 if sideways else -21
    c.distance = 1.24 if sideways else 1.29
    return c


def series(model, trace, arm, case, metrics):
    pose = trace[arm+'_pose']
    qpos = trace[arm]
    side = 'dy' in case
    alpha = pose[0,5]
    axis = [-math.sin(alpha), math.cos(alpha)] if side else [math.cos(alpha), math.sin(alpha)]
    travel = (pose[:,:2]-pose[0,:2]) @ axis * case['sign']
    dif = np.abs(pose[:,5]-pose[0,5])
    yaw = np.maximum.accumulate(dif)
    end = 500 if side else 1000
    assert np.isclose(travel[end],metrics['distance'],atol=1e-10,rtol=0.)
    assert np.isclose(yaw[end],metrics['yaw'],atol=1e-10,rtol=0.)
    values = travel[1:]
    if not side:
        d = mj.MjData(model)
        normal = case['sign']*np.array([math.cos(case['skew']),math.sin(case['skew'])])
        ids = [model.body(w).id for w in WHEEL_IDS]
        values = np.zeros(len(qpos))
        for i, p in enumerate(qpos):
            d.qpos[:] = p
            mj.mj_forward(model,d)
            values[i] = min(d.xpos[ids,:2]@normal)-case['edge']*math.cos(case['skew'])
        assert np.allclose([values[end-1],values[-1]],[metrics['gap_m'],metrics['after_m']],
                           rtol=0,atol=1e-10)
    return (qpos, travel[1:]*100, yaw[1:], values*100, metrics)


def graph(draw, values, i, x, color, side, stop):
    count = len(values)
    lo, hi = (-3.,58.) if side else (-70.,35.)
    def xy(step, v):
        assert lo <= v <= hi
        return (round(x+16+(W-32)*(step+1)/count), round(625-72*(v-lo)/(hi-lo)))
    # The shaded band is the target at 10 s, not an envelope on the approach.
    good = (39.,56.) if side else (2.,hi)
    draw.rectangle((xy(0,good[1]),xy(count-1,good[0])),fill='#173f45')
    draw.line((xy(0,0.),xy(count-1,0.)), fill='#47616f')
    draw.line((xy(stop-1,lo),xy(stop-1,hi)), fill=NOTE, width=1)
    pts = [xy(j,values[j]) for j in range(0,i,2)] + [xy(i,values[i])]
    if len(pts)>1:
        draw.line(pts,fill=color,width=3)
    a,b = pts[-1]
    draw.ellipse((a-4,b-4,a+4,b+4),fill=color)


def layout(model, renderer, data, cam, opt, scene, row, arrays, i):
    c = row['case']
    side = 'dy' in c
    stop = 500 if side else 1000
    count = len(arrays[0][0])
    picture = Image.new('RGB',(1280,720),BG)
    draw = ImageDraw.Draw(picture)

    def put(x,y,value,sz,ink=INK,latin=False,right=False):
        font = face(sz,latin)
        draw.text((x,y),value,fill=ink,font=font,anchor='rm' if right else 'lm')

    put(30,28,f'S10    /    0{scene+1}   OF   04           MUJOCO    /    ARM64 C++',16,COLORS[1],True)
    put(30,74,SHOTS[scene],31)
    detail = (f"附加质量 {c['mass']:.3f} kg    重心偏移 {c['dy']*1000:+.1f} mm" if side
              else f"平面斜角 {math.degrees(c['skew']):.1f}°    X 截距 {c['edge']*100:.1f} cm")
    put(481,74,detail,19,NOTE)
    label = ('SI' if c['si'] else 'POLICY') + ('   /   Y+' if side else '   /   X+')
    label += '   0.050 m/s' if i<stop else '   0.000 m/s'
    put(1250,29,label,18,NOTE,True,True)
    rate = 'END' if i+1 == count else '2x'
    put(1250,74,f"{rate}    {(i+1)/50:05.2f} s   /   {count/50:.2f} s",23,INK,True,True)
    for column, (qpos,travel,yaw,values,scores) in enumerate(arrays):
        x, color = LEFT[column], COLORS[column]
        draw.rectangle((x,115,x+W-1,668),fill=BOX)
        draw.rectangle((x,115,x+W-1,118),fill=color)
        put(x+16,147,'R2    /    前一版' if not column else 'R3    /    新候选',22,color)
        put(x+W-16,147,f'位移  {travel[i]:+.1f} cm',22,INK,False,True)
        data.qpos[:] = qpos[i]
        mj.mj_forward(model,data)
        renderer.update_scene(data,camera=cam,scene_option=opt)
        picture.paste(Image.fromarray(renderer.render()),(x,177))
        put(x+16,520,'横移' if side else '最靠后的轮心距边线',19,NOTE)
        put(x+226,520,f'{values[i]:+.1f} cm',21,color,True)
        put(x+W-16,520,f'累计最大偏航  {math.degrees(yaw[i]):.1f}°',18,NOTE,False,True)
        graph(draw,values,i,x,color,side,stop)
        put(x+16,647,'10 秒目标 39–56 cm' if side else '轮心须全部超出边线 2 cm',16,NOTE)
        if i<stop:
            result = '指令进行中'
        elif side:
            result = '横移达标' if scores['tracked'] else '横移未达标'
        else:
            result = '已松开，复核残移' if i<count-1 else ('通过' if scores['passed'] else '未通过')
        put(x+W-16,647,result,17,color,False,True)
    guide = ('自定判据同时检查末段速度、位移、偏航和前后漂移。' if side else
             '取指令结束及松开 2 秒后的两次测量。橙色边界为仿真台阶。')
    put(30,695,guide+'竖线表示指令归零。',16,NOTE)
    put(1250,695,'SIMULATION ONLY    /    MOUSE CAVE    +    CODEX',14,NOTE,True,True)
    return picture


def frames(root, video):
    base, _ = environment()
    for scene, row in enumerate(cases(root)):
        c = row['case']
        model = model_for(c,base)
        model.mat_reflectance[:] = 0.
        if 'mm' in c:
            # Change only the tint of the box for visibility in the rendering.
            model.geom_rgba[model.geom('curb').id,:3] = [.74,.42,.18]
        model.vis.global_.offwidth, model.vis.global_.offheight = W, H
        cam = camera(c)
        opt = mj.MjvOption()
        opt.geomgroup[1] = 0
        data = mj.MjData(model)
        with np.load(root/f'load-{scene}.npz',allow_pickle=False) as trace:
            assert json.loads(str(trace['case'])) == c
            arrays = [series(model,trace,key,c,row['results'][key]) for key in ARMS]
        count = len(arrays[0][0])
        sample = list(range(3,count,4))
        if sample[-1] != count-1:
            sample.append(count-1)
        with mj.Renderer(model,width=W,height=H) as renderer:
            for i in (sample if video else (sample[0],sample[len(sample)//2],sample[-1])):
                yield scene, i, layout(model,renderer,data,cam,opt,scene,row,arrays,i)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    ap.add_argument('--video',action='store_true')
    args = ap.parse_args()
    if not args.video:
        for scene, i, pic in frames(args.root,False):
            pic.save(args.root/f'comparison-{scene}-{i}.png')
        return
    target = args.root/'S10-R3.mp4'
    ff = [os.environ.get('FFMPEG','ffmpeg'),'-hide_banner','-loglevel','error',
          '-n','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','25',
          '-i','pipe:0','-an','-vf','scale=out_color_matrix=bt709:out_range=tv,format=yuv420p',
          '-c:v','libx264','-crf','18','-threads','3','-colorspace','bt709',
          '-color_primaries','bt709','-color_trc','bt709','-movflags','+faststart',str(target)]
    with subprocess.Popen(ff,stdin=subprocess.PIPE) as encoder:
        n = 0
        for scene, i, pic in frames(args.root,True):
            pixels = pic.tobytes()
            # Mark the final sample and hold it for another 18 frames.
            repeat = 19 if i+1 == (590 if scene%2 == 0 else 1100) else 1
            for _ in range(repeat):
                encoder.stdin.write(pixels)
                n += 1
                if n%100 == 0:
                    print(n,'frames',flush=True)
        encoder.stdin.close()
        if encoder.wait() != 0 or n!=918:
            raise RuntimeError(f'Unexpected output at frame {n}')
    print(n,'frames',flush=True)


if __name__ == '__main__':
    main()
