"""叠加闭环记录和相机标注，输出 30 秒无声短片。"""
from pathlib import Path
from functools import lru_cache
from bisect import bisect_left
import argparse, csv, json, math, subprocess, time
from PIL import Image, ImageDraw, ImageFont

FPS=24; FRAMES=720
EXPECTED={'开场':84,'拆解':132,'插补':228,'俯视':156,'收束':120}
W,H=1920,1080
WHITE=(238,248,248); WARM=(255,182,92); CYAN=(94,235,220); MUTE=(151,181,191)
BLUE=(128,179,251); DARK=(7,19,28); NAVY=(11,29,41)
def lim(x,lo=0,hi=1):return min(hi,max(lo,x))
def ease(x):
    x=lim(x); return x*x*(3-2*x)
def lerp(a,b,t):return a+(b-a)*t
@lru_cache(120)
def font(sz,bold=False,num=False):
    if num: path='/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'; i=0
    else: path='/usr/share/fonts/opentype/noto/NotoSansCJK-'+('Bold' if bold else 'Regular')+'.ttc';i=2
    return ImageFont.truetype(path,sz,index=i)
def txt(d,p,s,n,c=WHITE,b=False,anchor='lt',num=False,edge=False):
    d.text(p,s,fill=c,font=font(n,b,num),anchor=anchor,stroke_width=1 if edge else 0,stroke_fill=(4,14,22))
def ln(d,pts,c,w=2): d.line(pts,fill=c,width=w)
def rect(d,xy,col,outline=None,w=1,r=0):
    d.rounded_rectangle(xy,radius=r,fill=col,outline=outline,width=w)
def ring(d,xy,c,size=10):
    x,y=xy
    d.ellipse((x-size-4,y-size-4,x+size+4,y+size+4),outline=(10,22,35),width=4)
    d.ellipse((x-size,y-size,x+size,y+size),outline=c,width=2)
    d.ellipse((x-2,y-2,x+2,y+2),fill=c)
def label(d,xy,text,c,side=1,dx=122,dy=-42):
    x,y=map(round,xy)
    if not (45<x<1870 and 47<y<995):return
    endx=int(lim(x+side*dx,230,1698));endy=int(lim(y+dy,112,944))
    ring(d,(x,y),c)
    ln(d,[(x+side*12,y),(endx-side*28,endy),(endx,endy)],c,2)
    size=22;wid=round(d.textlength(text,font=font(size,True)))+28
    left=endx+4 if side>0 else endx-4-wid
    rect(d,(left,endy-22,left+wid,endy+22),(9,24,35,234),r=4)
    txt(d,(left+14,endy-12),text,size,c,True)
def header(d,num,name):
    rect(d,(80,72,146,112),(9,32,42,225),r=3)
    txt(d,(93,82),num,22,CYAN,num=True)
    txt(d,(166,76),name,29,WHITE,True,edge=True)
def read_data(path):
    with Path(path).open(encoding='utf-8-sig',newline='') as f:
        return [dict((k,float(v)) for k,v in row.items() if k in ('time_s','x_ref_mm','y_ref_mm','z_ref_mm','x_actual_mm','y_actual_mm','z_actual_mm','tracking_error_mm','path_deviation_mm','vx_ref_mm_s','vy_ref_mm_s')) for row in csv.DictReader(f)]
class Edit:
    def __init__(self,path,frames,follow=False):
        self.src=frames;self.follow=follow;self.rows=read_data(path);self.ts=[r['time_s'] for r in self.rows]
        self.peak=max((r for r in self.rows if math.isfinite(r['tracking_error_mm'])),key=lambda r:r['tracking_error_mm'])
        self.end=self.rows[-1]
        self.cache_imgs={};self.cache_meta={}
        self.seqs={}
        for k in ['开场','拆解','插补','俯视','收束']:
            self.seqs[k]=[frames/k/f'{i:04}.jpg' for i in range(EXPECTED[k])] if follow else sorted((frames/k).glob('[0-9][0-9][0-9][0-9].jpg'))
        self.meta_cache={}
        if not all(self.seqs[k] for k in ('开场','拆解','插补','俯视')):raise ValueError('镜头目录不完整')
    def row(self,t):
        i=lim(bisect_left(self.ts,t),0,len(self.rows)-1);return self.rows[int(i)]
    def shot(self,key,u):
        files=self.seqs[key];i=round(lim(u)*(len(files)-1));p=files[i]
        if p not in self.cache_imgs:
            if self.follow:
                deadline=time.monotonic()+1800;j=p.parent/('相机坐标-'+p.stem+'.json')
                while True:
                    if p.exists() and j.exists() and p.stat().st_size>10000:
                        with p.open('rb') as fp:
                            fp.seek(-2,2)
                            if fp.read()==b'\xff\xd9':break
                    if time.monotonic()>deadline:raise TimeoutError(str(p))
                    time.sleep(1)
            with Image.open(p) as src:
                if src.size!=(W,H):raise ValueError(str(p)+' 不是原生 1080p')
                v=src.convert('RGB')
            if len(self.cache_imgs)>6:self.cache_imgs.pop(next(iter(self.cache_imgs)))
            self.cache_imgs[p]=v
        if p not in self.meta_cache:
            j=p.parent/('相机坐标-'+p.stem+'.json')
            self.meta_cache[p]=json.loads(j.read_text()) if j.exists() else {}
        return self.cache_imgs[p].copy(),self.meta_cache[p]
    def native(self,key,i):
        seq=self.seqs[key]
        return self.shot(key,i/max(1,len(seq)-1))
    def velocity(self,d,r,tt):
        # Reference XY component speeds from the controller: arrow length stays quantitative.
        ox,oy=184,708
        phase='沿 X 直行' if tt<1.314 else ('两轴合成圆弧' if tt<2.776 else ('沿 Y 直行' if tt<3.63875621 else '终点保持'))
        txt(d,(96,526),phase,31,WHITE,True,edge=True)
        txt(d,(98,575),'指令速度方向',20,MUTE,edge=True)
        rect(d,(89,616,359,824),(7,21,31,224),r=8)
        vx,vy=r['vx_ref_mm_s'],r['vy_ref_mm_s']
        a,b=vx*2.8,-vy*2.8
        ln(d,[(113,oy),(335,oy)],(88,115,125),1);ln(d,[(ox,790),(ox,630)],(88,115,125),1)
        txt(d,(326,oy+10),'X',15,CYAN,num=True);txt(d,(ox-20,628),'Y',15,WARM,num=True)
        ln(d,[(ox,oy),(ox+a,oy)],CYAN,3);ln(d,[(ox+a,oy),(ox+a,oy+b)],WARM,3)
        if math.hypot(a,b)>3:
            n=math.hypot(a,b);v=(a/n,b/n);ex,ey=ox+a,oy+b
            ln(d,[(ox,oy),(ex,ey)],WHITE,3)
            d.polygon([(ex,ey),(ex-10*v[0]+5*v[1],ey-10*v[1]-5*v[0]),(ex-10*v[0]-5*v[1],ey-10*v[1]+5*v[0])],fill=WHITE)
        d.ellipse((ox-3,oy-3,ox+3,oy+3),fill=WHITE)
    def xy_micro(self,d,r,box):
        l,t,rr,b=box;rect(d,box,(6,18,28,225),r=8)
        txt(d,(l+21,t+18),'轴位置',23,WHITE,True)
        txt(d,(rr-20,t+21),'毫米',17,MUTE,anchor='rt')
        for i,(k,c) in enumerate((('x',CYAN),('y',WARM),('z',BLUE))):
            yy=t+68+i*51
            txt(d,(l+25,yy),k.upper(),25,c,num=True)
            txt(d,(rr-23,yy),f'{r[k+"_actual_mm"]:06.2f}',27,WHITE,anchor='rt',num=True)
        ln(d,[(l+20,b-28),(rr-20,b-28)],(59,85,97),1)
    def route(self,d,box,tt,caption):
        l,t,rr,b=box;rect(d,box,(7,21,31,233),r=10)
        txt(d,(l+26,t+20),caption,24,WHITE,True)
        ql,qt,qr,qb=l+57,t+87,rr-35,b-58
        end=self.end;xm=max(row['x_ref_mm'] for row in self.rows);ym=max(row['y_ref_mm'] for row in self.rows); sc=min((qr-ql)/(xm+2),(qb-qt)/(ym+2));yy0=qb
        def pt(r,tag):return (round(ql+r['x_'+tag+'_mm']*sc),round(yy0-r['y_'+tag+'_mm']*sc))
        for x in range(0,int(xm)+1,10):
            xp=ql+x*sc;ln(d,[(xp,qt),(xp,qb)],(45,68,79),1);txt(d,(xp,qb+11),str(x),15,MUTE,anchor='mt',num=True)
        for y in range(0,int(ym)+1,10):
            yp=yy0-y*sc;ln(d,[(ql,yp),(qr,yp)],(45,68,79),1);txt(d,(ql-11,yp),str(y),15,MUTE,anchor='rm',num=True)
        ref=[pt(r,'ref') for r in self.rows[::6]];phase=0.0
        for (x,y),(xx,yy) in zip(ref,ref[1:]):
            length=math.hypot(xx-x,yy-y)
            if length<1e-8:continue
            travelled=0.0
            while travelled<length-.0001:
                step=min(length-travelled, (8-phase if phase<8 else 15-phase))
                if phase<8:
                    a=travelled/length;b=(travelled+step)/length
                    ln(d,[(lerp(x,xx,a),lerp(y,yy,a)),(lerp(x,xx,b),lerp(y,yy,b))],(103,167,218),4)
                travelled+=step;phase=(phase+step)%15

        j=bisect_left(self.ts,tt)
        act=[pt(r,'actual') for r in self.rows[:max(1,j):8]]+[pt(self.row(tt),'actual')]
        if len(act)>1:d.line(act,fill=CYAN,width=3)
        now=act[-1];ring(d,now,CYAN,6)
        txt(d,(rr-28,b-24),'XY 平面 / mm',16,MUTE,anchor='rt')
    def errors(self,d,tt,box):
        l,t,rr,b=box;rect(d,box,(7,21,31,237),r=10)
        txt(d,(l+22,t+18),'全程回看',23,WHITE,True)
        txt(d,(rr-24,t+23),'同一时刻两点距离 / mm',17,MUTE,anchor='rt')
        x0,y0,x1,y1=l+40,t+88,rr-31,b-47
        mx=self.peak['tracking_error_mm']; stop=self.ts[-1]
        def pt(r):
            return (round(lerp(x0,x1,r['time_s']/stop)),round(lerp(y1,y0,lim(r['tracking_error_mm']/mx))))
        for q in (0,.5,1):
            y=lerp(y1,y0,q);ln(d,[(x0,y),(x1,y)],(53,83,94),1)
        j=bisect_left(self.ts,tt); vv=[pt(r) for r in self.rows[:j+1:6] if math.isfinite(r['tracking_error_mm'])]
        if len(vv)>1:d.line(vv,fill=WARM,width=3)
        if self.peak['time_s']<tt:
            xp,yp=pt(self.peak);ring(d,(xp,yp),WARM,6)
            txt(d,(xp+14,yp-29),f'{mx:.3f} mm',20,WARM,num=True)
        txt(d,(x0,y1+15),'0 s',17,MUTE,num=True)
        txt(d,(x1,y1+15),f'{stop:.2f} s',17,MUTE,anchor='rt',num=True)
    def render(self,n):
        t=n/FPS
        if t<3.5:
            v=t/3.5;im,m=self.native('开场',n) if len(self.seqs['开场'])==84 else self.shot('开场',v);d=ImageDraw.Draw(im,'RGBA')
            txt(d,(94,111),'运动控制实验',25,CYAN,True,edge=True)
            ln(d,[(98,165),(348,165)],CYAN,3)
            txt(d,(88,215),'直线轴，',87,WHITE,True,edge=True)
            txt(d,(88,337),'怎么走出圆弧？',76,WHITE,True,edge=True)
            txt(d,(97,477),'三轴协调插补',30,MUTE,edge=True)
            txt(d,(101,945),'MotionCore',28,CYAN,num=True,edge=True)
        elif t<9:
            u=(t-3.5)/5.5;g=ease(min(u/0.77,1)) if u<.84 else 1-.12*ease((u-.84)/.16)
            im,m=self.native('拆解',n-84) if len(self.seqs['拆解'])==132 else self.shot('拆解',u);d=ImageDraw.Draw(im,'RGBA')
            header(d,'01','把三根轴分开看')
            for delay,key,c,side,dx,dy in ((.09,'X轴',CYAN,-1,168,62),(.26,'Y轴',WARM,1,172,4),(.44,'Z轴',BLUE,1,112,-80)):
                if u>delay and key in m:label(d,m[key],{'X轴':'X 向滑座','Y轴':'Y 向滑座','Z轴':'Z 向滑座'}[key],c,side,dx,dy)
            if u>.46:
                txt(d,(96,846),'圆弧在 XY 平面。',45,WHITE,True,edge=True)
                txt(d,(99,922),'这一次，Z 轴保持不动。',26,MUTE,edge=True)
        elif t<18.5:
            u=(t-9)/9.5;im,m=self.native('插补',n-216) if len(self.seqs['插补'])==228 else self.shot('插补',u);d=ImageDraw.Draw(im,'RGBA')
            tt=m.get('时间_s',self.ts[-1]*u);r=dict(self.row(tt))
            if '实际_mm' in m:
                r.update({k+'_actual_mm':val for k,val in zip('xyz',m['实际_mm'])})
            header(d,'02','一条圆弧，分到两轴速度上')
            self.xy_micro(d,r,(89,210,358,467));self.velocity(d,r,tt)
            rect(d,(89,852,359,978),(5,19,29,224),r=7)
            txt(d,(110,879),'路径坐标更新周期',21,MUTE)
            txt(d,(106,919),'1 ms',43,CYAN,num=True)
            if '末端' in m and .3<u<.77:label(d,m['末端'],'仿真末端',CYAN,1,126,-48)
            txt(d,(1831,93),f't = {tt:05.2f} s',22,WHITE,anchor='rt',num=True,edge=True)
        elif t<25:
            u=(t-18.5)/6.5;im,m=self.native('俯视',n-444) if len(self.seqs['俯视'])==156 else self.shot('俯视',u);d=ImageDraw.Draw(im,'RGBA')
            tt=m.get('时间_s',self.ts[-1]*u)
            header(d,'03','从上方看这条弧')
            self.route(d,(86,260,622,654),tt,'直线 → 圆弧 → 直线')
            txt(d,(97,687),'蓝虚线 / 指令     青实线 / 仿真实际',22,WHITE,edge=True)
            txt(d,(1831,93),f't = {tt:05.2f} s',22,WHITE,anchor='rt',num=True,edge=True)
        else:
            u=(t-25)/5;im,m=self.native('收束',n-600) if len(self.seqs['收束'])==120 else self.shot('俯视',max(.76,min(1,.76+u*.35)));d=ImageDraw.Draw(im,'RGBA')
            header(d,'04','指令和实际，差多少？')
            tt=self.ts[-1]*lim(u/.71)
            self.errors(d,tt,(91,401,757,735))
            txt(d,(93,789),'峰值跟踪误差',24,MUTE,edge=True)
            if tt>=self.peak['time_s']:
                txt(d,(90,839),f'{self.peak["tracking_error_mm"]:.3f} mm',58,WARM,num=True,edge=True)
            txt(d,(1831,981),'概念龙门 / 软件仿真',24,WHITE,anchor='rt',edge=True)
        d.line([(92,1034),(1829,1034)],fill=(86,115,126,132),width=1)
        d.line([(92,1034),(92+int(1737*t/30),1034)],fill=CYAN,width=2)
        return im
def save_cover(path,dest):
    with Image.open(path) as src:
        if src.size!=(W,H):raise ValueError('封面底图不是原生 1080p')
        im=src.convert('RGB')
    # A lightly graded copy retains the original Blender illumination on the entire right half.
    shade=Image.new('RGBA',(W,1))
    shade.putdata([(4,12,21,round(104*max(0,1-x/1050)**1.75)) for x in range(W)])
    im=Image.alpha_composite(im.convert('RGBA'),shade.resize((W,H))).convert('RGB');d=ImageDraw.Draw(im,'RGBA')
    txt(d,(96,101),'运动控制实验',28,CYAN,True)
    ln(d,[(97,163),(340,163)],CYAN,3)
    txt(d,(88,227),'直线轴，',91,WHITE,True,edge=True)
    txt(d,(88,355),'怎么走出圆弧？',77,WHITE,True,edge=True)
    txt(d,(98,490),'三轴协调插补',32,WHITE,edge=True)
    txt(d,(97,958),'MotionCore',27,CYAN,num=True,edge=True)
    im.save(dest,quality=94)
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--frames',required=True,type=Path);p.add_argument('--csv',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--follow',action='store_true',help='等待尚在渲染的原生帧');p.add_argument('--frame',type=int);p.add_argument('--poster',type=Path);p.add_argument('--cover-base',type=Path,help='可选：以 Cycles 原生灯箱渲染作为封面底图');a=p.parse_args();e=Edit(a.csv,a.frames,a.follow)
    if a.poster:
        if a.cover_base:save_cover(a.cover_base,a.poster)
        else:
            im=e.render(49);im.save(a.poster,quality=94)
    if a.frame is not None:
        e.render(a.frame).save(a.output,quality=93);return
    expected=EXPECTED
    for key,count in expected.items():
        if len(e.seqs[key])!=count: raise ValueError(f'{key}: 需要 {count} 张原生图，实有 {len(e.seqs[key])}')
    cmd=['ffmpeg','-y','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-framerate',str(FPS),'-i','pipe:0','-an','-c:v','libx264','-threads','4','-preset','medium','-crf','19','-maxrate','1735k','-bufsize','3470k','-pix_fmt','yuv420p','-movflags','+faststart',str(a.output)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        for n in range(FRAMES):proc.stdin.write(e.render(n).tobytes())
        proc.stdin.close()
        if proc.wait():raise RuntimeError('编码失败')
if __name__=='__main__':main()
