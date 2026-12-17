"""从控制器 CSV 渲染三轴正交定位台。机架是结构示意，无实体尺寸或实机驱动声明。
例：blender -b -t 2 -P 作品演示/三轴定位台.py -- --shot 插补 --csv 三轴闭环轨迹.csv --out /tmp/插补
"""
import argparse,bisect,csv,json,math,sys
from pathlib import Path
import bpy
from mathutils import Vector
from bpy_extras.object_utils import world_to_camera_view
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--shot',choices=['开场','拆解','插补','俯视','封面','收束'],required=True)
p.add_argument('--csv',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
p.add_argument('--first',type=int,default=0);p.add_argument('--end',type=int);p.add_argument('--blend',type=Path)
p.add_argument('--timeline',type=Path,help='保存可编辑的五镜连续动画工程，不渲染静帧')
p.add_argument('--full',action='store_true',help='按五镜共720帧渲染，使用原生24帧/秒')
a=p.parse_args(sys.argv[sys.argv.index('--')+1:])
with a.csv.open(encoding='utf-8-sig') as io:
    table=[tuple(float(r[k]) for k in ('time_s','x_actual_mm','y_actual_mm','z_actual_mm','x_ref_mm','y_ref_mm','z_ref_mm')) for r in csv.DictReader(io)]
assert len(table)>10 and all(all(math.isfinite(x) for x in r) for r in table)
ts=[r[0] for r in table]
# 原生 multi-demo 固定带 2 s 保持；最后一行时间减去保持期即精确规划终点。
last=ts[-1]-2.0
assert last>0 and all(max(abs(v-w) for v,w in zip(r[4:],table[-1][4:]))<1e-8 for r in table if r[0]>=last)
def state(t):
    n=max(0,min(len(table)-2,bisect.bisect_right(ts,t)-1)); k=max(0,min(1,(t-ts[n])/(ts[n+1]-ts[n])))
    return [v+(w-v)*k for v,w in zip(table[n][1:],table[n+1][1:])]
def xyz(q):
    return Vector((-1.15+q[0]*.054,-.56+q[1]*.054,.116+q[2]*.054))
def sm(k):k=max(0,min(1,k));return k*k*(3-2*k)
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='BLENDER_WORKBENCH';s.render.resolution_x=1920;s.render.resolution_y=1080;s.render.resolution_percentage=100;s.display.render_aa='FXAA';s.render.fps=24
s.scene_unit_settings if hasattr(s,'scene_unit_settings') else None
s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=94
s.view_settings.view_transform='Standard'
s.world=bpy.data.worlds.new('深海蓝背景');s.world.color=(.010,.018,.035)
sh=s.display.shading;sh.light='STUDIO';sh.studio_light='paint.sl';sh.studiolight_rotate_z=math.radians(21)
sh.color_type='MATERIAL';sh.background_type='WORLD';sh.show_shadows=True;sh.shadow_intensity=.28;sh.show_cavity=True;sh.cavity_type='SCREEN';sh.curvature_ridge_factor=.82;sh.curvature_valley_factor=.55;sh.show_specular_highlight=True
def mat(n,c,met=0,rough=.36):
    m=bpy.data.materials.new(n);m.diffuse_color=(*c,1);m.metallic=met;m.roughness=rough;return m
black=mat('蓝黑铸铁',(.033,.064,.102),.44);steel=mat('枪灰铝',(.17,.25,.32),.57)
alu=mat('拉丝铝',(.52,.62,.68),.67); trim=mat('钛窄边',(.73,.79,.84),.72)
rubber=mat('深灰工程塑料',(.023,.034,.05));turq=mat('偏青动子',(.035,.45,.51),.36)
glow=mat('明青轨迹',(.20,1.,.81));amber=mat('琥珀测头',(.99,.36,.078));cold=mat('蓝色刻线',(.12,.34,.53),.18)
grid=mat('刻线底色',(.075,.147,.198));plane=mat('暗蓝台面',(.048,.098,.143),.40)
def obj(o,n,m,parent=None):
    o.name=n
    if m:o.data.materials.append(m)
    if parent:o.parent=parent
    return o
def empty(n,par=None):
    o=bpy.data.objects.new(n,None);s.collection.objects.link(o);o.parent=par;return o
def box(n,point,dim,m,par=None,b=.014):
    bpy.ops.mesh.primitive_cube_add(size=1,location=point);o=obj(bpy.context.object,n,m,par)
    for v in o.data.vertices:
        for j in range(3):v.co[j]*=dim[j]
    if b:
        z=o.modifiers.new('圆角','BEVEL');z.width=b;z.segments=2
        o.modifiers.new('法线','WEIGHTED_NORMAL')
    return o
def cylinder(n,p0,p1,r,m,par=None,res=20,r2=None):
    v,w=Vector(p0),Vector(p1);d=w-v
    if r2 is None:bpy.ops.mesh.primitive_cylinder_add(vertices=res,radius=r,depth=d.length,location=(v+w)/2)
    else:bpy.ops.mesh.primitive_cone_add(vertices=res,radius1=r,radius2=r2,depth=d.length,location=(v+w)/2)
    o=obj(bpy.context.object,n,m,par);o.rotation_euler=d.to_track_quat('Z','Y').to_euler()
    for face in o.data.polygons:
        if len(face.vertices)<=4:face.use_smooth=True
    return o
def rim(n,c,r,rad,m,par=None):
    bpy.ops.mesh.primitive_torus_add(major_segments=40,minor_segments=8,location=c,major_radius=r,minor_radius=rad)
    return obj(bpy.context.object,n,m,par)
def curves(n,lines,m,radius):
    cu=bpy.data.curves.new(n,'CURVE');cu.dimensions='3D';cu.resolution_u=1;cu.bevel_depth=radius;cu.bevel_resolution=2
    for line in lines:
        l=cu.splines.new('POLY');l.points.add(len(line)-1)
        for co,point in zip(line,l.points):point.co=(*co,1)
    ob=bpy.data.objects.new(n,cu);s.collection.objects.link(ob);ob.data.materials.append(m);return ob
# Granite-like base, machined bed grid and lower X guide shafts.
box('箱式基座',(0,0,-.16),(4.05,2.42,.30),black,b=.075)
box('台面',(0,0,.012),(3.93,2.32,.045),steel,b=.025)
box('深色工作区',(0,0,.047),(3.52,1.73,.045),plane,b=.02)
for x in (-1.70,1.70):
    for y in (-.95,.95):
        cylinder('隔振支脚',(x,y,-.41),(x,y,-.28),.14,rubber)
for k in range(-12,13):
    x=k*.135
    box('刻度纵线',(x,0,.071),(.003,1.65,.002),grid,b=0)
for k in range(-6,7):
    y=k*.135
    box('刻度横线',(0,y,.071),(3.42,.003,.002),grid,b=0)
for y in (-1.02,1.02):
    box('X底轨',(0,y,.075),(3.83,.23,.09),black,b=.02)
    cylinder('X线性导轨',(-1.78,y,.185),(1.78,y,.185),.047,alu)
    for x in (-1.83,1.83):
        box('X端座',(x,y,.175),(.19,.24,.23),steel,b=.026)
        for dy in (-.065,.065):cylinder('内六角帽',(x,y+dy,.29),(x,y+dy,.302),.022,black,res=6)
box('前脸闪边',(0,-1.213,-.102),(3.65,.008,.025),turq,b=.004)
for j in range(49):
    x=-1.65+j*.06875
    box('直线标尺',(x,-1.218,-.18),(.006,.009,.06 if j%5==0 else .024),trim,b=0)
for x in (-1.85,1.85):
    for y in (-.82,.82):cylinder('箱角螺钉',(x,y,.034),(x,y,.048),.031,black,res=6)
X=empty('X向龙门');Y=empty('Y向横滑座',X);Z=empty('Z向测量头',Y)
# Crossbeam sits behind tip in X, leaving both tool and path visible.
for y in (-1.02,1.02):
    box('X滑块',(.20,y,.22),(.48,.33,.18),turq,X,b=.03)
    box('跨架支脚',(.20,y,.54),(.23,.17,.61),steel,X,b=.037)
    box('前后加强肋',(.19,y,.62),(.31,.11,.42),black,X,b=.024)
    box('立柱识别线',(.07,y,.58),(.014,.13,.33),turq,X,b=.004)
box('Y横梁',(.20,0,.91),(.247,2.30,.27),black,X,b=.045)
box('横梁亮边',(.065,0,.992),(.014,2.21,.022),alu,X,b=.006)
cylinder('Y上轨',(.058,-1.03,.97),(.058,1.03,.97),.023,trim,X)
cylinder('Y下轨',(.058,-1.03,.845),(.058,1.03,.845),.023,trim,X)
for y in (-1.12,1.12):box('Y端盖',(.195,y,.908),(.270,.067,.282),turq,X,b=.018)
box('Y滑座',(.039,0,.913),(.20,.29,.28),alu,Y,b=.025)
box('Z滑台',(-.069,0,.775),(.16,.30,.51),black,Y,b=.023)
for y in (-.10,.10):
    cylinder('Z导向轴',(-.155,y,.553),(-.155,y,1.02),.019,trim,Y)
box('Z动子',(-.133,0,.677),(.12,.295,.23),turq,Z,b=.018)
box('探针夹具',(-.06,0,.488),(.20,.166,.16),steel,Z,b=.025)
for zz,rad,m in ((.434,.082,rubber),(.396,.071,alu),(.349,.063,black),(.304,.056,amber)):
    cylinder('测头套筒',(0,0,zz-.025),(0,0,zz+.025),rad,m,Z)
cylinder('细探针',(0,0,.144),(0,0,.287),.014,trim,Z)
bpy.ops.mesh.primitive_uv_sphere_add(segments=20,ring_count=10,radius=.029,location=(0,0,.145));obj(bpy.context.object,'球形触点',amber,Z)
# Dashed reference line and growing actual path. Heights separated for legibility only.
planned=[xyz(state(t)[3:]) for t in [i*last/260 for i in range(261)]]
dashes=[]
for i in range(0,len(planned)-2,4):
    if (planned[i+2]-planned[i]).length>.002:dashes.append([v+Vector((0,0,-.029)) for v in planned[i:i+3]])
curves('规划路径（虚线）',dashes,cold,.009)
N=145
actual=curves('实际轨迹（实线）',[[tuple(xyz(state(0)[:3])) for _ in range(N)]],glow,.011)
for px,rr,mt in ((planned[0],.075,turq),(planned[-1],.084,amber)):
    rim('起止标记',(px.x,px.y,.086),rr,.008,mt)
    for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
        curves('标记短线',[[(px.x+rr*dx,px.y+rr*dy,.087),(px.x+(rr+.037)*dx,px.y+(rr+.037)*dy,.087)]],mt,.004)
# Fine two-dimensional floor lines under the concept assembly.
box('暗棚地面',(0,0,-.435),(120,120,.05),black,b=0)
g=[]
for i in range(-14,15):
    v=i*.36; g.extend([[(-5,v,-.407),(5,v,-.407)],[(v,-5,-.407),(v,5,-.407)]])
curves('地面网格',g,grid,.0017)
# Orthogonal marker at the true projection of the probe.
point=empty('俯视光标')
rim('当前位置光环',(0,0,0),.048,.008,glow,point)
s.camera=bpy.data.objects.new('相机',bpy.data.cameras.new('相机'));s.collection.objects.link(s.camera)
cam=s.camera;cam.data.type='PERSP';cam.data.lens=52
def aim(target,az,el,dist,lens):
    az,el=map(math.radians,(az,el));target=Vector(target)
    v=Vector((math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)))
    cam.location=target+v*dist;cam.rotation_euler=(-v).to_track_quat('-Z','Y').to_euler();cam.data.lens=lens
def anim(n,total):
    u=n/max(1,total-1)
    shot=a.shot
    if shot=='开场':
        t=last*(.11+.84*u); ex=0
        tip=xyz(state(t)[:3]);target=(tip.x*.55-.38,tip.y*.5,.32)
        aim(target,-132+19*sm(u),23+10*u,4.12+.61*sm(u),52)
    elif shot=='拆解':
        t=last*.66;ex=(sm(u/.46) if u<.46 else (1-sm((u-.58)/.42))) if a.full else sm(u/.82)
        aim((-.57,.02,.53+.25*ex),-138+23*u,22+8*u,5.4+1.03*ex,49)
    elif shot=='插补':
        t=last*u;ex=0
        aim((-.29,.01,.29),-135+26*sm(u),29+5*u,6.10-.47*sm(u),49)
    elif shot=='俯视':
        t=last*u;ex=0
        aim((-.34,-.015,.073),-90,81+8*sm(u),5.06-.22*sm(u),49)
    elif shot=='收束':
        t=ts[-1];ex=0
        aim((-.22-.24*sm(u),.005,.32),-124-14*sm(u),25+10*sm(u),4.74+2.72*sm(u),49)
    else:
        t=last*.736;ex=0
        aim((-.62,-.05,.32),-134,24,6.49,49)
    q=state(t);tip=xyz(q[:3])
    X.location=(tip.x,0,ex*.37)
    Y.location=(-ex*.24,tip.y,ex*.37)
    Z.location=(-ex*.30,-ex*.18,q[2]*.054+ex*.43)
    point.location=(tip.x,tip.y,.105)
    for ob in point.children:ob.hide_render=(shot!='俯视')
    for ob in X.children_recursive:
        if ob.type=='MESH':ob.hide_render=(shot=='俯视')
    for i,k in enumerate(actual.data.splines[0].points):
        v=xyz(state(t*i/(N-1))[:3]);k.co=(v.x,v.y,v.z-.011,1)
    actual.hide_render=(shot=='拆解')
    bpy.context.view_layer.update()
    def pix(v):
        w=world_to_camera_view(s,cam,Vector(v));return [round(w.x*1920,2),round((1-w.y)*1080,2)]
    tips=Z.matrix_world@Vector((0,0,.116))
    return {'时间_s':t,'实际_mm':q[:3],'参考_mm':q[3:],'末端':pix(tips),'X轴':pix(X.matrix_world@Vector((.2,-1.02,.22))),'Y轴':pix(Y.matrix_world@Vector((.039,0,.91))),'Z轴':pix(Z.matrix_world@Vector((-.13,0,.67))),'终点':pix(planned[-1]),'实际点投影':pix(tip),'分解比例':ex}
if a.timeline:
    import hashlib
    a.full=True
    s['说明']='结构示意；行程由 C++ 软件闭环仿真驱动。青色曲线为实际轨迹，蓝色虚线为规划路径。'
    s['CSV_SHA256']=hashlib.sha256(a.csv.read_bytes()).hexdigest()
    s['规划结束_s']=last;s['仿真结束_s']=ts[-1];s.render.fps=24
    tracks=[('开场',84),('拆解',132),('插补',228),('俯视',156),('收束',120)]
    # 用绝对形态键保存每个可见的轨迹前缀。相同时刻共用一键，不受曲线重合点合并和弧长重参数化影响。
    actual.shape_key_add(name='起点',from_mix=False)
    shape=actual.data.shape_keys;shape.use_relative=False
    prefix={}
    meshes=[i for i in X.children_recursive if i.type=='MESH']
    cur=list(point.children);offset=1
    for shot,count in tracks:
        a.shot=shot
        s.timeline_markers.new(shot,frame=offset)
        for j in range(count):
            frame=offset+j;rec=anim(j,count)
            for ob in [X,Y,Z,point,cam]:ob.keyframe_insert(data_path='location',frame=frame)
            cam.keyframe_insert(data_path='rotation_euler',frame=frame)
            cam.data.keyframe_insert(data_path='lens',frame=frame)
            tt=rec['时间_s'];token=round(tt,9)
            if token not in prefix:
                kb=actual.shape_key_add(name=f'轨迹 {tt:.6f} 秒',from_mix=False)
                kb.interpolation='KEY_LINEAR'
                for h,pt in enumerate(kb.data):
                    v=xyz(state(tt*h/(N-1))[:3]);pt.co=(v.x,v.y,v.z-.011)
                prefix[token]=kb.frame
            shape.eval_time=prefix[token]
            shape.keyframe_insert(data_path='eval_time',frame=frame)
            if j==0:
                for ob in [actual,*meshes,*cur]:
                    ob.keyframe_insert(data_path='hide_render',frame=frame)
                    ob.hide_viewport=ob.hide_render;ob.keyframe_insert(data_path='hide_viewport',frame=frame)
        offset+=count
    for ac in bpy.data.actions:
        for fc in ac.fcurves:
            for pt in fc.keyframe_points:
                pt.interpolation='CONSTANT' if fc.data_path in ['hide_viewport','hide_render'] else 'LINEAR'
    s.frame_start=1;s.frame_end=720;s.frame_set(1)
    for ar in bpy.context.screen.areas:
        if ar.type=='VIEW_3D':
            sp=ar.spaces.active;sp.region_3d.view_perspective='CAMERA';sp.overlay.show_overlays=False
            for prop in ['color_type','light','studio_light','studiolight_rotate_z','show_shadows','show_cavity','cavity_type','background_type']:
                setattr(sp.shading,prop,getattr(sh,prop))
    a.timeline.parent.mkdir(exist_ok=True,parents=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(a.timeline.resolve()),compress=True)
else:
    total=({'开场':84,'拆解':132,'插补':228,'俯视':156,'封面':1,'收束':120} if a.full else {'开场':48,'拆解':72,'插补':96,'俯视':96,'封面':1,'收束':48})[a.shot];a.out.mkdir(parents=True,exist_ok=True)
    for n in range(a.first,min(total,a.end if a.end is not None else total)):
        frame=anim(n,total)
        if a.blend and n==a.first:
            bpy.ops.wm.save_as_mainfile(filepath=str(a.blend.resolve()),compress=True)
        out=a.out/(f'{n:04}.jpg')
        (a.out/(f'相机坐标-{n:04}.json')).write_text(json.dumps(frame,ensure_ascii=False),encoding='utf-8')
        if not out.is_file():s.render.filepath=str(out.resolve());bpy.ops.render.render(write_still=True)
