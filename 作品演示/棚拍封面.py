"""从三轴定位台静态场景制作棚拍封面：blender -b 三轴定位台.blend -P 作品演示/棚拍封面.py -- 输出目录。运动状态取自输入文件，不重构路径。"""
from math import radians
from pathlib import Path
import sys,bpy
from mathutils import Vector
s=bpy.context.scene;dest=Path(sys.argv[sys.argv.index('--')+1]);dest.mkdir(exist_ok=True,parents=True)
s.render.engine='CYCLES';s.cycles.samples=24;s.cycles.use_denoising=False;s.cycles.max_bounces=4
s.cycles.diffuse_bounces=2;s.cycles.glossy_bounces=3
s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
s.world.use_nodes=True;s.world.node_tree.nodes.get('Background').inputs[0].default_value=(.027,.042,.077,1);s.world.node_tree.nodes.get('Background').inputs[1].default_value=.32
for m in bpy.data.materials:
    rgb=m.diffuse_color[:3];metal=m.metallic; m.use_nodes=True;nd=m.node_tree.nodes;ln=m.node_tree.links
    bs=nd.get('Principled BSDF')
    if not bs:continue
    bs.inputs['Base Color'].default_value=(*rgb,1);bs.inputs['Metallic'].default_value=metal;bs.inputs['Roughness'].default_value=.27 if metal>.53 else .36
    if m.name in ('明青轨迹','琥珀测头','蓝色刻线'):
        bs.inputs['Emission Color'].default_value=(*rgb,1);bs.inputs['Emission Strength'].default_value=1.2 if m.name=='明青轨迹' else .48
    if m.name in ('枪灰铝','钛窄边','拉丝铝','深色工作区'):
        bs.inputs['Metallic'].default_value=.84 if m.name!='深色工作区' else .44
        anis=bs.inputs.get('Anisotropic IOR Level') or bs.inputs.get('Anisotropic')
        if anis: anis.default_value=.37
        noisy=nd.new('ShaderNodeTexNoise');noisy.inputs['Scale'].default_value=265;noisy.inputs['Detail'].default_value=1.5
        bump=nd.new('ShaderNodeBump');bump.inputs['Strength'].default_value=.12;bump.inputs['Distance'].default_value=.004
        ln.new(noisy.outputs['Fac'],bump.inputs['Height']);ln.new(bump.outputs['Normal'],bs.inputs['Normal'])
# Softboxes: overhead hard-edged ribbon, broad neutral key and a separate reflection behind the carriage.
def area(n,at,look,power,wh,rgb):
    data=bpy.data.lights.new(n,'AREA');o=bpy.data.objects.new(n,data);s.collection.objects.link(o);o.location=at
    o.rotation_euler=(Vector(look)-o.location).to_track_quat('-Z','Y').to_euler();data.energy=power;data.shape='RECTANGLE';data.size=wh[0];data.size_y=wh[1];data.color=rgb
area('左前主光',(-2.9,-2.6,5),(0,0,0),230,(4.5,3.0),(.84,.93,1))
area('顶面条灯',(.3,2.8,3.2),(0,0,.15),290,(4.6,.48),(.63,.85,1))
area('后侧青边',(3.3,.4,1.9),(0,0,.35),155,(2.3,.55),(.16,.69,1.0))
area('正面琥珀条',(-1.3,-3,.9),(0,0,.2),24,(2,.24),(1,.49,.21))
for o in s.objects:
    if o.name.startswith('地面网格'):o.hide_render=True
floor=bpy.data.objects.get('暗棚地面')
if floor:
    m=bpy.data.materials.new('影棚漆面');m.use_nodes=True;bs=m.node_tree.nodes['Principled BSDF'];bs.inputs['Base Color'].default_value=(.009,.019,.031,1);bs.inputs['Roughness'].default_value=.41;bs.inputs['Metallic'].default_value=.21;floor.data.materials[0]=m
s.camera.data.dof.use_dof=False
s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=96
s.render.filepath=str((dest/'灯箱封面.jpg').resolve());bpy.ops.render.render(write_still=True)
# True 1:1 crop-friendly second camera: show the metallic probe following the recorded quarter turn.
origin=bpy.data.objects['Z向测量头'].matrix_world@Vector((0,0,.116))
target=origin+Vector((-.26,-.05,.15));s.camera.location=target+Vector((-1.49,-1.95,.86))
s.camera.rotation_euler=(target-s.camera.location).to_track_quat('-Z','Y').to_euler();s.camera.data.lens=44
s.render.filepath=str((dest/'转角特写.jpg').resolve());bpy.ops.render.render(write_still=True)
