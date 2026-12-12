# SPDX-License-Identifier: GPL-3.0-or-later

"""Static UV mapping derived from Max 2014 MapMod::CompMatrix and
UVWMapper::MapPoint/MainAxis/TileFlip (mesh.dll exports).
Cylindrical seam reconstruction is approximate.
"""
import math
from mathutils import Matrix,Vector

def parameters(importer,mod,slot):
    refs=importer.get_references(mod)
    if len(refs)<2 or not all(refs[:2]) or slot is None:return None
    p=importer.recovery_old_paramblock(refs[1])
    kind=p.get(0)
    if kind not in (0,1,4) or p.get(8,0)!=0:return None
    channel=p.get(13,1)
    if not isinstance(channel,int) or not 1<=channel<=99:return None
    dims=[p.get(i) for i in (10,9,11)]
    tiling=[p.get(i,1.0) for i in (1,2)]
    flips=[p.get(i,0) for i in (4,5)]
    axis=p.get(12,2)
    if axis not in (0,1,2) or any(x not in (0,1) for x in flips):return None
    if not all(isinstance(x,(float,int)) and math.isfinite(x) and abs(x)>1e-8 for x in dims):return None
    if not all(isinstance(x,(float,int)) and math.isfinite(x) for x in tiling):return None
    c=slot.get_first(0x2510)
    if not c or not isinstance(c.data,tuple) or len(c.data)<12:return None
    v=c.data
    ctx=Matrix(((v[0],v[3],v[6],v[9]),(v[1],v[4],v[7],v[10]),(v[2],v[5],v[8],v[11]),(0,0,0,1)))
    gizmo=importer.create_matrix(refs[0])
    if mod.get_first(0x100): # NEWMAP_CHUNKID
        gizmo=gizmo @ Matrix.Rotation(math.pi if kind in (0,4) else math.pi/2,4,'Z')
    if axis==0:gizmo=gizmo @ Matrix.Rotation(-math.pi/2,4,'Y')
    if axis==1:gizmo=gizmo @ Matrix.Rotation(math.pi/2,4,'X')
    sx,sy,sz=dims
    gizmo=gizmo @ Matrix.Diagonal((sx*.5,sy*.5,sz*.5 if kind==4 else sz,1))
    try:tm=gizmo.inverted() @ ctx
    except ValueError:return None
    return kind,channel,tm,tiling,flips,bool(p.get(7,0))

def map_name(channel):
    return 'UVMap' if channel==1 else 'UVMap_%d' % (channel-1)

def project_face(kind,coords,normal,cap=False):
    axis=max(range(3),key=lambda i:abs(normal[i]))
    positive=normal[axis]>=0
    uv=[]
    for x,y,z in coords:
        if kind==0: u,v=(x+1)*.5,(y+1)*.5
        elif kind==1 and not (cap and axis==2):
            u=(math.atan2(y,x)+math.pi)/math.tau if math.hypot(x,y)>=1e-4 else .5
            v=z+.5
        elif kind==1:
            u,v=(x+1)*.5,(y+1)*.5
        elif axis==0:
            u,v=(y+1)*.5,(z+1)*.5
            if not positive:u=1-u
        elif axis==1:
            u,v=(x+1)*.5,(z+1)*.5
            if positive:u=1-u
        else:
            u,v=(x+1)*.5,(y+1)*.5
            if not positive:u=1-u
        uv.append((u,v))
    if kind==1 and not (cap and axis==2) and uv and max(u for u,v in uv)-min(u for u,v in uv)>.5:
        # Move one side of the angular discontinuity to the next tile.
        uv=[(u+1 if u<.5 else u,v) for u,v in uv]
    return uv

def static_project(obj,info):
    if obj.type!='MESH' or obj.modifiers:return False
    kind,channel,tm,tiling,flips,cap=info
    mesh=obj.data
    if not mesh.polygons:return False
    nm=tm.to_3x3()
    uv=[None]*len(mesh.loops)
    coords=[tm @ v.co for v in mesh.vertices]
    for poly in mesh.polygons:
        values=project_face(kind,[coords[i] for i in poly.vertices],nm @ poly.normal,cap)
        for i,values2 in zip(poly.loop_indices,values):
            uv[i]=tuple((1-x if flips[j] else x)*tiling[j] for j,x in enumerate(values2))
    if any(x is None or not all(math.isfinite(q) for q in x) for x in uv):return False
    name=map_name(channel)
    layer=mesh.uv_layers.get(name) or mesh.uv_layers.new(name=name,do_init=False)
    layer.data.foreach_set('uv',[q for pair in uv for q in pair])
    if channel==1:
        mesh.uv_layers.active=layer
        layer.active_render=True
    mesh.update()
    obj['max_uvw_projection_channels']=(obj.get('max_uvw_projection_channels','')+' '+str(channel)).strip()
    return True
